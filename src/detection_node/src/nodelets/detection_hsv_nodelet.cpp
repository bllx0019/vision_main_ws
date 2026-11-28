#include<iostream>
#include<ros/ros.h>
#include<nodelet/nodelet.h>
#include<pluginlib/class_list_macros.h>
#include<boost/shared_ptr.hpp>
#include<sensor_msgs/CompressedImage.h>
#include<opencv2/opencv.hpp>
#include<cv_bridge/cv_bridge.h>
#include<sensor_msgs/image_encodings.h>
#include<dynamic_reconfigure/server.h>
#include<detection_node/detectionConfig.h>
#include<detection_node/ArmorDetection.h>
#include<std_msgs/Header.h>
#include<cmath>
#include<cstdint>
#include<algorithm>
#include<mutex>
#include<string>
using namespace std; 

// detection_hsv
// 输入: /hk_camera/image_raw/compressed
// 流程: 双边滤波 -> HSV 阈值 -> 开闭运算/腐蚀 -> 灯条 -> 两两配对 -> ArmorDetection
// 输出: /detection_node/armor_detection
// 调试: image_mask / image_mask_debug / image_mask_armor
// 不打印日志, 状态都画在图上

// 一根灯条
// 上/下端点来自最小外接矩形的两条短边中点
struct LightBar {
    cv::Point2f top;      // 上端点, 像素
    cv::Point2f bottom;   // 下端点
    cv::Point2f center;   // 上下端点中点
    float angle;          // 与竖直方向夹角, 度
    float length;         // 端点距离, 像素
};

// 一对灯条的下标
// 配对结果只存索引, 几何量按需重算
struct ArmorPair {
    int i;
    int j;
};

// 灯条对合成的装甲板候选
// 顶点顺序统一为左上/右上/右下/左下
// 后面几个 debug 字段用于配对阈值和 HUD
struct ArmorLight{
    float width;                    // 上/下边平均长度
    float height;                   // 左/右边平均长度
    cv::Point2f center;             // 两条对角线交点
    float angle_longSize;           // 长边与竖直方向夹角
    float angle_shortSize;          // 短边与竖直方向夹角
    float angle_mid;                // 两灯条中心连线与竖直方向夹角
    cv::Point2f vertices[4];        // 左上 右上 右下 左下
    float max_gap_ratio_debug;      // 灯条间距 / 平均灯条长度
    float max_angle_diff_debug;     // 两灯条角度差, 度
    float min_len_ratio_debug;      // 短灯条 / 长灯条
    float min_long_angle_debug;     // 长边倾角绝对值
    float max_edge_dy_debug;        // 上边/下边的 y 落差
    cv::Point2f mid;                // 两灯条中心连线中点
};
// 三个调试图发布器
// mask 是二值图, debug 是原图叠加, armor 是只保留装甲板候选的图
ros::Publisher pub_img_mask;
ros::Publisher pub_img_mask_debug;
ros::Publisher pub_img_mask_armor;

// 检测结果发布器
// 下游 solution 只订阅这个 topic
static ros::Publisher pub_armor_detection;
static const char* kArmorDetectionTopic = "/detection_node/armor_detection";

// 复用的 CvImage 包装, 避免每帧重新分配
cv_bridge::CvImage out_msg_mask;
cv_bridge::CvImage out_msg_mask_debug;
cv_bridge::CvImage out_msg_mask_armor;
// 前置声明, 避免函数定义顺序影响阅读
static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg);   // 图像入口
static double fps_statistics(double t);                                        // 帧率
static cv::Mat Range(const cv::Mat& img, const detection_node::detectionConfig& cfg); // HSV 阈值
static void cfgCallback(detection_node::detectionConfig &config, uint32_t);    // 动态参数
static void FindArmor(const cv::Mat& img_mask, cv::Mat& img_debug, cv::Mat& img_armor,
                      const std_msgs::Header& hdr,
                      const detection_node::detectionConfig& cfg);              // 灯条/配对主流程
static void PublishDetection(const vector<LightBar>& bars, const vector<ArmorPair>& pairs,
                             const vector<ArmorPair>& pairs_debug,
                             const std_msgs::Header& hdr,
                             const detection_node::detectionConfig& cfg);       // 填消息
// 动态参数缓存
// 回调线程写, 图像线程读, 用 mutex 保护
static std::mutex g_cfg_mutex;
static detection_node::detectionConfig g_cfg;

// 帧率统计变量
// 前 10 帧只热身, 不参与 min/max
static double g_min_fps = 0.0;
static double g_max_fps = 0.0;
static int    g_warmup  = 10;
// 帧率统计
// 前 10 帧跳过, 之后更新最小/最大 fps
static double fps_statistics(double t){
    const double fps = (t > 1e-9) ? (1.0 / t) : 0.0;
    if (g_warmup > 0) {
        --g_warmup;                                 
    } else if (fps > 0.0) {
        g_min_fps = (g_min_fps <= 0.0 || fps < g_min_fps) ? fps : g_min_fps;
        g_max_fps = std::max(g_max_fps, fps);
    }
    return fps;
}
// 图像回调
// 解码 -> 滤波 -> HSV -> 形态学 -> 检测/配对 -> 发布三张图和检测消息
static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg){
    if (msg->data.empty()) return;
    detection_node::detectionConfig cfg;{
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg = g_cfg;
    }
    double t = (double)cv::getTickCount();
    cv::Mat img_mask,img_bf,img_debug,img_armor;
    cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg,sensor_msgs::image_encodings::BGR8);
    cv::Mat img = cv_ptr->image;
    // 保边滤波, 压噪点但保留灯条边缘
    cv::bilateralFilter(img, img_bf, 5, 75.0, 75.0);
    //cv::GaussianBlur(img_bf, img_bf, cv::Size(3, 3), 0);
    img_debug = img_bf.clone();
    img_mask = Range(img_bf, cfg);
    // 开运算去小噪点, 闭运算补灯条内部空洞, 腐蚀再削一圈粘连
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3,3), cv::Point(-1, -1));
    cv::morphologyEx(img_mask, img_mask, 
                    cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_RECT, 
                    cv::Size(3,3), cv::Point(-1, -1)));
    cv::morphologyEx(img_mask, img_mask, 
                    cv::MORPH_CLOSE, cv::getStructuringElement(cv::MORPH_RECT, 
                    cv::Size(5,5), cv::Point(-1, -1)));
    cv::erode(img_mask, img_mask, kernel, cv::Point(-1, -1));
    t = ((double)cv::getTickCount() - t) / cv::getTickFrequency();
    double fps = fps_statistics(t);
    cv::putText(img_debug,
                cv::format("FPS: %.1f | max: %.1f | min: %.1f", fps, g_max_fps, g_min_fps),
                cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    FindArmor(img_mask, img_debug, img_armor, msg->header, cfg);
    out_msg_mask.header = msg->header;
    out_msg_mask.encoding = sensor_msgs::image_encodings::MONO8;
    out_msg_mask.image = img_mask;
    pub_img_mask.publish(out_msg_mask.toImageMsg());
    out_msg_mask_debug.header = msg->header;
    out_msg_mask_debug.encoding = sensor_msgs::image_encodings::BGR8;
    out_msg_mask_debug.image = img_debug;
    pub_img_mask_debug.publish(out_msg_mask_debug.toImageMsg());
    if (!img_armor.empty()) {
        out_msg_mask_armor.header = msg->header;
        out_msg_mask_armor.encoding = sensor_msgs::image_encodings::BGR8;
        out_msg_mask_armor.image = img_armor;
        pub_img_mask_armor.publish(out_msg_mask_armor.toImageMsg());
    }
}
// dynamic_reconfigure 回调
// 整份配置拷贝到 g_cfg, 下一帧生效
static void cfgCallback(detection_node::detectionConfig &config, uint32_t){
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    g_cfg = config;
}
// HSV 颜色分割
// use_blue 决定用蓝色还是红色阈值, 返回单通道 mask
static cv::Mat Range(const cv::Mat& img, const detection_node::detectionConfig& cfg){
    cv::Mat img_hsv;
    cv::cvtColor(img, img_hsv, cv::COLOR_BGR2HSV);
    const cv::Scalar hsv_min = cfg.use_blue
        ? cv::Scalar(cfg.blue_h_min, cfg.blue_s_min, cfg.blue_v_min)
        : cv::Scalar(cfg.red_h_min,  cfg.red_s_min,  cfg.red_v_min);
    const cv::Scalar hsv_max = cfg.use_blue
        ? cv::Scalar(cfg.blue_h_max, cfg.blue_s_max, cfg.blue_v_max)
        : cv::Scalar(cfg.red_h_max,  cfg.red_s_max,  cfg.red_v_max);
    cv::Mat img_mask;
    cv::inRange(img_hsv, hsv_min, hsv_max, img_mask);
    return img_mask;
}
// 正式配对
// 先枚举所有两两组合, 过七条门槛后按角度差+长度比打分
// 分数低的先用, 每根灯条最多用 pair_max_use 次
static vector<ArmorPair> Pairing(const vector<LightBar>& bars,
                                 const detection_node::detectionConfig& cfg);
// 调试配对
// 只按间距放行, 故意比正式配对宽松, 用来在 HUD 看漏掉的组合
static vector<ArmorPair> Pairing_debug(const vector<LightBar>& bars,
                                       const detection_node::detectionConfig& cfg);
// 配对七项指标的 HUD
// 白色通过, 红色失败
static void DrawPairHud(cv::Mat& img, const ArmorLight& a, const LightBar& L, const LightBar& R,
                        const bool pass[7], const cv::Point& org);
// 两条直线求交
// 分母太小时退化成四个点平均, 避免除零
static cv::Point2f LineIntersect(const cv::Point2f& p1, const cv::Point2f& p2,
                                 const cv::Point2f& p3, const cv::Point2f& p4)
{
    const float d = (p1.x - p2.x) * (p3.y - p4.y) - (p1.y - p2.y) * (p3.x - p4.x);
    if (std::fabs(d) < 1e-6f)
        return (p1 + p2 + p3 + p4) * 0.25f;
    const float a = p1.x * p2.y - p1.y * p2.x;
    const float b = p3.x * p4.y - p3.y * p4.x;
    return cv::Point2f((a * (p3.x - p4.x) - (p1.x - p2.x) * b) / d,
                       (a * (p3.y - p4.y) - (p1.y - p2.y) * b) / d);
}
// 方向向量转竖直夹角
// 输出范围 (-90, 90], 灯条左右倾斜用正负表示
static float LineAngleFromVertical(const cv::Point2f& d)
{
    float a = static_cast<float>(std::atan2(d.x, -d.y) * 180.0 / CV_PI);
    if (a >  90.f) a -= 180.f;
    if (a <= -90.f) a += 180.f;
    return a;
}
// 把四个顶点旋转到左上角开头
// 左上角用 x+y 最小近似, 之后顺序固定为左上/右上/右下/左下
static void RotateToTopLeft(cv::Point2f v[4])
{
    int k = 0;
    for (int i = 1; i < 4; ++i)
        if (v[i].x + v[i].y < v[k].x + v[k].y) k = i;
    if (k == 0) return;
    cv::Point2f tmp[4];
    for (int i = 0; i < 4; ++i) tmp[i] = v[(k + i) % 4];
    for (int i = 0; i < 4; ++i) v[i] = tmp[i];
}
// 两根灯条合成装甲板候选
// 先拼四顶点, 再算中心/宽高/各种配对特征
static ArmorLight MakeArmorLight(const LightBar& L, const LightBar& R)
{
    ArmorLight a;
    a.vertices[0] = L.top;
    a.vertices[1] = R.top;
    a.vertices[2] = R.bottom;
    a.vertices[3] = L.bottom;
    RotateToTopLeft(a.vertices);
    a.center = LineIntersect(a.vertices[0], a.vertices[2], a.vertices[1], a.vertices[3]);
    a.width  = 0.5f * (static_cast<float>(cv::norm(a.vertices[1] - a.vertices[0])) +
                       static_cast<float>(cv::norm(a.vertices[2] - a.vertices[3])));
    a.height = 0.5f * (static_cast<float>(cv::norm(a.vertices[3] - a.vertices[0])) +
                       static_cast<float>(cv::norm(a.vertices[2] - a.vertices[1])));
    const cv::Point2f e_top   = a.vertices[1] - a.vertices[0];
    const cv::Point2f e_right = a.vertices[2] - a.vertices[1];
    const bool long_is_top = (a.width >= a.height);
    a.angle_longSize  = LineAngleFromVertical(long_is_top ? e_top   : e_right);
    a.angle_shortSize = LineAngleFromVertical(long_is_top ? e_right : e_top);
    const float gap     = std::fabs(L.center.x - R.center.x);
    const float len_avg = 0.5f * (L.length + R.length);
    const float len_max = std::max(L.length, R.length);
    a.max_gap_ratio_debug  = (len_avg > 1e-6f) ? gap / len_avg : 0.f;
    a.max_angle_diff_debug = std::fabs(L.angle - R.angle);
    a.min_len_ratio_debug  = (len_max > 1e-6f) ? std::min(L.length, R.length) / len_max : 0.f;
    a.min_long_angle_debug = std::fabs(a.angle_longSize);
    a.max_edge_dy_debug    = std::max(std::fabs(a.vertices[0].y - a.vertices[1].y),
                                      std::fabs(a.vertices[2].y - a.vertices[3].y));
    a.mid = (L.center + R.center) * 0.5f;
    a.angle_mid = std::fabs(LineAngleFromVertical(R.center - L.center));
    return a;
}
// 从最小外接矩形四个顶点里提上下边中点
// 按 y 排序后前两个平均为 top, 后两个平均为 bottom
static void TopBottomMid(const cv::Point2f v[4], cv::Point2f& top_mid, cv::Point2f& bot_mid)
{
    std::vector<cv::Point2f> p(v, v + 4);
    std::sort(p.begin(), p.end(), [](const cv::Point2f& a, const cv::Point2f& b) {
        if (a.y != b.y) return a.y < b.y;
        return a.x < b.x;
    });
    top_mid = (p[0] + p[1]) * 0.5f;
    bot_mid = (p[2] + p[3]) * 0.5f;
}
// 七条配对门槛
// pass[] 顺序: 长度比/角度差/倾斜一致性/间距/长边角/上下边落差/中线角
static void CheckPair(const ArmorLight& a, const LightBar& L, const LightBar& R,
                      const detection_node::detectionConfig& cfg, bool pass[7])
{
    const float gap = std::fabs(L.center.x - R.center.x);
    const float ratio = static_cast<float>(cfg.pair_max_gap_ratio);
    const bool tilt_applicable = std::fabs(L.angle - R.angle) < 1.0f;
    pass[0] = a.min_len_ratio_debug  >= static_cast<float>(cfg.pair_min_len_ratio);
    pass[1] = a.max_angle_diff_debug <= static_cast<float>(cfg.pair_max_angle_diff);
    pass[2] = !(tilt_applicable && cfg.pair_same_tilt && L.angle * R.angle < 0.0f);
    pass[3] = !(gap > ratio * L.length && gap > ratio * R.length);
    pass[4] = a.min_long_angle_debug >= static_cast<float>(cfg.pair_min_long_angle);
    pass[5] = a.max_edge_dy_debug    <= static_cast<float>(cfg.pair_max_edge_dy);
    pass[6] = a.angle_mid >= static_cast<float>(cfg.pair_min_mid_angle);
}
// 正式配对
// 枚举两两组合, 过七条门槛后按角度差+长度比排序
// 贪心占灯条
static vector<ArmorPair> Pairing(const vector<LightBar>& bars,
                                 const detection_node::detectionConfig& cfg)
{
    const int max_use = std::max(1, static_cast<int>(cfg.pair_max_use));
    struct ScoredPair { int i; int j; float score; };
    vector<ScoredPair> cand;
    for (int i = 0; i < static_cast<int>(bars.size()); ++i) {
        for (int j = i + 1; j < static_cast<int>(bars.size()); ++j) {
            const LightBar& L = bars[i];
            const LightBar& R = bars[j];
            const ArmorLight armor = MakeArmorLight(L, R);
            bool pass[7];
            CheckPair(armor, L, R, cfg, pass);
            bool ok = true;
            for (int t = 0; t < 7; ++t) ok = ok && pass[t];
            if (!ok) continue;
            const float ang_cost = armor.max_angle_diff_debug /
                                   std::max(1e-3f, static_cast<float>(cfg.pair_max_angle_diff));
            const float len_cost = 1.0f - armor.min_len_ratio_debug;
            ScoredPair sp;
            sp.i = i;
            sp.j = j;
            sp.score = ang_cost + len_cost;
            cand.push_back(sp);
        }
    }
    std::sort(cand.begin(), cand.end(),
              [](const ScoredPair& a, const ScoredPair& b) { return a.score < b.score; });
    vector<int> used(bars.size(), 0);
    vector<ArmorPair> pairs;
    for (size_t k = 0; k < cand.size(); ++k) {
        const ScoredPair& sp = cand[k];
        if (used[sp.i] >= max_use || used[sp.j] >= max_use) continue;
        ++used[sp.i];
        ++used[sp.j];
        ArmorPair pr;
        pr.i = sp.i;
        pr.j = sp.j;
        pairs.push_back(pr);
    }
    std::sort(pairs.begin(), pairs.end(),
              [](const ArmorPair& a, const ArmorPair& b) { return a.i < b.i; });
    return pairs;
}
// 调试配对
// 只按间距放行, 用来展示漏配对
static vector<ArmorPair> Pairing_debug(const vector<LightBar>& bars,
                                       const detection_node::detectionConfig& cfg)
{
    const float max_gap_ratio = static_cast<float>(cfg.pair_max_gap_ratio);
    vector<ArmorPair> pairs_debug;
    for (int i = 0; i < static_cast<int>(bars.size()); ++i) {
        for (int j = i + 1; j < static_cast<int>(bars.size()); ++j) {
            const LightBar& L = bars[i];
            const LightBar& R = bars[j];
            const float gap = std::fabs(L.center.x - R.center.x);
            if (gap > max_gap_ratio * L.length && gap > max_gap_ratio * R.length) continue;
            ArmorPair pr;
            pr.i = i;
            pr.j = j;
            pairs_debug.push_back(pr);
        }
    }
    return pairs_debug;
}
// 组装 ArmorDetection
// light_bars 全发, armors 只发正式配对, bar_pairs 连调试组合一起发
// large 用灯条间距/灯条长度比判定
static void PublishDetection(const vector<LightBar>& bars,
                             const vector<ArmorPair>& pairs,
                             const vector<ArmorPair>& pairs_debug,
                             const std_msgs::Header& hdr,
                             const detection_node::detectionConfig& cfg)
{
    detection_node::ArmorDetection msg;
    msg.header = hdr;
    vector<int> used(bars.size(), 0);
    for (size_t k = 0; k < pairs.size(); ++k) {
        used[pairs[k].i] = 1;
        used[pairs[k].j] = 1;
    }
    msg.light_bars.resize(bars.size());
    for (size_t i = 0; i < bars.size(); ++i) {
        const LightBar& b = bars[i];
        detection_node::LightBar& m = msg.light_bars[i];
        m.top.x    = b.top.x;
        m.top.y    = b.top.y;
        m.top.z    = 0.f;
        m.bottom.x = b.bottom.x;
        m.bottom.y = b.bottom.y;
        m.bottom.z = 0.f;
        m.center.x = b.center.x;
        m.center.y = b.center.y;
        m.center.z = 0.f;
        m.angle    = b.angle;
        m.length   = b.length;
        m.paired   = used[i] != 0;
    }
    const float size_ratio = static_cast<float>(cfg.armor_size_ratio);
    msg.armors.resize(pairs.size());
    for (size_t k = 0; k < pairs.size(); ++k) {
        const ArmorLight a = MakeArmorLight(bars[pairs[k].i], bars[pairs[k].j]);
        detection_node::Armor& m = msg.armors[k];
        m.id              = static_cast<uint32_t>(k);
        // 间距相对灯条长度够大就当大装甲板
        m.large           = a.max_gap_ratio_debug > size_ratio;
        m.left_bar_index  = static_cast<uint32_t>(pairs[k].i);
        m.right_bar_index = static_cast<uint32_t>(pairs[k].j);
        for (int j = 0; j < 4; ++j) {
            m.vertices[j].x = a.vertices[j].x;
            m.vertices[j].y = a.vertices[j].y;
            m.vertices[j].z = 0.f;
        }
        m.center.x = a.center.x;
        m.center.y = a.center.y;
        m.center.z = 0.f;
        m.width            = a.width;
        m.height           = a.height;
        m.angle_long_size  = a.angle_longSize;
        m.angle_short_size = a.angle_shortSize;
        m.angle_mid        = a.angle_mid;
    }
    auto ArmorIndexOf = [&pairs](int i, int j) -> int {
        for (size_t k = 0; k < pairs.size(); ++k)
            if (pairs[k].i == i && pairs[k].j == j) return static_cast<int>(k);
        return -1;
    };
    msg.bar_pairs.resize(pairs_debug.size());
    for (size_t k = 0; k < pairs_debug.size(); ++k) {
        const int i = pairs_debug[k].i;
        const int j = pairs_debug[k].j;
        const ArmorLight a = MakeArmorLight(bars[i], bars[j]);
        bool pass[7];
        CheckPair(a, bars[i], bars[j], cfg, pass);
        detection_node::BarPair& m = msg.bar_pairs[k];
        const int armor_index = ArmorIndexOf(i, j);
        m.left_bar_index  = static_cast<uint32_t>(i);
        m.right_bar_index = static_cast<uint32_t>(j);
        m.accepted        = (armor_index >= 0);
        m.armor_index     = static_cast<int32_t>(armor_index);
        m.all_criteria_pass = true;
        for (int t = 0; t < 7; ++t) {
            m.criteria[t] = pass[t];
            m.all_criteria_pass = m.all_criteria_pass && pass[t];
        }
        m.gap_ratio  = a.max_gap_ratio_debug;
        m.angle_diff = a.max_angle_diff_debug;
        m.len_ratio  = a.min_len_ratio_debug;
        m.long_angle = a.min_long_angle_debug;
        m.edge_dy    = a.max_edge_dy_debug;
        m.mid_angle  = a.angle_mid;
    }
    if (pub_armor_detection) pub_armor_detection.publish(msg);
}
// 检测主流程
// 轮廓 -> 面积过滤 -> 最小外接矩形 -> 灯条 -> 配对 -> 画图 -> 发布
static void FindArmor(const cv::Mat& img_mask, cv::Mat& img_debug, cv::Mat& img_armor,
                      const std_msgs::Header& hdr,
                      const detection_node::detectionConfig& cfg){
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(img_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) {
        PublishDetection(std::vector<LightBar>(), std::vector<ArmorPair>(),
                         std::vector<ArmorPair>(), hdr, cfg);
        img_armor = img_debug.clone();
        return;
    }
    std::vector<LightBar> bars;
    for (const auto& c : contours) {
        // 面积太小的轮廓直接丢
        if (cv::contourArea(c) < static_cast<double>(cfg.min_area)) continue;
        // 灯条是细长条, 用最小外接矩形拿方向和长短边
        const cv::RotatedRect rect = cv::minAreaRect(c);
        cv::Point2f vertices[4];
        rect.points(vertices);
        cv::Point2f top_mid, bot_mid;
        TopBottomMid(vertices, top_mid, bot_mid);
        const cv::Point2f d = top_mid - bot_mid;
        const float length = std::sqrt(d.x * d.x + d.y * d.y);
        const float long_side = std::max(rect.size.width, rect.size.height);
        // 上下中点距离必须接近长边, 不像灯条的斜矩形丢掉
        if (length < 0.95f * long_side) continue;
        const float angle = static_cast<float>(std::atan2(d.x, -d.y) * 180.0 / CV_PI);
        // if (std::fabs(angle) > 60.f) continue;
        LightBar bar;
        bar.top    = top_mid;
        bar.bottom = bot_mid;
        bar.center = (top_mid + bot_mid) * 0.5f;
        bar.angle  = angle;
        bar.length = length;
        bars.push_back(bar);
    }
    std::sort(bars.begin(), bars.end(),
              [](const LightBar& a, const LightBar& b) { return a.center.x < b.center.x; });
    for (const auto& b : bars) {
        cv::line(img_debug, b.top, b.bottom, cv::Scalar(0, 255, 0), 2);
        cv::circle(img_debug, b.top, 3, cv::Scalar(0, 0, 255), -1);
        cv::circle(img_debug, b.bottom, 3, cv::Scalar(0, 0, 255), -1);
        cv::putText(img_debug, cv::format("%.1f", b.angle),
                    cv::Point(cvRound(b.top.x) + 6, cvRound(b.top.y) - 6),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    }
    const std::vector<ArmorPair> pairs = Pairing(bars, cfg);
    //Pairing_debug
    const std::vector<ArmorPair> pairs_debug = Pairing_debug(bars, cfg);
    PublishDetection(bars, pairs, pairs_debug, hdr, cfg);
        for (size_t k = 0; k < pairs.size(); ++k) {
        const ArmorLight armor = MakeArmorLight(bars[pairs[k].i], bars[pairs[k].j]);
        const ArmorLight armor_debug = MakeArmorLight(bars[pairs[k].i], bars[pairs[k].j]);
        for (int j = 0; j < 4; ++j) {
            cv::line(img_debug, armor.vertices[j], armor.vertices[(j + 1) % 4],
                     cv::Scalar(255, 0, 255), 2);
            cv::putText(img_debug, cv::format("%d", j + 1),
                        cv::Point(cvRound(armor.vertices[j].x) - 15,
                                  cvRound(armor.vertices[j].y) - 5),
                        cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
        }
        cv::line(img_debug, armor_debug.vertices[0], armor_debug.vertices[2], cv::Scalar(255, 255, 255), 1);
        cv::line(img_debug, armor_debug.vertices[1], armor_debug.vertices[3], cv::Scalar(255, 255, 255), 1);
        cv::line(img_debug, armor.vertices[0], armor.vertices[2], cv::Scalar(128, 0, 128), 1);
        cv::line(img_debug, armor.vertices[1], armor.vertices[3], cv::Scalar(128, 0, 128), 1);
        cv::line(img_debug, bars[pairs[k].i].center, bars[pairs[k].j].center,
                 cv::Scalar(0, 255, 255), 1);
        cv::circle(img_debug, armor.mid, 2, cv::Scalar(0, 255, 255), -1);
        cv::circle(img_debug, armor.center, 4, cv::Scalar(0, 0, 255), -1);
        cv::putText(img_debug, cv::format("P%d %.0fx%.0f", static_cast<int>(k),
                                          armor.width, armor.height),
                    cv::Point(cvRound(armor.center.x) - 24, cvRound(armor.center.y) - 8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 0, 255), 1, cv::LINE_AA);
        bool pass[7];
        CheckPair(armor, bars[pairs[k].i], bars[pairs[k].j], cfg, pass);
        DrawPairHud(img_debug, armor, bars[pairs[k].i], bars[pairs[k].j], pass,
                    cv::Point(cvRound(armor.center.x) + 20,
                              cvRound(armor.center.y) + 40));
    }
    img_armor = img_debug.clone();
    int bad = 0;
    for (size_t k = 0; k < pairs_debug.size(); ++k) {
        bool accepted = false;
        for (size_t t = 0; t < pairs.size(); ++t) {
            if (pairs[t].i == pairs_debug[k].i && pairs[t].j == pairs_debug[k].j) {
                accepted = true;
                break;
            }
        }
        if (accepted) continue;
        const ArmorLight armor_debug = MakeArmorLight(bars[pairs_debug[k].i], bars[pairs_debug[k].j]);
        bool pass[7];
        CheckPair(armor_debug, bars[pairs_debug[k].i], bars[pairs_debug[k].j], cfg, pass);
        bool all_ok = true;
        for (int t = 0; t < 7; ++t) all_ok = all_ok && pass[t];
        if (all_ok) continue;
        for (int j = 0; j < 4; ++j)
            cv::line(img_debug, armor_debug.vertices[j], armor_debug.vertices[(j + 1) % 4],
                     cv::Scalar(255, 255, 255), 1);
        cv::line(img_debug, bars[pairs_debug[k].i].center, bars[pairs_debug[k].j].center,
                 cv::Scalar(0, 255, 255), 1);
        cv::circle(img_debug, armor_debug.mid, 2, cv::Scalar(0, 255, 255), -1);
        DrawPairHud(img_debug, armor_debug,
                    bars[pairs_debug[k].i], bars[pairs_debug[k].j], pass,
                    cv::Point(cvRound(armor_debug.center.x) + 20,
                              cvRound(armor_debug.center.y) - 110));
        ++bad;
    }
    cv::putText(img_debug, cv::format("bars=%d pairs=%d bad=%d",
                                      static_cast<int>(bars.size()),
                                      static_cast<int>(pairs.size()),
                                      bad),
                cv::Point(10, 62), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
}
// 画七项配对指标
// 白色通过, 红色失败
static void DrawPairHud(cv::Mat& img, const ArmorLight& a, const LightBar& L, const LightBar& R,
                        const bool pass[7], const cv::Point& org)
{
    const std::string txt[7] = {
        cv::format("1 len=%.2f",  a.min_len_ratio_debug),
        cv::format("2 ang=%.1f",  a.max_angle_diff_debug),
        cv::format("3 tilt=%s",   (std::fabs(L.angle - R.angle) < 1.0f)
                                   ? ((L.angle * R.angle < 0.0f) ? "opp" : "ok")
                                   : "n/a"),
        cv::format("4 gap=%.2f",  a.max_gap_ratio_debug),
        cv::format("5 long=%.1f", a.min_long_angle_debug),
        cv::format("6 edge=%.1f", a.max_edge_dy_debug),
        cv::format("7 mid=%.1f",  a.angle_mid)
    };
    for (int t = 0; t < 7; ++t)
        cv::putText(img, txt[t], org + cv::Point(0, t * 15),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42,
                    pass[t] ? cv::Scalar(255, 255, 255) : cv::Scalar(0, 0, 255),
                    1, cv::LINE_AA);
}

// nodelet 版 detection_hsv
// 逻辑和 detection_hsv.cpp 一致, 只是把 main 里的初始化搬到 onInit
// 全局状态沿用原节点, 一个 manager 里只加载一个实例
class DetectionHsvNodelet : public nodelet::Nodelet {
public:
    void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        ros::NodeHandle pnh = getPrivateNodeHandle();

        sub_img_ = nh.subscribe("/hk_camera/image_raw/compressed", 1, ImageCallback);
        pub_img_mask = nh.advertise<sensor_msgs::Image>("/hk_camera/image_mask", 1);
        pub_img_mask_debug = nh.advertise<sensor_msgs::Image>("/hk_camera/image_mask_debug", 1);
        pub_img_mask_armor = nh.advertise<sensor_msgs::Image>("/hk_camera/image_mask_armor", 1);
        pub_armor_detection = nh.advertise<::detection_node::ArmorDetection>(kArmorDetectionTopic, 10);

        cfg_server_.reset(new dynamic_reconfigure::Server<::detection_node::detectionConfig>(pnh));
        cfg_server_->setCallback([](::detection_node::detectionConfig& cfg, uint32_t level) {
            cfgCallback(cfg, level);
        });
    }

private:
    ros::Subscriber sub_img_;
    boost::shared_ptr<dynamic_reconfigure::Server<::detection_node::detectionConfig> > cfg_server_;
};
PLUGINLIB_EXPORT_CLASS(DetectionHsvNodelet, nodelet::Nodelet)
