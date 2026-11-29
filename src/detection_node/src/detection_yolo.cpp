// detection_yolo
// 输入: /hk_camera/image_raw/compressed
// 模型: model/armor_fp32.onnx, 由 OpenCV 5.1 dnn 加载
// 流程: 等比缩放+居中 pad -> RGB -> /255 -> forward -> 颜色/ID/四角解码 -> NMS -> ArmorDetection
// 输出: /detection_node/armor_detection
// 调试: /hk_camera/image_yolo_debug
// 不打印日志

#include<ros/ros.h>
#include<ros/package.h>
#include<sensor_msgs/CompressedImage.h>
#include<sensor_msgs/Image.h>
#include<detection_node/ArmorDetection.h>
#include<opencv2/opencv.hpp>
#include<opencv2/dnn.hpp>
#include<algorithm>
#include<cmath>
#include<string>
#include<vector>

using namespace std;

static const char* kInputTopic = "/hk_camera/image_raw/compressed";
static const char* kDetectionTopic = "/detection_node/armor_detection";
static const char* kDebugTopic = "/hk_camera/image_yolo_debug";

// 解码后的一个候选
// quad 已经还原到原图坐标, 顺序为左上/右上/右下/左下
struct Candidate {
    cv::Point2f quad[4];   // 四个角点, 原图像素
    cv::Rect2f box;        // 四点的轴对齐包围盒, 给 NMS 用
    float score = 0.0f;    // 颜色分数 * ID 分数
    int color = 0;         // 0 蓝, 1 红, 2 off
    int cls = 0;           // 装甲板 ID 类别
};

// 每帧预处理结果
// 只算一次, 反算角点和 HUD 都用同一份
// 不能拿别的帧再算, 否则 scale/pad 对不上
struct PreprocessInfo {
    int input_w = 640;      // 模型输入宽
    int input_h = 480;      // 模型输入高
    int pad_value = 124;    // 居中 padding 的灰度值
    float scale = 1.0f;     // 等比例缩放系数, 原图 -> 输入
    int pad_x = 0;          // 左侧 padding
    int pad_y = 0;          // 顶部 padding
    int orig_w = 0;         // 原图宽, 反算角点用
    int orig_h = 0;         // 原图高
};

// 预处理状态
// 每帧写一次, 角点反算和 HUD 都读它
static PreprocessInfo g_pre;

// 网络和运行状态
static cv::dnn::Net g_net;
static bool g_model_ok = false;
static bool g_use_blue = true;          // true 只留蓝色, false 只留红色
static double g_conf_thresh = 0.45f;    // 颜色分 * ID 分
static double g_color_thresh = 0.30f;   // 颜色头单独门槛
static double g_id_thresh = 0.30f;      // ID 头单独门槛
static double g_nms_thresh = 0.45f;     // 四点框 IoU 阈值
static int g_max_det = 20;              // 最多保留几个
static double g_min_fps = 0.0;          // 统计
static double g_max_fps = 0.0;
static int g_warmup = 10;               // 前 10 帧不计
static double g_avg_ms = 0.0;           // 指数滑动平均耗时
static long g_timed_frames = 0;
static ros::Publisher g_pub_det;
static ros::Publisher g_pub_debug;
static bool g_debug_enable = true;  // 调试图总开关
static double g_debug_fps = 10.0;   // 调试图限频, 0 表示每帧
static ros::Time g_last_debug_stamp;

// 类别到大小装甲板
// 0/1/6/7/8 当大板, 2/3/4/5 当小板
static bool IsLargeClass(int cls) {
    // 0 sentinel, 1 hero, 6 outpost, 7/8 base 当大板
    // 2/3/4/5 当小板
    return cls == 0 || cls == 1 || cls >= 6;
}

// 方向向量转竖直夹角
// 范围 (-90, 90]
static float LineAngleFromVertical(const cv::Point2f& d) {
    float a = static_cast<float>(std::atan2(d.x, -d.y) * 180.0 / CV_PI);
    if (a > 90.f) a -= 180.f;
    if (a <= -90.f) a += 180.f;
    return a;
}

// 轴对齐矩形 IoU
// 四点框先退化成包围盒再比
static float IoU(const cv::Rect2f& a, const cv::Rect2f& b) {
    const float x1 = std::max(a.x, b.x);
    const float y1 = std::max(a.y, b.y);
    const float x2 = std::min(a.x + a.width, b.x + b.width);
    const float y2 = std::min(a.y + a.height, b.y + b.height);
    const float w = std::max(0.f, x2 - x1);
    const float h = std::max(0.f, y2 - y1);
    const float inter = w * h;
    const float uni = a.width * a.height + b.width * b.height - inter;
    return uni > 1e-6f ? inter / uni : 0.f;
}

// 四点包围盒
// NMS 只用这个粗框
static cv::Rect2f BoundingRect(const cv::Point2f q[4]) {
    float x0 = q[0].x, x1 = q[0].x, y0 = q[0].y, y1 = q[0].y;
    for (int i = 1; i < 4; ++i) {
        x0 = std::min(x0, q[i].x);
        x1 = std::max(x1, q[i].x);
        y0 = std::min(y0, q[i].y);
        y1 = std::max(y1, q[i].y);
    }
    return cv::Rect2f(x0, y0, x1 - x0, y1 - y0);
}

// 加载 ONNX
// 失败不抛到上层, 返回 false, 后续每帧画错误提示
static bool BuildModel(const string& path) {
    try {
        g_net = cv::dnn::readNetFromONNX(path);
        g_net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    } catch (const cv::Exception&) {
        g_model_ok = false;
        return false;
    }
    g_model_ok = !g_net.empty();
    return g_model_ok;
}

// 发布 BGR 调试图
// 直接 memcpy 到 sensor_msgs::Image
static void PublishDebug(const cv::Mat& img, const std_msgs::Header& hdr) {
    if (img.empty()) return;
    sensor_msgs::Image msg;
    msg.header = hdr;
    msg.height = img.rows;
    msg.width = img.cols;
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = img.cols * 3;
    msg.data.assign(img.data, img.data + img.total() * img.elemSize());
    g_pub_debug.publish(msg);
}

// 把候选转成 ArmorDetection
// 每个候选拆成左右两根灯条, armors[i] 引用这两根
// 下游 solution 只看 armors 的 vertices/大板标记
static void PublishDetection(const vector<Candidate>& dets, const std_msgs::Header& hdr,
                             const cv::Size& img_size) {
    detection_node::ArmorDetection msg;
    msg.header = hdr;
    msg.light_bars.resize(dets.size() * 2);
    msg.armors.resize(dets.size());

    for (size_t i = 0; i < dets.size(); ++i) {
        const Candidate& d = dets[i];
        const cv::Point2f tl = d.quad[0], tr = d.quad[1], br = d.quad[2], bl = d.quad[3];

        detection_node::LightBar& L = msg.light_bars[i * 2];
        L.top.x = tl.x; L.top.y = tl.y; L.top.z = 0.f;
        L.bottom.x = bl.x; L.bottom.y = bl.y; L.bottom.z = 0.f;
        L.center.x = 0.5f * (tl.x + bl.x);
        L.center.y = 0.5f * (tl.y + bl.y);
        L.center.z = 0.f;
        L.angle = LineAngleFromVertical(bl - tl);
        L.length = static_cast<float>(cv::norm(bl - tl));
        L.paired = true;

        detection_node::LightBar& R = msg.light_bars[i * 2 + 1];
        R.top.x = tr.x; R.top.y = tr.y; R.top.z = 0.f;
        R.bottom.x = br.x; R.bottom.y = br.y; R.bottom.z = 0.f;
        R.center.x = 0.5f * (tr.x + br.x);
        R.center.y = 0.5f * (tr.y + br.y);
        R.center.z = 0.f;
        R.angle = LineAngleFromVertical(br - tr);
        R.length = static_cast<float>(cv::norm(br - tr));
        R.paired = true;

        detection_node::Armor& a = msg.armors[i];
        a.id = static_cast<uint32_t>(i);
        a.large = IsLargeClass(d.cls);
        a.left_bar_index = static_cast<uint32_t>(i * 2);
        a.right_bar_index = static_cast<uint32_t>(i * 2 + 1);

        const cv::Point2f q[4] = {tl, tr, br, bl};
        for (int j = 0; j < 4; ++j) {
            a.vertices[j].x = q[j].x;
            a.vertices[j].y = q[j].y;
            a.vertices[j].z = 0.f;
        }
        a.center.x = 0.25f * (tl.x + tr.x + br.x + bl.x);
        a.center.y = 0.25f * (tl.y + tr.y + br.y + bl.y);
        a.center.z = 0.f;
        a.width = 0.5f * (static_cast<float>(cv::norm(tr - tl)) +
                          static_cast<float>(cv::norm(br - bl)));
        a.height = 0.5f * (static_cast<float>(cv::norm(bl - tl)) +
                           static_cast<float>(cv::norm(br - tr)));
        const cv::Point2f e_top = tr - tl;
        const cv::Point2f e_right = br - tr;
        const bool long_is_top = a.width >= a.height;
        a.angle_long_size = LineAngleFromVertical(long_is_top ? e_top : e_right);
        a.angle_short_size = LineAngleFromVertical(long_is_top ? e_right : e_top);
        a.angle_mid = std::fabs(LineAngleFromVertical(
            0.5f * (tr + br) - 0.5f * (tl + bl)));
        (void)img_size;
    }
    if (g_pub_det) g_pub_det.publish(msg);
}

// 图像入口
// 解码 -> 预处理 -> forward -> 解码/过滤/NMS -> 排序 -> 发布和画图
static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg) {
    if (msg->data.empty()) return;

    const double t_start = static_cast<double>(cv::getTickCount());
    cv::Mat raw(1, static_cast<int>(msg->data.size()), CV_8U,
                const_cast<uint8_t*>(msg->data.data()));
    // 720p 原图先按 1/2 解码
    // 模型输入本来就是 640x480, 解码到 640x360 后再缩放到画布
    // 网络看到的像素和全解码再 resize 基本一致, 但省掉一次全尺寸解码
    int decode_scale = 2;
    cv::Mat img = cv::imdecode(raw, cv::IMREAD_REDUCED_COLOR_2);
    if (img.empty() || img.cols * 2 < 640) {
        decode_scale = 1;
        img = cv::imdecode(raw, cv::IMREAD_COLOR);
    }
    if (img.empty()) return;

    if (!g_model_ok) {
        cv::Mat dbg = img.clone();
        cv::putText(dbg, "YOLO model load failed", cv::Point(10, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2,
                    cv::LINE_AA);
        PublishDebug(dbg, msg->header);
        return;
    }

    // 模型协议: BGR->RGB, 等比缩放到 640x480, 居中 pad 124, 再 /255
    // scale/pad 存进 g_pre, 后面反算角点和 HUD 都用这一份
    const int W = g_pre.input_w;
    const int H = g_pre.input_h;
    const int orig_w = img.cols * decode_scale;
    const int orig_h = img.rows * decode_scale;
    const float scale = std::min(static_cast<float>(W) / orig_w,
                                 static_cast<float>(H) / orig_h);
    const int nw = std::max(1, static_cast<int>(std::round(orig_w * scale)));
    const int nh = std::max(1, static_cast<int>(std::round(orig_h * scale)));
    const int px = (W - nw) / 2;
    const int py = (H - nh) / 2;
    g_pre.scale = scale;
    g_pre.pad_x = px;
    g_pre.pad_y = py;
    g_pre.orig_w = orig_w;
    g_pre.orig_h = orig_h;

    cv::Mat canvas(H, W, CV_8UC3, cv::Scalar(g_pre.pad_value, g_pre.pad_value,
                                            g_pre.pad_value));
    cv::Mat resized;
    cv::resize(img, resized, cv::Size(nw, nh));
    resized.copyTo(canvas(cv::Rect(px, py, nw, nh)));

    cv::Mat blob = cv::dnn::blobFromImage(canvas, 1.0 / 255.0, cv::Size(W, H),
                                          cv::Scalar(), true, false, CV_32F);
    g_net.setInput(blob);
    cv::Mat out;
    try {
        out = g_net.forward();
    } catch (const cv::Exception&) {
        return;
    }
    if (out.dims != 3 || out.size[1] < 21) return;

    const int rows = out.size[1];
    const int cols = out.size[2];
    cv::Mat o = out.reshape(1, rows);

    vector<Candidate> cands;
    cands.reserve(std::min(cols, 512));
    for (int i = 0; i < cols; ++i) {
        float c[4];
        for (int k = 0; k < 4; ++k) c[k] = o.ptr<float>(k)[i];
        // 颜色头: 0/1/2 三类取最大
        const int color = static_cast<int>(std::max_element(c, c + 3) - c);
        const float color_score = c[color];
        if (color_score < g_color_thresh) continue;
        if (g_use_blue && color != 0) continue;
        if (!g_use_blue && color != 1) continue;

        // ID 头: 9 类取最大, 4..12 行
        int cls = 0;
        float id_score = 0.f;
        for (int k = 0; k < 9; ++k) {
            const float v = o.ptr<float>(4 + k)[i];
            if (v > id_score) { id_score = v; cls = k; }
        }
        if (id_score < g_id_thresh) continue;

        const float score = color_score * id_score;
        if (score < g_conf_thresh) continue;

        cv::Point2f q[4];
        for (int k = 0; k < 4; ++k) {
            const float x = o.ptr<float>(13 + 2 * k)[i];
            const float y = o.ptr<float>(14 + 2 * k)[i];
            q[k].x = std::max(0.f, std::min(static_cast<float>(g_pre.orig_w - 1),
                                           (x - g_pre.pad_x) / g_pre.scale));
            q[k].y = std::max(0.f, std::min(static_cast<float>(g_pre.orig_h - 1),
                                           (y - g_pre.pad_y) / g_pre.scale));
        }
        // 模型角点顺序: 左上/左下/右下/右上
        // 输出给 PnP 的顺序: 左上/右上/右下/左下
        // 固定置换, 不随帧变化
        Candidate d;
        d.quad[0] = q[0];
        d.quad[1] = q[3];
        d.quad[2] = q[2];
        d.quad[3] = q[1];
        d.box = BoundingRect(d.quad);
        if (d.box.width < 4.f || d.box.height < 4.f) continue;
        d.score = score;
        d.color = color;
        d.cls = cls;
        cands.push_back(d);
    }

    // 先按分数降序, 高分优先保留
    std::sort(cands.begin(), cands.end(),
              [](const Candidate& a, const Candidate& b) { return a.score > b.score; });

    vector<Candidate> dets;
    for (size_t i = 0; i < cands.size() && static_cast<int>(dets.size()) < g_max_det; ++i) {
        bool keep = true;
        for (size_t j = 0; j < dets.size(); ++j) {
            if (IoU(cands[i].box, dets[j].box) > g_nms_thresh) { keep = false; break; }
        }
        if (keep) dets.push_back(cands[i]);
    }

    // 稳定输出顺序: NMS 已去重, 存活框按左上到右下排
    // 这样同一帧 ID 不会因为候选顺序变化而乱跳
    std::stable_sort(dets.begin(), dets.end(),
                     [](const Candidate& a, const Candidate& b) {
                         if (std::fabs(a.box.x - b.box.x) > 1.0f)
                             return a.box.x < b.box.x;
                         if (std::fabs(a.box.y - b.box.y) > 1.0f)
                             return a.box.y < b.box.y;
                         return a.score > b.score;
                     });

    PublishDetection(dets, msg->header, cv::Size(orig_w, orig_h));

    // 调试图只给有订阅者的时候画
    // 画框/putText/序列化会吃掉几毫秒, 30fps 时不能每帧都做
    bool draw_debug = g_debug_enable && g_pub_debug.getNumSubscribers() > 0;
    if (draw_debug && g_debug_fps > 0.0) {
        const double period = 1.0 / g_debug_fps;
        const double d = (msg->header.stamp - g_last_debug_stamp).toSec();
        if (!g_last_debug_stamp.isZero() && d >= 0.0 && d < period) draw_debug = false;
    }
    if (!draw_debug) return;
    g_last_debug_stamp = msg->header.stamp;

    cv::Mat dbg;
    if (decode_scale > 1) cv::resize(img, dbg, cv::Size(g_pre.orig_w, g_pre.orig_h));
    else dbg = img.clone();
    for (size_t i = 0; i < dets.size(); ++i) {
        const Candidate& d = dets[i];
        vector<cv::Point> pts;
        for (int j = 0; j < 4; ++j)
            pts.push_back(cv::Point(cvRound(d.quad[j].x), cvRound(d.quad[j].y)));
        cv::polylines(dbg, pts, true, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
        for (int j = 0; j < 4; ++j)
            cv::circle(dbg, pts[j], 2, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
        const cv::Point c(cvRound(0.25f * (d.quad[0].x + d.quad[1].x + d.quad[2].x + d.quad[3].x)),
                          cvRound(0.25f * (d.quad[0].y + d.quad[1].y + d.quad[2].y + d.quad[3].y)));
        const char* color_name = d.color == 0 ? "blue" : (d.color == 1 ? "red" : "off");
        cv::putText(dbg, cv::format("id=%d %s conf=%.2f", d.cls, color_name, d.score),
                    cv::Point(c.x + 6, c.y - 6), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    }

    const double elapsed = (static_cast<double>(cv::getTickCount()) - t_start) /
                           cv::getTickFrequency();
    const double fps = elapsed > 1e-9 ? 1.0 / elapsed : 0.0;
    if (g_warmup > 0) --g_warmup;
    else if (fps > 0.0) {
        g_min_fps = (g_min_fps <= 0.0 || fps < g_min_fps) ? fps : g_min_fps;
        g_max_fps = std::max(g_max_fps, fps);
        g_avg_ms += (elapsed * 1000.0 - g_avg_ms) /
                    static_cast<double>(++g_timed_frames);
    }
    cv::putText(dbg, cv::format("YOLO fps=%.1f | max=%.1f | min=%.1f | avg=%.1f ms | det=%zu",
                                fps, g_max_fps, g_min_fps, g_avg_ms, dets.size()),
                cv::Point(10, 26), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::putText(dbg, cv::format("pre: %dx%d scale=%.4f pad=(%d,%d) orig=%dx%d | OpenCV %s",
                                g_pre.input_w, g_pre.input_h, g_pre.scale,
                                g_pre.pad_x, g_pre.pad_y, g_pre.orig_w, g_pre.orig_h,
                                CV_VERSION),
                cv::Point(10, 52), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    PublishDebug(dbg, msg->header);
}

// 节点入口
// 读模型路径/阈值/输入尺寸, 加载模型, 开订阅和发布
int main(int argc, char** argv) {
    ros::init(argc, argv, "detection_yolo");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    string model_path;
    pnh.param("model_path", model_path,
              ros::package::getPath("detection_node") + "/../../model/armor_fp32.onnx");
    pnh.param("use_blue", g_use_blue, true);
    pnh.param("conf_thresh", g_conf_thresh, 0.45);
    pnh.param("color_thresh", g_color_thresh, 0.30);
    pnh.param("id_thresh", g_id_thresh, 0.30);
    pnh.param("nms_thresh", g_nms_thresh, 0.45);
    pnh.param("max_det", g_max_det, 20);
    pnh.param("input_width", g_pre.input_w, 640);
    pnh.param("input_height", g_pre.input_h, 480);
    pnh.param("pad_value", g_pre.pad_value, 124);
    pnh.param("debug_enable", g_debug_enable, true);
    pnh.param("debug_fps", g_debug_fps, 10.0);
    if (g_pre.input_w <= 0 || g_pre.input_h <= 0) {
        g_pre.input_w = 640;
        g_pre.input_h = 480;
    }
    if (g_pre.pad_value < 0) g_pre.pad_value = 0;
    if (g_pre.pad_value > 255) g_pre.pad_value = 255;

    BuildModel(model_path);
    g_pub_det = nh.advertise<detection_node::ArmorDetection>(kDetectionTopic, 10);
    g_pub_debug = nh.advertise<sensor_msgs::Image>(kDebugTopic, 1);
    ros::Subscriber sub = nh.subscribe(kInputTopic, 1, ImageCallback);
    (void)sub;
    ros::spin();
    return 0;
}
