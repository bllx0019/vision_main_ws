#include<iostream>
#include<ros/ros.h>
#include<geometry_msgs/PolygonStamped.h>
#include<sensor_msgs/CameraInfo.h>
#include<sensor_msgs/CompressedImage.h>
#include<sensor_msgs/Image.h>
#include<sensor_msgs/image_encodings.h>
#include<cv_bridge/cv_bridge.h>
#include<visualization_msgs/Marker.h>
#include<visualization_msgs/MarkerArray.h>
#include<dynamic_reconfigure/server.h>
#include<detection_node/modeling_testConfig.h>
#include<detection_node/ArmorDetection.h>
#include<tf2_ros/transform_listener.h>
#include<tf2_ros/buffer.h>
#include<tf2/exceptions.h>
#include<tf2/LinearMath/Matrix3x3.h>
#include<tf2/LinearMath/Quaternion.h>
#include<opencv2/opencv.hpp>
#include<cmath>
#include<cstdio>
#include<algorithm>
#include<mutex>
#include<string>
#include<vector>

using namespace std;

// ============================================================================
// modeling —— 四块装甲板的整车建模 + 命中点预测（rviz 可视化 + armor_predict 叠加图）
//
// 思路：同一台车上的 4 块装甲板不是 4 个独立目标，而是**同一个刚体**上的 4 个面。
// 所以只维护一套"整车状态"，再由它生成每块装甲板的位置：
//
//   x = [Cx Cy Cz vx vy vz θ ω]        （滤波系里的旋转中心 + 速度 + 方位角 + 角速度）
//   板 k 的方位角   a_k = θ + k·2π/N    （N=4 普通车，N=3 前哨站）
//   板 k 的中心     p_k = C + r_k·u(a_k) + up·h_k
//                         └ A/B 两组半径/高度 ─┘   ← 就是"装甲板高低不同"
//
// 奇数号（1、3）用 B 组半径和高度，偶数号（0、2）用 A 组：
// 想建模"前后板低、左右板高"的车，把 model_h_b 填低一点就行。
//
// 输出（都在 camera_optical_frame 下，rviz 里同时看到"现在的板"和"预测的板"）：
//   MarkerArray  /detection_node/armor_model     序号 0..3 = 当前建模的 4 块板
//                                                序号 4..7 = t_hit 时刻预测的 4 块板
//                                                序号 8..   = 命中板高亮、旋转圆、文字
//   Image        /hk_camera/image_armor_predict  clone 自 /hk_camera/image_raw/compressed，
//                                                把建模/预测的板按内参投回图像画上去
//
// 看不见的板怎么建模：一帧里最多只看得见 1 块完整装甲板，其余的板往往只露出灯条
// （侧身时甚至只剩一根）。这些灯条成不了框，draft 会把它们单独发到
// /detection_node/light_bars；本节点把它们**关联到模型里 8 条板边缘**（4 块板 × 2 根灯条），
// 再用"预测灯条中心的像素误差"做 EKF 更新 —— 这样即使那块板完全看不见，
// 它的灯条也在替它说话，模型的 θ / ω / 中心位置能被持续修正。
//
// 看不见的板怎么建模：一帧里最多只看得见 1 块完整装甲板，其余的板往往只露出灯条
// （侧身时甚至只剩一根）。这些灯条成不了框，draft 会把它们单独发到
// /detection_node/light_bars；本节点把它们**关联到模型里 8 条板边缘**（4 块板 × 2 根灯条），
// 然后用"预测灯条中心的像素误差"做 EKF 更新 —— 这样即使那块板完全看不见，
// 它的灯条也在替它说话，模型的 θ / ω / 中心位置能被持续修正。
//
// 参考的公开实现（细节见 modeling_readme.md）：
//   * 同济大学 SuperPower  sp_vision_25 —— Target 的状态就是
//     [x, vx, y, vy, z, vz, a, w, r, l, h]，其中 l=r2−r1、h=z2−z1 就是两组装甲板的
//     半径差/高度差；armor_xyza_list() 一次性给出 4 块板的空间位置。本项目照这个模型实现。
//   * 深圳大学 RP_Infantry_Plus —— 传统视觉 + PnP，把预测交给下位机；本项目把预测做在视觉里。
// ============================================================================

// ---- 话题 / 坐标系 ----
static const char* kArmorQuadTopic  = "/detection_node/armor_quad";      // 来自 detection_hsv_draft
static const char* kArmorDetTopic   = "/detection_node/armor_detection"; // 来自 detection_hsv（新链路）
static const char* kCameraInfoTopic = "/hk_camera/camera_info";
static const char* kLightBarTopic   = "/detection_node/light_bars";   // draft 发的"没配上对的灯条"
static const char* kImageTopic      = "/hk_camera/image_raw/compressed";
static const char* kMarkerTopic     = "/detection_node/armor_model_test";
static const char* kPredictImgTopic = "/hk_camera/image_armor_predict_test";
static const char* kViewImgTopic    = "/hk_camera/image_armor_view_test";   // test view
static const char* kBaseFrame       = "base_link";                       // 用它的 +z 当竖直方向
static const char* kNodeName        = "modeling_test";

// ---- EKF 维数 ----
// 按图纸重建：车体是矩形（宽 W0、深 L0），四块板分别贴在四条边上、各居中。
//   a = W0/2（半宽，左右两块板到中心的距离，奇数号）
//   b = L0/2（半深，前后两块板到中心的距离，偶数号）
//   L1 = 板宽（= 两根灯条中心距，就是我们 cfg 里的 armor_*_w）
// 图纸里的关系：W0 = L1 + 2·L3、L0 = L1 + 2·L4、L3 = L2·cosθ、L4 = L2·sinθ
// 对应到本模型：L3 = a − L1/2、L4 = b − L1/2、L2 = hypot(L3,L4)、θ = atan2(L4,L3)
static const int    kStateN   = 10;     // [Px Py Pz vx vy vz φ ω a b]
static const int    kHalfA    = 8;      // 半宽 a
static const int    kHalfB    = 9;      // 半深 b
static const double kHalfMin  = 0.06;   // 半宽/半深的物理范围（米）
static const double kHalfMax  = 0.30;
static const int    kMeasN    = 4;      // [px py pz a_k]
static const double kOmegaMax = 15.0;   // 角速度上限 rad/s（≈2.4 圈/秒）

// 单块装甲板的 PnP 结果（相机坐标系）
struct ArmorPose {
    bool        valid  = false;
    cv::Vec3d   tvec{0.0, 0.0, 0.0};
    cv::Matx33d R = cv::Matx33d::eye();
    double      reproj     = 0.0;
    double      reproj_con = 0.0;
    double      tilt_deg   = 0.0;
    double      roll       = 0.0;   // 板面内左右倾角（绕法线，rad）：图 2 的 L1 与 x 轴夹角
};

// 一个坐标系变换（parent <- child）
struct TfPose {
    cv::Vec3d   t = cv::Vec3d(0.0, 0.0, 0.0);
    cv::Matx33d R = cv::Matx33d::eye();
};

// 建模出来的一块装甲板（滤波系或相机系，看是谁在用）
struct Plate {
    int         k = 0;                    // 编号 0..N-1
    cv::Vec3d   p;                        // 装甲板中心
    cv::Matx33d R = cv::Matx33d::eye();   // 装甲板姿态（和实测 armour 的轴系一致）
    double      az = 0.0;                 // 外法线方位角（滤波系里才有意义）
    double      r  = 0.0;                 // 半径
    double      h  = 0.0;                 // 高度差
    double      w  = 0.12;                // 这块板的宽度（两根灯条中心距）
};

// draft 发来的一根灯条（像素）
struct BarObs {
    cv::Point2f top, bottom;
    double      angle = 0.0;      // 相对竖直方向的夹角（度）
    double      len   = 0.0;      // 像素长度
};

// 暂存的一根灯条：已经解到滤波系里的 3D 点 + 时间戳
struct BarCache {
    cv::Vec3d   p;                      // 灯条中心（滤波系）
    ros::Time   stamp;
    cv::Point2f top, bottom;            // 像素（画叠加图用）
    int         k    = -1;              // 上次关联到的板号
    int         side = 0;
    double      ratio = 1.0;            // 观测/预测灯条长度比（被车体切短就会很小）
};

// 逐板运动学：同一块板相邻两次观测，用来算 ω / 旋转半径
struct PlateKin {
    bool        valid = false;
    cv::Vec3d   p;                      // 板中心（滤波系）
    double      az = 0.0;               // 外法线方位角
    ros::Time   stamp;
};

// 叠加图里要画的灯条观测 + 它的关联结果
struct BarDraw {
    cv::Point2f top, bottom;
    int         k    = -1;        // 关联到第几块板
    int         side = 0;         // 0 / 1 = 板的两侧
    bool        matched = false;
    cv::Point2f pred;             // 模型预测的这根灯条中心（像素）
};

// 整车状态
struct TargetModel {
    bool         init  = false;
    cv::Mat      x;                       // kStateN x 1
    cv::Mat      P;                       // kStateN x kStateN
    ros::Time    stamp;
    std::string  frame;                   // 滤波坐标系
    cv::Vec3d    up;                      // 竖直方向
    cv::Vec3d    e1, e2;                  // 水平基（e1 × e2 = up）
    int          plate_num = 4;           // 一圈几块板
    double       h[2] = {0.0, 0.0};       // A/B 两组高度差（初值，学会后用 hz[]）
    int          last_id = 0;             // 上一帧匹配到的板号
    bool         large   = false;         // 实测那块是大装甲还是小装甲（决定板宽）
    double       tilt_deg = 15.0;         // 板面与铅垂线的夹角（关联灯条用）
    bool         coplanar = true;         // 四块板中心同一平面；径向到板面 75°
    double       roll     = 0.0;          // 板面内左右倾角（rad）：图 2 的 L1-x 夹角，低通后用于建板
    bool         roll_ok  = false;
    // 每块板自己的宽度（两根灯条中心距，米）：偶数号（前/后）默认小装甲 0.12，
    // 奇数号（左/右）默认大装甲 0.235；看到实物后按 k 更新。
    double       plate_w[8] = {0.12, 0.235, 0.12, 0.235, 0.12, 0.235, 0.12, 0.235};
    double       plate_h  = 0.058;        // 灯条长度（米）
    // ---- 暂存的灯条：3D 点在滤波系里，可以跨帧用（半径对旋转不变）----
    std::vector<BarCache> cache;
    // ---- 每块板自己的高度记忆：同圆法只给 xy，z 必须靠"这块板以前被直接看到时"的高度 ----
    double       hz[8]      = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    bool         hz_ok[8]   = {false, false, false, false, false, false, false, false};
    // ---- 最近一次实测到的装甲板（给灯条做弦长用的另一个圆上点）----
    cv::Vec3d    last_armor_p = cv::Vec3d(0.0, 0.0, 0.0);
    cv::Matx33d  last_armor_R = cv::Matx33d::eye();   // 最近一次实测板的姿态（含 PnP roll）
    int          last_armor_k = -1;
    ros::Time    last_armor_stamp;
    int          updates = 0;
    int          bar_used = 0;            // 这一帧用了几根未配对灯条
    cv::Point2f  last_quad[4];            // 识别 draft 续帧用
    bool         has_quad = false;
    // 上一帧的测算结果（诊断 / 叠加图用）
    double       d = 0.0, omega = 0.0, t_hit = 0.0;
    ros::Time    last_seen;

    // 逐板运动学（相邻两次同一块板观测）
    PlateKin     kin[8];
    double       plate_omega  = 0.0;     // 最近一次逐板 ω 观测 (rad/s)
    double       plate_radius = 0.0;     // 最近一次逐板半径观测 (m)
    int          plate_kin_k  = -1;
};

// 给叠加图用的渲染缓存（四角点已经换算到相机系）
struct RenderData {
    bool                    valid    = false;
    bool                    has_meas = false;
    bool                    large    = false;    // 实测那块是大装甲还是小装甲
    cv::Point2f             meas[4];
    std::vector<cv::Vec3d>  cur_p, pred_p;
    std::vector<cv::Matx33d> cur_R, pred_R;
    std::vector<double>      cur_w, pred_w;
    cv::Vec3d               lead_from, lead_to;   // 提前量箭头：现在是哪 -> 打到时在哪
    bool                    has_lead = false;
    cv::Vec3d               center_cam;           // 车体中心（相机系）
    bool                    has_center = false;
    cv::Vec3d               center_pred_cam;      // t_hit 时刻的车体中心（相机系）
    std::vector<char>       cur_vis, pred_vis;    // 每块板"看不看得见"（见实遮虚用）
    std::vector<cv::Vec3d>  body_p;               // 车体矩形 4 个角（相机系，当前）
    std::vector<cv::Vec3d>  body_pred_p;          // t_hit 时刻的车体矩形 4 个角
    std::vector<char>       body_vis;             // 4 条边的可见性（沿用对应板的 vis）
    int                     hit = -1;
    int                     matched = -1;
    double                  d = 0.0, omega = 0.0, t_hit = 0.0;
    double                  plate_omega = 0.0, plate_radius = 0.0;
    int                     plate_kin_k = -1;
};

// 一台车在图像里的 ROI（多板配对结果）
struct VehicleRoi {
    cv::Rect2f rect;
    int        plates = 0;
    int        index  = 0;
    bool       primary = false;
};

// ---- 相机内参 ----
static std::mutex  g_cam_mutex;
static cv::Mat     g_cam_K;
static cv::Mat     g_cam_D;
static std::string g_cam_frame = "camera_optical_frame";

// ---- 动态参数 ----
static std::mutex g_cfg_mutex;
static detection_node::modeling_testConfig g_cfg;

// ---- 建模状态 ----
static TargetModel g_model;

// ---- 渲染缓存 ----
static std::mutex  g_render_mutex;
static RenderData  g_render;

// ---- 多车 ROI（装甲板配对结果；给画图 / 灯条过滤用）----
static std::mutex             g_roi_mutex;
static std::vector<VehicleRoi> g_vehicle_rois;
static cv::Rect2f             g_primary_roi;
static ros::Time              g_primary_roi_stamp;

// ---- 最新一批未配对灯条（draft 每帧发一批）----
static std::mutex             g_bars_mutex;
static std::vector<BarObs>    g_bars;
static ros::Time              g_bars_stamp;
static std::vector<BarDraw>   g_bar_draw;      // 画叠加图用（带关联结果）
static ros::Time              g_bar_draw_stamp;

// ---- 发布 ----
static ros::Publisher pub_markers;
static ros::Publisher pub_predict_img;
static ros::Publisher pub_view_img;

// ---- TF ----
static tf2_ros::Buffer* g_tf_buffer = nullptr;

// ---- 诊断计数 ----
static int g_cnt_recv = 0, g_cnt_det = 0, g_cnt_ok = 0, g_cnt_model = 0, g_cnt_hit = 0;
static int g_cnt_bars = 0, g_cnt_bar = 0;   // 灯条批次数 / 参与更新的灯条数
static int g_bar_used_last = 0;             // 上一帧用了几根（诊断行显示用）
static int g_cnt_radius = 0, g_radius_used_last = 0;   // 弦长半径观测的次数
static int g_cnt_bar3d = 0, g_cnt_edge3d = 0, g_cnt_chord = 0;   // 各环节通过次数（诊断）
static int g_cnt_shortbar = 0, g_cnt_zfail = 0;
static int g_cnt_face_n = 0, g_cnt_face_ok = 0;   // 观测数 / 其中比较正对的帧数（face>0.8）
static double g_sum_tilt = 0.0;                   // 实测板面倾角（度）之和，用来核对 15° 假设
static int    g_cnt_tilt = 0;
static double g_sum_face = 0.0;                 // 太短 / 距离超范围
static int g_cnt_nocam = 0, g_cnt_invalid = 0, g_cnt_dist = 0;
static ros::Time g_last_stamp;

static void QuadCallback(const geometry_msgs::PolygonStamped::ConstPtr& msg);
static void ArmorDetectionCallback(const detection_node::ArmorDetection::ConstPtr& msg);
static void CameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg);
static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg);
static void BarsCallback(const geometry_msgs::PolygonStamped::ConstPtr& msg);
static void cfgCallback(detection_node::modeling_testConfig &config, uint32_t);
// ---- 前向声明（main / 回调里要用到后面才定义的函数）----
static double Len(const cv::Vec3d& v);
static double StateHalf(const cv::Mat& x, int k);
static double PlateHeight(const TargetModel& m, int k);
static void   LearnPlateHeight(TargetModel& m, int k, const cv::Vec3d& p_meas, double alpha);
static void   ModelUpdateHalf(TargetModel& m, const cv::Vec3d& p_bar, int k,
                              const cv::Vec3d& cam_pos,
                              const detection_node::modeling_testConfig& cfg);
static void   QuadCallback(const geometry_msgs::PolygonStamped::ConstPtr& msg);
static void   CameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg);
static void   ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg);
static void   BarsCallback(const geometry_msgs::PolygonStamped::ConstPtr& msg);
static void   cfgCallback(detection_node::modeling_testConfig &config, uint32_t);
static void   DiagCallback(const ros::TimerEvent&);
static bool   LookupTf(const std::string& parent, const std::string& child,
                       const ros::Time& stamp, TfPose& out);
static bool   LookupUp(const std::string& cam_frame, const ros::Time& stamp, cv::Vec3d& up);
static cv::Vec3d UpInFrame(const std::string& frame, const std::string& cam_frame,
                           const ros::Time& stamp);
static bool   ResolveFilterLink(const detection_node::modeling_testConfig& cfg, const ros::Time& stamp,
                                const std::string& cam_frame, std::string& frame, TfPose& T_F_C);
static ArmorPose SolveArmorPose(const vector<cv::Point2f>& quad, double w, double h,
                                const cv::Mat& K, const cv::Mat& D,
                                const cv::Vec3d& up_cam, double tilt_deg);

int main(int argc, char** argv){

    ros::init(argc, argv, kNodeName);
    ros::NodeHandle nh;
    ros::Subscriber sub_quad = nh.subscribe(kArmorQuadTopic, 10, QuadCallback);
    // 新链路：直接吃 detection_hsv 的 ArmorDetection（角点+灯条都在同一条消息里），
    // 不再需要 draft 的 armor_quad / light_bars 两个话题。
    ros::Subscriber sub_det  = nh.subscribe(kArmorDetTopic, 10, ArmorDetectionCallback);
    ros::Subscriber sub_cam  = nh.subscribe(kCameraInfoTopic, 1, CameraInfoCallback);
    ros::Subscriber sub_img  = nh.subscribe(kImageTopic, 1, ImageCallback);
    ros::Subscriber sub_bars = nh.subscribe(kLightBarTopic, 50, BarsCallback);
    pub_markers     = nh.advertise<visualization_msgs::MarkerArray>(kMarkerTopic, 10);
    pub_predict_img = nh.advertise<sensor_msgs::Image>(kPredictImgTopic, 10);
    pub_view_img    = nh.advertise<sensor_msgs::Image>(kViewImgTopic, 10);

    // 参数服务器沿用 cfg/detection.cfg（rqt 里改 Modeling / Aim / PnP / EKF 组）
    dynamic_reconfigure::Server<detection_node::modeling_testConfig> server;
    server.setCallback([](detection_node::modeling_testConfig &config, uint32_t level) {cfgCallback(config, level);});

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);
    g_tf_buffer = &tf_buffer;

    ros::Timer diag_timer = nh.createTimer(ros::Duration(2.0), DiagCallback);

    detection_node::modeling_testConfig cfg0;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg0 = g_cfg;
    }
    ROS_INFO("modeling: 订阅 %s，%d 板模型，半径初值 %.3f m（由灯条/装甲板弦长在线估），高度差初值 A/B = %+.3f/%+.3f m",
             kArmorQuadTopic, cfg0.model_plate_num, cfg0.model_b_init,
             cfg0.model_h_a, cfg0.model_h_b);
    ROS_INFO("modeling: 发布 %s（rviz MarkerArray）和 %s（叠加图），弹丸速度 X = %.1f m/s",
             kMarkerTopic, kPredictImgTopic, cfg0.bullet_speed);
    ROS_INFO("modeling: 未配对灯条 %s %s；半径/高度分别由弦长和板高记忆估计",
             kLightBarTopic, cfg0.bar_use ? "已启用" : "已关闭");
    ROS_INFO("modeling: 预测视图 %s（只绿框+黄线）", kViewImgTopic);
    ros::spin();
    return 0;
}

static void DiagCallback(const ros::TimerEvent&)
{
    // 先把计数快照下来再清零，否则打印出来的永远是 0
    const int recv = g_cnt_recv, det = g_cnt_det, ok = g_cnt_ok, model = g_cnt_model, hit = g_cnt_hit;
    const int bars = g_cnt_bars, bar_used = g_cnt_bar;
    const int radius_obs = g_cnt_radius, bar3d = g_cnt_bar3d;
    const int edge3d = g_cnt_edge3d;
    const int shortbar = g_cnt_shortbar, zfail = g_cnt_zfail;
    const int face_n = g_cnt_face_n, face_ok = g_cnt_face_ok;
    const double face_sum = g_sum_face;
    const int tilt_n = g_cnt_tilt;
    const double tilt_sum = g_sum_tilt;
    const int nocam = g_cnt_nocam, invalid = g_cnt_invalid, dist = g_cnt_dist;

    g_cnt_recv = g_cnt_det = g_cnt_ok = g_cnt_model = g_cnt_hit = 0;
    g_cnt_bars = g_cnt_bar = 0;
    g_cnt_radius = g_cnt_bar3d = g_cnt_edge3d = g_cnt_chord = 0;
    g_cnt_shortbar = g_cnt_zfail = 0;
    g_cnt_face_n = g_cnt_face_ok = 0;
    g_sum_face = 0.0;
    g_cnt_tilt = 0;
    g_sum_tilt = 0.0;
    g_cnt_nocam = g_cnt_invalid = g_cnt_dist = 0;

    if (recv == 0 && det == 0) {
        ROS_WARN("modeling: 2s 内没收到 %s 或 %s（识别节点没起？）",
                 kArmorQuadTopic, kArmorDetTopic);
    } else {
        ROS_INFO("modeling: recv=%d det=%d ok=%d model=%d hit=%d bar_batch=%d bar_used=%d | nocam=%d invalid=%d dist=%d",
                 recv, det, ok, model, hit, bars, bar_used, nocam, invalid, dist);
    }

    if (!g_model.init) return;

    char hz_buf[128];
    hz_buf[0] = '\0';
    for (int k = 0; k < g_model.plate_num; ++k)
        std::snprintf(hz_buf + std::strlen(hz_buf), sizeof(hz_buf) - std::strlen(hz_buf),
                      "%s%.3f", k ? " " : "", PlateHeight(g_model, k));

    const cv::Vec3d C(g_model.x.at<double>(0), g_model.x.at<double>(1), g_model.x.at<double>(2));
    const cv::Vec3d V(g_model.x.at<double>(3), g_model.x.at<double>(4), g_model.x.at<double>(5));
    ROS_INFO("modeling: C=(%.2f,%.2f,%.2f) v=(%.2f,%.2f,%.2f) |v|=%.2f w=%.1f deg/s roll=%.1f deg d=%.2fm t=%.3fs matched=%d bars=%d up=%d",
             C[0], C[1], C[2], V[0], V[1], V[2], Len(V), g_model.x.at<double>(7) * 180.0 / CV_PI,
             g_model.roll * 180.0 / CV_PI,
             g_model.d, g_model.t_hit, g_model.last_id, g_bar_used_last, g_model.updates);
    // 按图纸把车体尺寸报出来：W0=2a、L0=2b、L1=板宽、L3=a−L1/2、L4=b−L1/2、L2、θ
    {
        const double ha = g_model.x.at<double>(kHalfA);
        const double hb = g_model.x.at<double>(kHalfB);
        const double L1 = g_model.plate_w[0];
        const double L3 = ha - 0.5 * L1;
        const double L4 = hb - 0.5 * L1;
        const double L2 = std::sqrt(L3 * L3 + L4 * L4);
        ROS_INFO("modeling: 车体 W0=%.3f L0=%.3f (a=%.3f σ=%.3f / b=%.3f σ=%.3f) | L1=%.3f L2=%.3f L3=%.3f L4=%.3f θ=%.1f°",
                 2.0 * ha, 2.0 * hb, ha,
                 std::sqrt(std::max(0.0, g_model.P.at<double>(kHalfA, kHalfA))),
                 hb, std::sqrt(std::max(0.0, g_model.P.at<double>(kHalfB, kHalfB))),
                 L1, L2, L3, L4, std::atan2(L4, L3) * 180.0 / CV_PI);
    }
    ROS_INFO("modeling: 尺寸观测=%d | 3D化=%d 平面关联=%d | 太短=%d 距离超范围=%d | 板高记忆=[%s]",
             radius_obs, bar3d, edge3d, shortbar, zfail, hz_buf);
    // 正面程度（正对相机的帧其实很少，这里量化一下）
    ROS_INFO("modeling: 正面程度 均值=%.2f，face>0.8 的帧占 %.0f%%（%d/%d）",
             face_n > 0 ? face_sum / face_n : 0.0,
             face_n > 0 ? 100.0 * face_ok / face_n : 0.0, face_ok, face_n);
    // 实测倾角 vs 假设值：装甲板与铅垂线的夹角（cfg 的 armor_tilt_deg）
    {
        detection_node::modeling_testConfig c0;
        {
            std::lock_guard<std::mutex> lock(g_cfg_mutex);
            c0 = g_cfg;
        }
        // 注意：这是 PnP **原始解**的倾角（诊断用），不是安装角。
        // 发布出去的姿态已把 y 轴钉死在 armor_tilt_deg（默认 15°）。原始解偏得越多，
        // 说明那帧的 PnP 越不可信 —— 这也是不能直接拿原始位姿去解算的原因。
        ROS_INFO("modeling: PnP 原始解倾角 均值=%.1f°（安装角假设 %.1f°，%d 帧）——发布前已钉死",
                 tilt_n > 0 ? tilt_sum / tilt_n : 0.0, c0.armor_tilt_deg, tilt_n);

        // 录 bag 的相机是带俯仰的：倾角约束用的是"铅垂线"，靠 TF 里的 base_link+z 转进相机系得到，
        // 所以相机俯仰是自动被吸收掉的。这里把它打出来备查。
        TfPose T_bc;
        if (LookupTf(kBaseFrame, g_cam_frame, ros::Time(0), T_bc)) {
            const cv::Vec3d fwd = T_bc.R * cv::Vec3d(0.0, 0.0, 1.0);        // 光轴在 base 系里
            const cv::Vec3d up  = T_bc.R * cv::Vec3d(0.0, 0.0, 1.0);
            (void)up;
            const double pitch = -std::asin(std::max(-1.0, std::min(1.0, fwd[2]))) * 180.0 / CV_PI;
            cv::Vec3d up_cam(0.0, -1.0, 0.0);
            LookupUp(g_cam_frame, ros::Time(0), up_cam);
            ROS_INFO("modeling: 相机俯仰=%.1f°（下俯为正），竖直方向在相机系 = (%.2f, %.2f, %.2f)",
                     pitch, up_cam[0], up_cam[1], up_cam[2]);
        }
    }
}

static void cfgCallback(detection_node::modeling_testConfig &config, uint32_t){
    std::lock_guard<std::mutex> lock(g_cfg_mutex);
    g_cfg = config;
}

static void CameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg)
{
    if (msg->K[0] <= 0.0) return;

    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            K.at<double>(r, c) = msg->K[r * 3 + c];

    cv::Mat D(1, static_cast<int>(msg->D.size()), CV_64F);
    for (size_t i = 0; i < msg->D.size(); ++i)
        D.at<double>(0, static_cast<int>(i)) = msg->D[i];
    if (D.cols == 0) D = cv::Mat::zeros(1, 5, CV_64F);

    std::lock_guard<std::mutex> lock(g_cam_mutex);
    g_cam_K = K;
    g_cam_D = D;
    if (!msg->header.frame_id.empty()) g_cam_frame = msg->header.frame_id;
}

// ===== 小工具 =====
static double Len(const cv::Vec3d& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

static cv::Vec3d Unit(const cv::Vec3d& v)
{
    const double n = Len(v);
    if (n < 1e-9) return cv::Vec3d(0.0, 0.0, 0.0);
    return cv::Vec3d(v[0] / n, v[1] / n, v[2] / n);
}

static double WrapPi(double a)
{
    while (a >   CV_PI) a -= 2.0 * CV_PI;
    while (a <= -CV_PI) a += 2.0 * CV_PI;
    return a;
}

// 绕单位轴 axis 转 angle（右手定则，罗德里格斯公式）
static cv::Matx33d RotateAboutAxis(const cv::Vec3d& axis, double angle)
{
    const cv::Vec3d a = Unit(axis);
    const double c = std::cos(angle), s = std::sin(angle), t = 1.0 - c;
    return cv::Matx33d(t * a[0] * a[0] + c,       t * a[0] * a[1] - s * a[2], t * a[0] * a[2] + s * a[1],
                       t * a[0] * a[1] + s * a[2], t * a[1] * a[1] + c,       t * a[1] * a[2] - s * a[0],
                       t * a[0] * a[2] - s * a[1], t * a[1] * a[2] + s * a[0], t * a[2] * a[2] + c);
}

// 水平基：e1 × e2 = up
static void HorizontalBasis(const cv::Vec3d& up_in, cv::Vec3d& e1, cv::Vec3d& e2)
{
    const cv::Vec3d up = Unit(up_in);
    cv::Vec3d ex(1.0, 0.0, 0.0);
    if (std::fabs(ex[0] * up[0] + ex[1] * up[1] + ex[2] * up[2]) > 0.95)
        ex = cv::Vec3d(0.0, 1.0, 0.0);
    const double proj = ex[0] * up[0] + ex[1] * up[1] + ex[2] * up[2];
    e1 = Unit(cv::Vec3d(ex[0] - up[0] * proj, ex[1] - up[1] * proj, ex[2] - up[2] * proj));
    e2 = up.cross(e1);
}

// ===== TF =====
static bool LookupTf(const std::string& parent, const std::string& child,
                     const ros::Time& stamp, TfPose& out)
{
    out = TfPose();
    if (g_tf_buffer == nullptr || parent.empty() || child.empty()) return false;
    if (parent == child) return true;

    geometry_msgs::TransformStamped ts;
    try {
        try {
            ts = g_tf_buffer->lookupTransform(parent, child, stamp, ros::Duration(0.005));
        } catch (const tf2::TransformException&) {
            ts = g_tf_buffer->lookupTransform(parent, child, ros::Time(0), ros::Duration(0.005));
        }
    } catch (const tf2::TransformException&) {
        return false;
    }

    const geometry_msgs::Quaternion& q = ts.transform.rotation;
    const tf2::Matrix3x3 m(tf2::Quaternion(q.x, q.y, q.z, q.w));
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            out.R(r, c) = m.getRow(r)[c];
    out.t = cv::Vec3d(ts.transform.translation.x,
                      ts.transform.translation.y,
                      ts.transform.translation.z);
    return true;
}

static bool LookupUp(const std::string& cam_frame, const ros::Time& stamp, cv::Vec3d& up)
{
    TfPose T;
    if (!LookupTf(cam_frame, kBaseFrame, stamp, T)) return false;
    const cv::Vec3d z = T.R * cv::Vec3d(0.0, 0.0, 1.0);
    if (Len(z) < 1e-6) return false;
    up = Unit(z);
    return true;
}

static cv::Vec3d UpInFrame(const std::string& frame, const std::string& cam_frame,
                           const ros::Time& stamp)
{
    if (frame == cam_frame) {
        cv::Vec3d up(0.0, -1.0, 0.0);
        LookupUp(frame, stamp, up);
        return Unit(up);
    }
    TfPose T;
    if (LookupTf(frame, kBaseFrame, stamp, T)) {
        const cv::Vec3d z = T.R * cv::Vec3d(0.0, 0.0, 1.0);
        if (Len(z) > 1e-6) return Unit(z);
    }
    return cv::Vec3d(0.0, 0.0, 1.0);
}

// 滤波坐标系：cfg 里填了就用它，空则 odom → base_link → 相机
static bool ResolveFilterLink(const detection_node::modeling_testConfig& cfg, const ros::Time& stamp,
                              const std::string& cam_frame, std::string& frame, TfPose& T_F_C)
{
    T_F_C = TfPose();
    if (!cfg.ekf_frame.empty() && LookupTf(cfg.ekf_frame, cam_frame, stamp, T_F_C)) {
        frame = cfg.ekf_frame;
        return true;
    }
    const char* cand[2] = {"odom", "base_link"};
    for (int i = 0; i < 2; ++i) {
        const std::string f = cand[i];
        if (f == cam_frame) { frame = f; T_F_C = TfPose(); return true; }
        TfPose T;
        if (LookupTf(f, cam_frame, stamp, T)) { T_F_C = T; frame = f; return true; }
    }
    // red_1&3.bag has no /tf. Model directly in the camera frame; the
    // vertical direction falls back to camera -Y, which is valid for this bag.
    frame = cam_frame;
    T_F_C = TfPose();
    return true;
}

// ===== 4 点平面 PnP（和 solution_hsv.cpp 里同一份，改动请两边同步） =====
static ArmorPose SolveArmorPose(const vector<cv::Point2f>& quad, double w, double h,
                                const cv::Mat& K, const cv::Mat& D,
                                const cv::Vec3d& up_cam, double tilt_deg)
{
    ArmorPose out;
    if (quad.size() != 4 || w <= 0.0 || h <= 0.0 || K.empty()) return out;

    const float hw = static_cast<float>(w * 0.5);
    const float hh = static_cast<float>(h * 0.5);
    const vector<cv::Point3f> obj = {
        {-hw,  hh, 0.f},
        { hw,  hh, 0.f},
        { hw, -hh, 0.f},
        {-hw, -hh, 0.f}};

    vector<cv::Mat> rvecs, tvecs;
    int n = 0;
    try {
        n = cv::solvePnPGeneric(obj, quad, K, D, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    } catch (const cv::Exception&) {
        return out;
    }
    if (n <= 0) return out;

    double best_score = 0.0;
    int    best       = -1;
    for (int i = 0; i < n; ++i) {
        vector<cv::Point2f> proj;
        cv::projectPoints(obj, rvecs[i], tvecs[i], K, D, proj);

        double err = 0.0;
        for (size_t k = 0; k < quad.size(); ++k) err += cv::norm(quad[k] - proj[k]);
        err /= static_cast<double>(quad.size());

        cv::Mat     Rm;
        cv::Matx33d R;
        cv::Rodrigues(rvecs[i], Rm);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) R(r, c) = Rm.at<double>(r, c);

        const cv::Vec3d t(tvecs[i].at<double>(0),
                          tvecs[i].at<double>(1),
                          tvecs[i].at<double>(2));
        const cv::Vec3d nz = R * cv::Vec3d(0.0, 0.0, 1.0);
        const bool front_face = (-nz).dot(t) > 0.0;

        const double score = front_face ? err : err + 1e6;
        if (best < 0 || score < best_score) {
            best       = i;
            best_score = score;
            out.reproj = err;
            out.tvec   = t;
            out.R      = R;
        }
    }
    if (best < 0 || out.tvec[2] <= 0.0) return out;
    const cv::Matx33d R_raw = out.R;             // 约束前的 PnP 原始解

    cv::Vec3d up = up_cam;
    const double un = Len(up);
    if (un < 1e-6) up = cv::Vec3d(0.0, -1.0, 0.0);
    else           up = Unit(up);

    const cv::Vec3d y_raw = out.R * cv::Vec3d(0.0, 1.0, 0.0);
    out.tilt_deg = std::acos(std::max(-1.0, std::min(1.0, y_raw.dot(up)))) * 180.0 / CV_PI;

    const cv::Vec3d n_raw = out.R * cv::Vec3d(0.0, 0.0, 1.0);
    const cv::Vec3d n_h = n_raw - up * n_raw.dot(up);
    const double nh = Len(n_h);
    if (nh < 0.2) return out;

    const cv::Vec3d z0 = n_h / nh;
    const cv::Vec3d x0 = up.cross(z0);

    const double th = tilt_deg * CV_PI / 180.0;
    const cv::Vec3d y = up * std::cos(th) - z0 * std::sin(th);
    const cv::Vec3d z_obj = up * std::sin(th) + z0 * std::cos(th);
    const cv::Vec3d x_obj = x0;

    // ---- 板面内左右倾角（图 2 的 L1 与 x 轴夹角）----
    // 约束后的 x 轴是水平的 x0；原始 PnP 的 x 轴是 plate 的真实宽度方向。
    // 把原始 x 投影到板面上，量它相对 x0 绕 z_obj 的夹角，就是 PnP 看到的左右倾角。
    {
        const cv::Vec3d xr = R_raw * cv::Vec3d(1.0, 0.0, 0.0);
        cv::Vec3d xp = xr - z_obj * xr.dot(z_obj);
        if (Len(xp) > 1e-6) {
            xp = Unit(xp);
            out.roll = std::atan2(xp.dot(z_obj.cross(x_obj)), xp.dot(x_obj));
            out.roll = WrapPi(out.roll);
        }
    }

    cv::Matx33d R_obj;
    for (int i = 0; i < 3; ++i) {
        R_obj(i, 0) = x_obj[i];
        R_obj(i, 1) = y[i];
        R_obj(i, 2) = z_obj[i];
    }
    if (std::fabs(out.roll) > 1e-6)
        R_obj = RotateAboutAxis(z_obj, out.roll) * R_obj;

    cv::Mat rv_obj;
    cv::Rodrigues(cv::Mat(R_obj), rv_obj);
    vector<cv::Point2f> proj;
    cv::projectPoints(obj, rv_obj, out.tvec, K, D, proj);
    double err = 0.0;
    for (size_t k = 0; k < quad.size(); ++k) err += cv::norm(quad[k] - proj[k]);
    out.reproj_con = err / static_cast<double>(quad.size());

    // 对外发布：z 朝屏幕里（板面内侧法线）、y 沿板面向上、x = y × z（右手系）
    cv::Matx33d R_pub;
    for (int i = 0; i < 3; ++i) {
        R_pub(i, 0) = -x_obj[i];
        R_pub(i, 1) =  y[i];
        R_pub(i, 2) = -z_obj[i];
    }
    out.R = R_pub;
    out.valid = true;
    return out;
}

// ===== 整车模型的 EKF =====
// 观测：一次 PnP 得到的装甲板中心 + 它的外法线方位角；板号 k 由 MatchPlate 给
static void ModelReset(TargetModel& m, const cv::Vec3d& p, double az, int k,
                       const ros::Time& stamp, const detection_node::modeling_testConfig& cfg,
                       bool keep_motion)
{

    double vx = 0.0, vy = 0.0, vz = 0.0, omega = 0.0;
    if (keep_motion && m.init && !m.x.empty()) {
        vx = m.x.at<double>(3); vy = m.x.at<double>(4); vz = m.x.at<double>(5);
        omega = m.x.at<double>(7);
    }

    // 半径：跳变重置时保留上一帧估出来的（半径是车的物理尺寸，不会因为换板就变）
    // 车体半宽/半深：跳变重置时保留上一帧估出来的（车的物理尺寸不会因为换板就变）
    double ha = cfg.model_a_init;
    double hb = cfg.model_b_init;
    if (keep_motion && m.init && !m.x.empty()) {
        ha = m.x.at<double>(kHalfA);
        hb = m.x.at<double>(kHalfB);
    }
    const double lo = std::max(kHalfMin, 0.5 * m.plate_w[k] + 0.02);   // 板得放得下
    ha = std::max(lo, std::min(kHalfMax, ha));
    hb = std::max(lo, std::min(kHalfMax, hb));
    const double d_k = (k % 2 == 0) ? hb : ha;      // 这块板到中心的距离

    // 把观测到的板反推回车体中心：P = p - d_k·u(a_k) - up·h_k
    const double a_k = az;
    const cv::Vec3d u = m.e1 * std::cos(a_k) + m.e2 * std::sin(a_k);
    const cv::Vec3d C = p - u * d_k - m.up * PlateHeight(m, k);

    m.x = cv::Mat::zeros(kStateN, 1, CV_64F);
    m.x.at<double>(0) = C[0];
    m.x.at<double>(1) = C[1];
    m.x.at<double>(2) = C[2];
    m.x.at<double>(3) = vx;
    m.x.at<double>(4) = vy;
    m.x.at<double>(5) = vz;
    m.x.at<double>(6) = WrapPi(a_k - k * 2.0 * CV_PI / m.plate_num);   // 状态 θ 是 0 号板的方位角
    m.x.at<double>(7) = omega;
    m.x.at<double>(kHalfA) = ha;
    m.x.at<double>(kHalfB) = hb;

    // 四板模型专用噪声：PnP 的真实抖动比 solution_hsv 的合成自测大得多
    const double sp = std::max(1e-3, cfg.model_meas_noise);
    const double st = std::max(1e-3, cfg.model_yaw_noise);
    const double sv = keep_motion ? 1.0 : 1.5;
    const double sw = keep_motion ? 3.0 : 6.0;

    m.P = cv::Mat::zeros(kStateN, kStateN, CV_64F);
    for (int i = 0; i < 3; ++i) {
        m.P.at<double>(i,     i)     = 4.0 * sp * sp;
        m.P.at<double>(i + 3, i + 3) = sv * sv;
    }
    m.P.at<double>(6, 6) = st * st;
    m.P.at<double>(7, 7) = sw * sw;
    // 半径初值只信"参数填的那个数"，所以给大一点的不确定度，让灯条/多板观测去收敛它
    m.P.at<double>(kHalfA, kHalfA) = cfg.model_ab_init_sigma * cfg.model_ab_init_sigma;
    m.P.at<double>(kHalfB, kHalfB) = cfg.model_ab_init_sigma * cfg.model_ab_init_sigma;

    m.stamp  = stamp;
    m.init   = true;
    m.last_id = k;
    if (!keep_motion) m.updates = 0;
    for (int i = 0; i < 8; ++i) m.kin[i].valid = false;
}

static void ModelPredict(TargetModel& m, const ros::Time& stamp,
                         const detection_node::modeling_testConfig& cfg)
{
    if (!m.init || m.stamp.isZero() || stamp.isZero()) return;
    const double dt = (stamp - m.stamp).toSec();
    if (dt <= 0.0) return;
    if (dt > std::max(0.05, cfg.ekf_timeout)) { m.init = false; return; }

    m.x.at<double>(0) += m.x.at<double>(3) * dt;
    m.x.at<double>(1) += m.x.at<double>(4) * dt;
    m.x.at<double>(2) += m.x.at<double>(5) * dt;
    m.x.at<double>(6) = WrapPi(m.x.at<double>(6) + m.x.at<double>(7) * dt);

    cv::Mat F = cv::Mat::eye(kStateN, kStateN, CV_64F);
    F.at<double>(0, 3) = F.at<double>(1, 4) = F.at<double>(2, 5) = dt;
    F.at<double>(6, 7) = dt;

    const double qa = cfg.model_accel_noise * cfg.model_accel_noise;
    const double qw = cfg.model_yaw_accel_noise * cfg.model_yaw_accel_noise;
    const double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;

    cv::Mat Q = cv::Mat::zeros(kStateN, kStateN, CV_64F);
    for (int a = 0; a < 3; ++a) {
        Q.at<double>(a,     a)     = qa * dt4 * 0.25;
        Q.at<double>(a,     a + 3) = qa * dt3 * 0.5;
        Q.at<double>(a + 3, a)     = qa * dt3 * 0.5;
        Q.at<double>(a + 3, a + 3) = qa * dt2;
    }
    Q.at<double>(6, 6) = qw * dt4 * 0.25;
    Q.at<double>(6, 7) = qw * dt3 * 0.5;
    Q.at<double>(7, 6) = qw * dt3 * 0.5;
    Q.at<double>(7, 7) = qw * dt2;

    // 车体半宽/半深做很慢的随机游走：只有换兵种才变，别让它跟着噪声跳
    const double qab = cfg.model_ab_est ? cfg.model_ab_noise : 0.0;
    Q.at<double>(kHalfA, kHalfA) = qab * qab * dt;
    Q.at<double>(kHalfB, kHalfB) = qab * qab * dt;

    m.P = F * m.P * F.t() + Q;
        double max_plate_w = 0.0;
    for (int i = 0; i < m.plate_num; ++i)
        max_plate_w = std::max(max_plate_w, m.plate_w[i]);
    const double lo = std::max(kHalfMin, 0.5 * max_plate_w + 0.02);
    m.x.at<double>(kHalfA) = std::max(lo, std::min(kHalfMax, m.x.at<double>(kHalfA)));
    m.x.at<double>(kHalfB) = std::max(lo, std::min(kHalfMax, m.x.at<double>(kHalfB)));

    // 状态里的 v/ω 也夹一下，避免 reset 带进来的旧值把外推甩飞
    cv::Vec3d v(m.x.at<double>(3), m.x.at<double>(4), m.x.at<double>(5));
    const double vn = Len(v);
    if (vn > cfg.model_max_speed) {
        v = v * (cfg.model_max_speed / vn);
        m.x.at<double>(3) = v[0];
        m.x.at<double>(4) = v[1];
        m.x.at<double>(5) = v[2];
    }
    const double wmax = std::max(1.0, std::min(kOmegaMax, cfg.model_max_omega));
    m.x.at<double>(7) = std::max(-wmax, std::min(wmax, m.x.at<double>(7)));

    m.stamp = stamp;
}

static void ModelUpdate(TargetModel& m, const cv::Vec3d& p, double az, int k, double face,
                        const detection_node::modeling_testConfig& cfg)
{
    if (!m.init) return;

    const int    hix = (k % 2 == 0) ? kHalfB : kHalfA;   // 偶数号板对应半深 b，奇数号对应半宽 a
    const double r  = StateHalf(m.x, k);         // 这块板到中心的距离
    const double ho = PlateHeight(m, k);         // 高度是"这块板自己的记忆" 
    const double th = m.x.at<double>(6);
    const double a_k = WrapPi(th + k * 2.0 * CV_PI / m.plate_num);

    // h(x)：第 k 块板的中心 + 它的方位角
    const cv::Vec3d u  = m.e1 * std::cos(a_k) + m.e2 * std::sin(a_k);
    const cv::Vec3d du = m.e1 * (-std::sin(a_k)) + m.e2 * std::cos(a_k);
    const cv::Vec3d C(m.x.at<double>(0), m.x.at<double>(1), m.x.at<double>(2));
    const cv::Vec3d hpred = C + u * r + m.up * ho;

    cv::Mat H = cv::Mat::zeros(kMeasN, kStateN, CV_64F);
    H.at<double>(0, 0) = H.at<double>(1, 1) = H.at<double>(2, 2) = 1.0;
    for (int i = 0; i < 3; ++i) {
        H.at<double>(i, 6)   = r * du[i];         // 绕中心的旋转
        // 尺寸默认"实测填 init"（model_ab_est=false），这时不让观测去改它，
        // 否则 a/b 会跟着 PnP 噪声慢慢漂（实测能漂到 clamp 边上）
        H.at<double>(i, hix) = cfg.model_ab_est ? u[i] : 0.0;
    }
    H.at<double>(3, 6) = 1.0;

    cv::Mat y = cv::Mat::zeros(kMeasN, 1, CV_64F);
    y.at<double>(0) = p[0] - hpred[0];
    y.at<double>(1) = p[1] - hpred[1];
    y.at<double>(2) = p[2] - hpred[2];
    y.at<double>(3) = WrapPi(az - a_k);

    // 斜视帧降权：face=1 时不放大，face→0 时噪声放到 (1+w) 倍（w 默认 6）
    const double w = std::max(0.0, cfg.model_face_weight);
    const double fac = 1.0 + w * (1.0 - face) * (1.0 - face);
    const double sp = std::max(1e-3, cfg.model_meas_noise) * fac;
    const double st = std::max(1e-3, cfg.model_yaw_noise) * fac;
    cv::Mat R = cv::Mat::zeros(kMeasN, kMeasN, CV_64F);
    R.at<double>(0, 0) = R.at<double>(1, 1) = R.at<double>(2, 2) = sp * sp;
    R.at<double>(3, 3) = st * st;

    const cv::Mat S = H * m.P * H.t() + R;
    const cv::Mat Sinv = S.inv(cv::DECOMP_CHOLESKY);
    if (Sinv.empty()) return;
    const cv::Mat K = m.P * H.t() * Sinv;

    m.x = m.x + K * y;
    m.P = m.P - K * S * K.t();
    m.P = (m.P + m.P.t()) * 0.5;

    m.x.at<double>(6) = WrapPi(m.x.at<double>(6));
    const double wmax = std::max(1.0, std::min(kOmegaMax, cfg.model_max_omega));
    m.x.at<double>(7) = std::max(-wmax, std::min(wmax, m.x.at<double>(7)));

    // 中心速度硬上限：PnP 野值偶尔会把 v 推到 5~6 m/s，不截断会把其余三块板甩飞
    cv::Vec3d v(m.x.at<double>(3), m.x.at<double>(4), m.x.at<double>(5));
    const double vn = Len(v);
    if (vn > cfg.model_max_speed) {
        v = v * (cfg.model_max_speed / vn);
        m.x.at<double>(3) = v[0];
        m.x.at<double>(4) = v[1];
        m.x.at<double>(5) = v[2];
    }

    if (std::isnan(m.x.at<double>(0)) || std::isnan(m.P.at<double>(0, 0))) m.init = false;
}

// ---- 标量 EKF 更新：一个状态对一个测量 ----
static void ScalarEkfUpdate(TargetModel& m, int idx, double meas, double sigma)
{
    if (!m.init || idx < 0 || idx >= kStateN) return;

    cv::Mat H = cv::Mat::zeros(1, kStateN, CV_64F);
    H.at<double>(0, idx) = 1.0;
    cv::Mat y(1, 1, CV_64F);
    y.at<double>(0) = meas - m.x.at<double>(idx);

    const double s = std::max(1e-6, sigma);
    const cv::Mat Rm = cv::Mat::eye(1, 1, CV_64F) * (s * s);
    const cv::Mat S  = H * m.P * H.t() + Rm;
    const cv::Mat Sinv = S.inv(cv::DECOMP_CHOLESKY);
    if (Sinv.empty()) return;

    const cv::Mat Kg = m.P * H.t() * Sinv;
    m.x = m.x + Kg * y;
    m.P = m.P - Kg * S * Kg.t();
    m.P = (m.P + m.P.t()) * 0.5;
}

// 逐板运动学 -> EKF：
//   ω   = Δaz / dt
//   R   = (弦长/2) / sin(Δaz/2)      （等腰三角形两边长）
// 弦长是"同一块板中心在滤波系里的位移，去掉平移 v·dt 之后的水平分量"。
static void PlateKinUpdate(TargetModel& m, int k, double omega, double radius,
                           const detection_node::modeling_testConfig& cfg)
{
    if (!m.init || !cfg.model_plate_kin_enable || k < 0 || k >= 8) return;

    const double wmax = std::max(1.0, std::min(kOmegaMax, cfg.model_max_omega));
    omega = std::max(-wmax, std::min(wmax, omega));
    ScalarEkfUpdate(m, 7, omega, cfg.model_plate_omega_noise);

    // 这块板的半径状态：偶数号板对应半深 b，奇数号对应半宽 a（与 ModelUpdate 一致）
    const int ix = (k % 2 == 0) ? kHalfB : kHalfA;
    if (radius > kHalfMin && radius < kHalfMax) {
        ScalarEkfUpdate(m, ix, radius, cfg.model_plate_radius_noise);
    }

    m.x.at<double>(7) = std::max(-wmax, std::min(wmax, m.x.at<double>(7)));
    const double lo = std::max(kHalfMin, 0.5 * m.plate_w[k] + 0.02);
    m.x.at<double>(kHalfA) = std::max(lo, std::min(kHalfMax, m.x.at<double>(kHalfA)));
    m.x.at<double>(kHalfB) = std::max(lo, std::min(kHalfMax, m.x.at<double>(kHalfB)));

    if (std::isnan(m.x.at<double>(0)) || std::isnan(m.P.at<double>(0, 0))) m.init = false;
}

// ===== 由状态生成 4 块装甲板 =====
static cv::Vec3d PlateCenterAt(const TargetModel& m, int k, double t)
{
    const double a = m.x.at<double>(6) + m.x.at<double>(7) * t + k * 2.0 * CV_PI / m.plate_num;
    const cv::Vec3d C(m.x.at<double>(0) + m.x.at<double>(3) * t,
                      m.x.at<double>(1) + m.x.at<double>(4) * t,
                      m.x.at<double>(2) + m.x.at<double>(5) * t);
    return C + (m.e1 * std::cos(a) + m.e2 * std::sin(a)) * StateHalf(m.x, k) +
           m.up * PlateHeight(m, k);
}

// 装甲板姿态：z 朝屏幕里（板面内侧法线）、y 沿板面向上（后仰 tilt）、x = y × z。
// roll 是 PnP 解出的板面内左右倾角（图 2 的 L1-x 夹角），绕板面法线 u 转；
// 这样斜视/车身侧倾时预测框的“上边”才能和检测到的 L1 平行。
static cv::Matx33d PlateRot(const cv::Vec3d& up_in, const cv::Vec3d& u_in,
                            double tilt_deg, double roll = 0.0)
{
    const cv::Vec3d up = Unit(up_in);
    const cv::Vec3d u  = Unit(u_in);
    const double th = tilt_deg * CV_PI / 180.0;
    const cv::Vec3d y = Unit(up * std::cos(th) - u * std::sin(th));
    const cv::Vec3d z = Unit(-(up * std::sin(th) + u * std::cos(th)));
    const cv::Vec3d x = y.cross(z);

    cv::Matx33d R;
    for (int i = 0; i < 3; ++i) {
        R(i, 0) = x[i];
        R(i, 1) = y[i];
        R(i, 2) = z[i];
    }
    if (std::fabs(roll) > 1e-6) R = RotateAboutAxis(u, roll) * R;
    return R;
}

static void BuildPlates(const TargetModel& m, double t, double tilt_deg, std::vector<Plate>& out)
{
    out.clear();
    for (int k = 0; k < m.plate_num; ++k) {
        Plate pl;
        pl.k  = k;
        pl.az = WrapPi(m.x.at<double>(6) + m.x.at<double>(7) * t + k * 2.0 * CV_PI / m.plate_num);
        pl.r  = StateHalf(m.x, k);
        pl.h  = PlateHeight(m, k);
        pl.w  = m.plate_w[k];
        pl.p  = PlateCenterAt(m, k, t);
        const cv::Vec3d u = m.e1 * std::cos(pl.az) + m.e2 * std::sin(pl.az);
        pl.R  = PlateRot(m.up, u, tilt_deg, m.roll);
        out.push_back(pl);
    }
}

// 观测 (p, az) 对应哪块板：角度为主、位置为辅
static int MatchPlate(const TargetModel& m, const cv::Vec3d& p, double az, double& out_cost)
{
    int    best = 0;
    double best_cost = 1e9;
    const double dist = std::max(0.5, Len(p));

    for (int k = 0; k < m.plate_num; ++k) {
        const double a_k = WrapPi(m.x.at<double>(6) + k * 2.0 * CV_PI / m.plate_num);
        const double da  = std::fabs(WrapPi(az - a_k));
        const double dp  = Len(p - PlateCenterAt(m, k, 0.0));
        const double cost = da + dp / dist;      // 角度(rad) + 归一化位置误差
        if (cost < best_cost) { best_cost = cost; best = k; }
    }
    out_cost = best_cost;
    return best;
}

// 装甲 z 轴反方向（= 从车身中心指向装甲板）的水平方位角
static bool MeasureAzimuth(const cv::Matx33d& R_F_armor, const cv::Vec3d& up,
                           const cv::Vec3d& e1, const cv::Vec3d& e2, double& theta)
{
    const cv::Vec3d n(-R_F_armor(0, 2), -R_F_armor(1, 2), -R_F_armor(2, 2));
    cv::Vec3d h = n - up * n.dot(up);
    const double hn = Len(h);
    if (hn < 1e-3) return false;
    h = Unit(h);
    theta = std::atan2(h.dot(e2), h.dot(e1));
    return true;
}

// ===== 未配对灯条：把"看不见的板"的灯条当观测 =====
// 一根灯条 = 模型里第 k 块板的某一侧边缘（板中心 ± w/2 沿 x 轴，长度 plate_h）。
// 观测是灯条中心在图像里的像素坐标，预测是把它投影回去 —— 像素误差直接喂 EKF，
// 距离/斜视带来的尺度问题由投影模型自己处理，不用手工估深度。

// 滤波系里的点 -> 像素
static bool ProjectPointCam(const cv::Vec3d& p_F, const TfPose& T_F_C, const cv::Mat& K,
                            const cv::Mat& D, cv::Point2f& uv)
{
    if (K.empty()) return false;
    const cv::Vec3d pc = T_F_C.R.t() * (p_F - T_F_C.t);
    if (pc[2] <= 0.05) return false;                       // 在相机后面

    vector<cv::Point3f> obj(1);
    obj[0] = cv::Point3f(static_cast<float>(pc[0]), static_cast<float>(pc[1]),
                         static_cast<float>(pc[2]));
    vector<cv::Point2f> out;
    try {
        const cv::Mat zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::projectPoints(obj, zero, zero, K, D, out);      // 点已经在相机系
    } catch (const cv::Exception&) {
        return false;
    }
    if (out.size() != 1) return false;
    uv = out[0];
    return true;
}

// 第 k 块板相对旋转中心的高度差：优先用"这块板被直接识别到时学到的"，
// 还没学到才退回 cfg 的 A/B 组参数。同圆法只能给 xy，z 就靠这个记忆。
static double PlateHeight(const TargetModel& m, int k)
{
    // 用户约束：几块装甲板视作在同一平面。板中心的高度统一为 0（相对车体中心），
    // 这样中心到板的连线是水平的，和 15° 后仰的板面正好成 75°。
    if (m.coplanar) return 0.0;
    if (k >= 0 && k < 8 && m.hz_ok[k]) return m.hz[k];
    return m.h[(k % 2 == 0) ? 0 : 1];
}

// 用一次直接测量修正这块板的高度记忆（残差式，低通）
static void LearnPlateHeight(TargetModel& m, int k, const cv::Vec3d& p_meas, double alpha)
{
    if (k < 0 || k >= 8 || !m.init) return;
    if (m.coplanar) return;              // 同一平面：不再学每块板的独立高度
    const cv::Vec3d p_pred = PlateCenterAt(m, k, 0.0);
    const double dz = (p_meas - p_pred).dot(m.up);          // 高度方向残差
    const double h_new = PlateHeight(m, k) + dz;
    if (!std::isfinite(h_new)) return;
    if (!m.hz_ok[k]) {
        m.hz[k]    = h_new;
        m.hz_ok[k] = true;
        return;
    }
    const double a = std::max(0.02, std::min(1.0, alpha));
    m.hz[k] += a * (h_new - m.hz[k]);

    // 规范（gauge）：中心高度和板高在几何上分不开 —— 一起平移同样改变板的 z。
    // 所以把"已学到的板高的均值"挪进中心，只保留真正可观测的相对高度，
    // 避免 hz 和中心高度整体漂（不这么做，静态目标下会慢漂几厘米）。
    int    n = 0;
    double sum = 0.0;
    for (int i = 0; i < m.plate_num && i < 8; ++i) {
        if (!m.hz_ok[i]) continue;
        sum += m.hz[i];
        ++n;
    }
    if (n > 0) {
        const double mean = sum / static_cast<double>(n);
        if (std::fabs(mean) > 1e-9 && !m.x.empty()) {
            for (int i = 0; i < m.plate_num && i < 8; ++i)
                if (m.hz_ok[i]) m.hz[i] -= mean;
            for (int i = 0; i < 3; ++i)
                m.x.at<double>(i) += m.up[i] * mean;      // 中心沿竖直方向吸收均值
        }
    }
}

// 正面程度：这块板的外法线和"板 -> 相机"方向的夹角余弦（1 = 正对，0 = 完全侧着）。
// 装甲板正对相机的帧其实很少，斜视时 PnP 的深度/法线误差都会放大，
// 所以后面所有"拿这块板的观测去学东西"的地方都按这个量加权或门限。
static double Frontality(const cv::Vec3d& u, const cv::Vec3d& p, const cv::Vec3d& cam)
{
    const cv::Vec3d d = Unit(cam - p);
    if (Len(d) < 0.5) return 0.0;
    return std::max(0.0, std::min(1.0, u.dot(d)));
}

// 第 k 块板到车体中心的距离：偶数号（前后）用半深 b，奇数号（左右）用半宽 a
static double StateHalf(const cv::Mat& x, int k)
{
    return (k % 2 == 0) ? x.at<double>(kHalfB) : x.at<double>(kHalfA);
}

// 第 k 块板第 side 侧灯条的几何：中心 + 灯条方向（= 板 y 轴）
static void BarGeom(const TargetModel& m, const cv::Mat& x, int k, int side,
                    cv::Vec3d& center, cv::Vec3d& yaxis)
{
    const double a = x.at<double>(6) + k * 2.0 * CV_PI / m.plate_num;
    const cv::Vec3d u = m.e1 * std::cos(a) + m.e2 * std::sin(a);
    const cv::Vec3d C(x.at<double>(0), x.at<double>(1), x.at<double>(2));

    const cv::Matx33d R = PlateRot(m.up, u, m.tilt_deg, m.roll);
    const cv::Vec3d xax(R(0, 0), R(1, 0), R(2, 0));
    yaxis  = cv::Vec3d(R(0, 1), R(1, 1), R(2, 1));
    center = C + u * StateHalf(x, k) + m.up * PlateHeight(m, k) +
             xax * (side ? 0.5 * m.plate_w[k] : -0.5 * m.plate_w[k]);
}

// 由状态算第 k 块板某一侧灯条中心的像素坐标
static bool BarPixelFromState(const TargetModel& m, const cv::Mat& x, int k, int side,
                              const TfPose& T_F_C, const cv::Mat& K, const cv::Mat& D,
                              cv::Point2f& uv)
{
    cv::Vec3d c, y;
    BarGeom(m, x, k, side, c, y);
    return ProjectPointCam(c, T_F_C, K, D, uv);
}

// 一根灯条关联到哪块板的哪一侧：像素距离 + 灯条像素长度比 双重门限
static bool MatchBarObs(const TargetModel& m, const BarObs& bar, const TfPose& T_F_C,
                        const cv::Mat& K, const cv::Mat& D,
                        const detection_node::modeling_testConfig& cfg,
                        const std::vector<char>& edge_used,
                        int& best_k, int& best_side, cv::Point2f& best_uv, double& best_cost,
                        double* best_ratio = nullptr)
{
    const cv::Point2f uv_obs(0.5f * (bar.top.x + bar.bottom.x),
                             0.5f * (bar.top.y + bar.bottom.y));
    const double len_obs = bar.len > 1e-3 ? bar.len : 1.0;

    best_k    = -1;
    best_side = 0;
    best_cost = 1e9;

    for (int k = 0; k < m.plate_num; ++k) {
        for (int side = 0; side < 2; ++side) {
            // 同一条板边缘只允许被一根灯条占用：两条灯条抢同一根边缘肯定有一根是错的
            if (!edge_used.empty() && edge_used[k * 2 + side]) continue;

            cv::Vec3d c, y;
            BarGeom(m, m.x, k, side, c, y);

            cv::Point2f uv_c, uv_t, uv_b;
            if (!ProjectPointCam(c, T_F_C, K, D, uv_c)) continue;
            const double dpx = cv::norm(uv_obs - uv_c);
            if (dpx > cfg.bar_gate_px) continue;

            // 预测出来的灯条像素长度：用来区分"同一块板的左右两根"和别处的干扰
            double ratio = 0.0;
            if (ProjectPointCam(c + y * (m.plate_h * 0.5), T_F_C, K, D, uv_t) &&
                ProjectPointCam(c - y * (m.plate_h * 0.5), T_F_C, K, D, uv_b)) {
                const double len_pred = cv::norm(uv_t - uv_b);
                if (len_pred > 1e-3 && len_obs > 1e-3)
                    ratio = std::min(len_obs, len_pred) / std::max(len_obs, len_pred);
            }
            if (ratio < 0.20) continue;                     // 长度对不上，不是这根（侧板被切短也尽量用）

            const double cost = dpx + 60.0 * (1.0 - ratio);
            if (cost < best_cost) {
                best_cost = cost;
                best_k    = k;
                best_side = side;
                best_uv   = uv_c;
                if (best_ratio != nullptr) *best_ratio = ratio;
            }
        }
    }
    return best_k >= 0;
}

// 像素观测更新：数值雅可比（状态 8 维，观测 2 维）
// 注意：θ / ω / R 三列被特意置零 —— 灯条像素只用来撑住位置；
// 朝向由装甲板姿态负责，半径由弦长观测（ModelUpdateRadius）负责。
static void ModelUpdateBarPix(TargetModel& m, const cv::Point2f& uv_obs, int k, int side,
                              const TfPose& T_F_C, const cv::Mat& K, const cv::Mat& D,
                              const detection_node::modeling_testConfig& cfg)
{
    cv::Point2f h;
    if (!BarPixelFromState(m, m.x, k, side, T_F_C, K, D, h)) return;

    // 位置 1 mm、角度 0.1 mrad 的扰动足够
    const double eps[kStateN] = {1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-4, 1e-4};

    cv::Mat H = cv::Mat::zeros(2, kStateN, CV_64F);
    for (int j = 0; j < kStateN; ++j) {
        // 灯条只给"中心像素"这一个信息：对位置很敏感，对朝向有强歧义
        // （一根灯条看不出它是板的左边缘还是右边缘；侧板被切短时更糟）。
        // 实测把 θ 列放进来会把 ω 拽到 -300~-500 deg/s，所以 θ 仍交给装甲板姿态
        // + 逐板 ω 观测；灯条只修中心位置，a/b 交给 ModelUpdateHalf。
        if (j == 6 || j == 7 || j == kHalfA || j == kHalfB) continue;

        cv::Mat xp = m.x.clone();
        xp.at<double>(j) += eps[j];
        cv::Point2f hp;
        if (!BarPixelFromState(m, xp, k, side, T_F_C, K, D, hp)) return;
        H.at<double>(0, j) = (hp.x - h.x) / eps[j];
        H.at<double>(1, j) = (hp.y - h.y) / eps[j];
    }

    cv::Mat yv = cv::Mat::zeros(2, 1, CV_64F);
    yv.at<double>(0) = uv_obs.x - h.x;
    yv.at<double>(1) = uv_obs.y - h.y;

    const double sp = std::max(0.3, cfg.bar_meas_px);
    const cv::Mat R = cv::Mat::eye(2, 2, CV_64F) * (sp * sp);

    const cv::Mat S    = H * m.P * H.t() + R;
    const cv::Mat Sinv = S.inv(cv::DECOMP_CHOLESKY);
    if (Sinv.empty()) return;
    const cv::Mat Kg = m.P * H.t() * Sinv;

    m.x = m.x + Kg * yv;
    m.P = m.P - Kg * S * Kg.t();
    m.P = (m.P + m.P.t()) * 0.5;

    m.x.at<double>(6) = WrapPi(m.x.at<double>(6));
    m.x.at<double>(7) = std::max(-kOmegaMax, std::min(kOmegaMax, m.x.at<double>(7)));
    if (std::isnan(m.x.at<double>(0)) || std::isnan(m.P.at<double>(0, 0))) m.init = false;
}

// 绕任意单位轴转 angle（罗德里格斯）
static cv::Matx33d RotAxis(const cv::Vec3d& axis_in, double angle)
{
    const cv::Vec3d a = Unit(axis_in);
    const double c = std::cos(angle), s = std::sin(angle), t = 1.0 - c;
    return cv::Matx33d(t * a[0] * a[0] + c,       t * a[0] * a[1] - s * a[2], t * a[0] * a[2] + s * a[1],
                       t * a[0] * a[1] + s * a[2], t * a[1] * a[1] + c,       t * a[1] * a[2] - s * a[0],
                       t * a[0] * a[2] - s * a[1], t * a[1] * a[2] + s * a[0], t * a[2] * a[2] + c);
}

// 把 dt 秒前的点，按模型自己的刚体运动（中心平移 + 绕竖直轴转）外推到当前时刻。
// 半径对旋转不变，所以"暂存灯条 -> 当前时刻"的重投影是站得住的。
static cv::Vec3d PropagateToNow(const TargetModel& m, const cv::Vec3d& p_old, double dt)
{
    if (dt <= 1e-6) return p_old;
    const cv::Vec3d C(m.x.at<double>(0), m.x.at<double>(1), m.x.at<double>(2));
    const cv::Vec3d v(m.x.at<double>(3), m.x.at<double>(4), m.x.at<double>(5));
    const double    w = m.x.at<double>(7);
    const cv::Vec3d C_old = C - v * dt;                    // dt 秒前的中心
    return C + RotAxis(m.up, w * dt) * (p_old - C_old);     // 从旧时刻转到当前（+ω·dt）
}

// 单根灯条的"PnP"：像素长度定距离、中心像素定方向 -> 滤波系 3D 点。
// 灯条沿板面向上（后仰 tilt），投影长度按 cos(tilt) 缩了一点，这里粗补一下。
static bool BarToFilter3D(const BarObs& bar, const TfPose& T_F_C, const cv::Mat& K,
                          const cv::Mat& D, double plate_h, double tilt_deg, cv::Vec3d& p_F)
{
    if (K.empty() || plate_h <= 0.0) return false;
    if (std::fabs(bar.len) < 3.0) { ++g_cnt_shortbar; return false; }

    const double fy = K.at<double>(1, 1);
    const double tilt = tilt_deg * CV_PI / 180.0;
    const double Z = fy * plate_h * std::cos(tilt) / std::fabs(bar.len);   // 光轴方向距离
    if (!std::isfinite(Z) || Z < 0.15 || Z > 30.0) { ++g_cnt_zfail; return false; }

    std::vector<cv::Point2f> uv(1, cv::Point2f(0.5f * (bar.top.x + bar.bottom.x),
                                               0.5f * (bar.top.y + bar.bottom.y)));
    std::vector<cv::Point2f> und;
    try {
        cv::undistortPoints(uv, und, K, D);
    } catch (const cv::Exception&) {
        return false;
    }
    if (und.size() != 1) return false;

    const cv::Vec3d pc(und[0].x * Z, und[0].y * Z, Z);      // 相机系
    p_F = T_F_C.R * pc + T_F_C.t;                            // -> 滤波系
    return std::isfinite(p_F[0]);
}

// 3D 关联：这个灯条点离哪块板的哪一侧边缘最近
static bool MatchEdgeBy3D(const TargetModel& m, const cv::Vec3d& p, double gate,
                          int& k_out, int& side_out, double& dist_out)
{
    k_out    = -1;
    side_out = 0;
    dist_out = 1e9;
    for (int k = 0; k < m.plate_num; ++k) {
        for (int side = 0; side < 2; ++side) {
            cv::Vec3d c, y;
            BarGeom(m, m.x, k, side, c, y);
            const double d = Len(p - c);
            if (d < dist_out) { dist_out = d; k_out = k; side_out = side; }
        }
    }
    return k_out >= 0 && dist_out <= gate;
}

// 同圆弦长 -> 半径：两块板相隔 dk 个 2π/N，弦长 = 2R·sin(dk·π/N)
static bool RadiusFromChord(const TargetModel& m, const cv::Vec3d& p_a, int ka,
                            const cv::Vec3d& p_b, int kb, double& r_meas)
{
    if (ka < 0 || kb < 0 || ka == kb) return false;
    const int N = m.plate_num;
    int dk = std::abs(ka - kb);
    dk = std::min(dk, N - dk);
    if (dk <= 0) return false;

    const double chord = Len(p_a - p_b);
    if (!std::isfinite(chord) || chord < 0.03) return false;

    const double den = 2.0 * std::sin(dk * CV_PI / N);
    if (den < 1e-3) return false;

    r_meas = chord / den;
    return r_meas > kHalfMin && r_meas < kHalfMax;
}

// 半径的标量 EKF 更新（只动半径这一维，其余维度通过协方差跟着微调）
// 车体尺寸观测（按图纸）：灯条点必须落在它那块板所在的"面"上。
//   把灯条点相对中心的位置投到这块板的外法线上，应该正好等于 a（左右）或 b（前后）：
//       r = (p_灯条 − P)·u_k − a/b  ->  0
// 这是把"图纸里那条边到中心的距离"当成约束，比之前的弦长少了很多近似。
static void ModelUpdateHalf(TargetModel& m, const cv::Vec3d& p_bar, int k,
                            const cv::Vec3d& cam_pos,
                            const detection_node::modeling_testConfig& cfg)
{
    if (!m.init || k < 0) return;

    const int    ix  = (k % 2 == 0) ? kHalfB : kHalfA;
    const double psi = WrapPi(m.x.at<double>(6) + k * 2.0 * CV_PI / m.plate_num);
    const cv::Vec3d u  = m.e1 * std::cos(psi) + m.e2 * std::sin(psi);
    const cv::Vec3d du = m.e1 * (-std::sin(psi)) + m.e2 * std::cos(psi);
    const cv::Vec3d P(m.x.at<double>(0), m.x.at<double>(1), m.x.at<double>(2));
    const cv::Vec3d rel = p_bar - P;

    const double r = rel.dot(u) - m.x.at<double>(ix);
    if (!std::isfinite(r) || std::fabs(r) > 0.60) return;   // 明显是别的板/干扰

    // 灯条的深度是靠"像素长度"估的，只有 5~10% 精度；当这块板正对相机时，
    // 深度误差会整个进到 a/b 里。按 |u·视线方向| 膨胀观测噪声，正对时几乎不学。
    const double view_cos = std::fabs(u.dot(Unit(p_bar - cam_pos)));   // 1 = 正对相机，0 = 侧对
    const double s = std::max(0.005, cfg.bar_radius_meas) * (1.0 + 6.0 * view_cos * view_cos);

    cv::Mat H = cv::Mat::zeros(1, kStateN, CV_64F);
    for (int i = 0; i < 3; ++i) H.at<double>(0, i) = -u[i];   // 对中心位置
    H.at<double>(0, 6)  = rel.dot(du);                        // 对朝向
    H.at<double>(0, ix) = -1.0;                               // 对 a / b

    cv::Mat yv = cv::Mat::zeros(1, 1, CV_64F);
    yv.at<double>(0) = -r;

    const cv::Mat Rm = cv::Mat::eye(1, 1, CV_64F) * (s * s);

    const cv::Mat S    = H * m.P * H.t() + Rm;
    const cv::Mat Sinv = S.inv(cv::DECOMP_CHOLESKY);
    if (Sinv.empty()) return;
    const cv::Mat Kg = m.P * H.t() * Sinv;

    m.x = m.x + Kg * yv;
    m.P = m.P - Kg * S * Kg.t();
    m.P = (m.P + m.P.t()) * 0.5;

    m.x.at<double>(6) = WrapPi(m.x.at<double>(6));
    const double lo = std::max(kHalfMin, 0.5 * m.plate_w[k] + 0.02);   // 板得放得下
    m.x.at<double>(kHalfA) = std::max(lo, std::min(kHalfMax, m.x.at<double>(kHalfA)));
    m.x.at<double>(kHalfB) = std::max(lo, std::min(kHalfMax, m.x.at<double>(kHalfB)));
    if (std::isnan(m.x.at<double>(0))) m.init = false;
}

// 单根灯条：进暂存 -> 像素更新（撑位置）-> 弦长反推半径
// draft 是"一根灯条一条消息"，所以每次只处理一根，同一帧不会被重复算好几遍
static void BarPassOne(const BarObs& bar, const ros::Time& stamp)
{
    detection_node::modeling_testConfig cfg;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg = g_cfg;
    }
    if (!cfg.model_enable || !cfg.bar_use) return;
    if (!g_model.init) return;                  // 还没有整车状态：等装甲板那一帧先起个头

    // ---- 拖影/干扰抑制：只处理主车 ROI 内的灯条，并且每帧限量 ----
    // 原图里几千根噪声灯条全画出来会盖住车；这里按 ROI + 上限截断。
    {
        const cv::Point2f bc(0.5f * (bar.top.x + bar.bottom.x),
                             0.5f * (bar.top.y + bar.bottom.y));
        cv::Rect2f roi;
        {
            std::lock_guard<std::mutex> lock(g_roi_mutex);
            roi = g_primary_roi;
        }
        if (roi.width > 1.0f && cfg.model_bar_roi_margin >= 0.0) {
            const float mg = static_cast<float>(cfg.model_bar_roi_margin);
            const cv::Rect2f big(roi.x - mg, roi.y - mg,
                                 roi.width + 2.0f * mg, roi.height + 2.0f * mg);
            if (!big.contains(bc)) return;
        }

        std::lock_guard<std::mutex> lock(g_bars_mutex);
        if (g_bar_draw_stamp.isZero() ||
            std::fabs((stamp - g_bar_draw_stamp).toSec()) > 1e-3) {
            g_bar_draw.clear();
            g_bar_draw_stamp = stamp;
            g_model.bar_used = 0;
        }
        const size_t max_bars = static_cast<size_t>(
            std::max(4, static_cast<int>(cfg.model_bar_max)));
        if (g_bar_draw.size() >= max_bars) return;
    }

    cv::Mat K, D;
    std::string cam_frame;
    {
        std::lock_guard<std::mutex> lock(g_cam_mutex);
        K = g_cam_K;
        D = g_cam_D;
        cam_frame = g_cam_frame;
    }
    if (K.empty()) return;

    std::string filt_frame;
    TfPose T_F_C;
    ResolveFilterLink(cfg, stamp, cam_frame, filt_frame, T_F_C);
    if (g_model.frame != filt_frame) return;    // 滤波系变了：等装甲板这一帧重建

    TargetModel& m = g_model;
    m.up = UpInFrame(filt_frame, cam_frame, stamp);
    HorizontalBasis(m.up, m.e1, m.e2);

    ModelPredict(m, stamp, cfg);
    if (!m.init) return;

    const double ttl = std::max(0.05, cfg.bar_ttl);

    // ---- 1) 先做像素关联（板号/左右侧），再定 3D 点 ----
    std::vector<char> edge_used0(m.plate_num * 2, 0);
    int k0 = -1, side0 = 0;
    cv::Point2f uv0(0.0f, 0.0f);
    double cost0 = 0.0;
    double ratio0 = 0.0;
    const bool matched0 = MatchBarObs(m, bar, T_F_C, K, D, cfg, edge_used0,
                                      k0, side0, uv0, cost0, &ratio0);

    // 3D 点用"灯条像素长度"定深度（这是半径信息的唯一来源：模型先验会把信息抹掉），
    // 但长度比要够大 —— 侧板灯条常被车身切掉一截，短了就会把深度算远、半径算大。
    cv::Vec3d p_this(0.0, 0.0, 0.0);
    const bool has_this = BarToFilter3D(bar, T_F_C, K, D, m.plate_h, m.tilt_deg, p_this);

    if (has_this) {
        ++g_cnt_bar3d;
        BarCache bc;
        bc.p      = p_this;
        bc.stamp  = stamp;
        bc.top    = bar.top;
        bc.bottom = bar.bottom;
        bc.ratio  = ratio0;
        m.cache.push_back(bc);
    }
    // 过期清理 + 上限
    for (size_t i = m.cache.size(); i > 0; --i) {
        const double age = (stamp - m.cache[i - 1].stamp).toSec();
        if (!std::isfinite(age) || age < -1e-3 || age > ttl) m.cache.erase(m.cache.begin() + (i - 1));
    }
    while (m.cache.size() > 64) m.cache.erase(m.cache.begin());

    // ---- 2) 像素更新：撑住中心位置（θ/ω/R 不参与，见 ModelUpdateBarPix）----
    const int         k_px   = k0;
    const int         side_px = side0;
    const cv::Point2f uv_pred = uv0;
    const bool        matched = matched0;

    // 逐帧记录（画叠加图用）
    {
        std::lock_guard<std::mutex> lock(g_bars_mutex);
        const double dts = g_bar_draw_stamp.isZero() ? 1.0 : (stamp - g_bar_draw_stamp).toSec();
        if (g_bar_draw_stamp.isZero() || std::fabs(dts) > 1e-3 || g_bar_draw.size() > 128) {
            g_bar_draw.clear();
            g_bar_draw_stamp = stamp;
            m.bar_used = 0;              // 每帧重新计数
        }
        BarDraw d;
        d.top     = bar.top;
        d.bottom  = bar.bottom;
        d.matched = matched;
        d.pred    = uv_pred;
        if (matched) { d.k = k_px; d.side = side_px; }
        g_bar_draw.push_back(d);
    }

    if (matched) {
        const cv::Point2f uv_obs(0.5f * (bar.top.x + bar.bottom.x),
                                 0.5f * (bar.top.y + bar.bottom.y));
        ModelUpdateBarPix(m, uv_obs, k_px, side_px, T_F_C, K, D, cfg);
        ++m.bar_used;
        ++g_cnt_bar;
    }

    // ---- 3) 车体尺寸观测：把"暂存的灯条 3D 点"当约束，喂给 a / b ----
    // 图纸里的那条边：灯条所在的面到车体中心的距离就是 a（左右）或 b（前后）。
    // 所以只要知道这根灯条属于哪块板，就能给出 (p_灯条 − P)·u_k − a/b = 0 这一个标量观测；
    // 尺寸对目标自身旋转不变，所以暂存几帧的灯条照样能用（外推到当前时刻即可）。
    {
        const int max_use = std::max(1, static_cast<int>(cfg.bar_max_use));
        int used = 0;

        // 新灯条先来（像素关联给了准确的板号）；再从新到旧翻暂存
        std::vector<char> plate_used(m.plate_num, 0);
        for (size_t idx = 0; idx < m.cache.size() && used < max_use; ++idx) {
            const size_t ci = m.cache.size() - 1 - idx;          // 从最新往回
            const double age = (stamp - m.cache[ci].stamp).toSec();
            if (!std::isfinite(age) || age < -1e-3 || age > ttl) continue;

            cv::Vec3d p_now = PropagateToNow(m, m.cache[ci].p, std::max(0.0, age));

            // 关联：离哪块板所在的"面"最近（同时要求落在板宽范围内，别把对面那块认成这块）
            int k_use = -1;
            if (ci == m.cache.size() - 1 && matched) {
                k_use = k_px;
            } else {
                double best = 1e9;
                for (int k = 0; k < m.plate_num; ++k) {
                    const double psi = WrapPi(m.x.at<double>(6) + k * 2.0 * CV_PI / m.plate_num);
                    const cv::Vec3d u  = m.e1 * std::cos(psi) + m.e2 * std::sin(psi);
                    const cv::Vec3d du = m.e1 * (-std::sin(psi)) + m.e2 * std::cos(psi);
                    const cv::Vec3d P(m.x.at<double>(0), m.x.at<double>(1), m.x.at<double>(2));
                    const cv::Vec3d rel = p_now - P;
                    const double plane = std::fabs(rel.dot(u) - StateHalf(m.x, k));
                    const double span  = std::fabs(rel.dot(du));
                    if (span > 0.75 * m.plate_w[k] + 0.05) continue;
                    if (plane < best) { best = plane; k_use = k; }
                }
                if (k_use >= 0 && best > 0.12) k_use = -1;
            }
            if (!cfg.model_ab_est) continue;             // 尺寸默认靠实测填 init，不在这里估
            if (k_use < 0 || plate_used[k_use]) continue;
            if (m.cache[ci].ratio < 0.75) continue;      // 被车身切短的灯条会把尺寸带跑

            plate_used[k_use] = 1;
            ++g_cnt_edge3d;
            ModelUpdateHalf(m, p_now, k_use, T_F_C.t, cfg);
            ++g_cnt_radius;
            ++used;
        }
        g_radius_used_last = used;
    }

    m.last_seen = stamp;
    g_bar_used_last = m.bar_used;
}

// draft 每帧发一批灯条：每条消息恰好一根（一根灯条 = 一个 PolygonStamped）
// 约定（见 detection_hsv_draft.cpp 的 PublishFreeBars）：
//   points[0] = 上端中点，z = 夹角（度）；points[1] = 下端中点，z = 长度（像素）
static void BarsCallback(const geometry_msgs::PolygonStamped::ConstPtr& msg)
{
    if (msg->polygon.points.size() < 2) return;

    BarObs bar;
    bar.top    = cv::Point2f(static_cast<float>(msg->polygon.points[0].x),
                             static_cast<float>(msg->polygon.points[0].y));
    bar.bottom = cv::Point2f(static_cast<float>(msg->polygon.points[1].x),
                             static_cast<float>(msg->polygon.points[1].y));
    bar.angle  = msg->polygon.points[0].z;
    bar.len    = msg->polygon.points[1].z;
    if (std::fabs(bar.len) < 3.0) return;       // 太短：噪点

    ++g_cnt_bars;
    {
    }
    BarPassOne(bar, msg->header.stamp);
}

// 只解一次 PnP 的板法线方位角（多板配对用；和 QuadCallback 前半段一致）
static bool SolvePlateAzimuth(const std::vector<cv::Point2f>& quad, bool large,
                              const std_msgs::Header& hdr,
                              const cv::Mat& K, const cv::Mat& D,
                              const std::string& cam_frame,
                              const detection_node::modeling_testConfig& cfg,
                              double& az)
{
    const double w = large ? cfg.armor_large_w : cfg.armor_small_w;
    const double h = cfg.armor_h;
    const std::string frame = hdr.frame_id.empty() ? cam_frame : hdr.frame_id;

    cv::Vec3d up_cam(0.0, -1.0, 0.0);
    LookupUp(frame, hdr.stamp, up_cam);
    const ArmorPose pose = SolveArmorPose(quad, w, h, K, D, up_cam, cfg.armor_tilt_deg);
    if (!pose.valid || pose.reproj > cfg.pnp_max_reproj) return false;
    if (pose.tvec[2] < cfg.pnp_min_dist || pose.tvec[2] > cfg.pnp_max_dist) return false;

    std::string filt_frame;
    TfPose T_F_C;
    if (!ResolveFilterLink(cfg, hdr.stamp, cam_frame, filt_frame, T_F_C)) return false;

    const cv::Matx33d R_F_armor = T_F_C.R * pose.R;
    const cv::Vec3d   up_F = UpInFrame(filt_frame, cam_frame, hdr.stamp);
    cv::Vec3d e1, e2;
    HorizontalBasis(up_F, e1, e2);
    return MeasureAzimuth(R_F_armor, up_F, e1, e2, az);
}

// detection_hsv 的 ArmorDetection -> 复用 draft 的两个回调：
//   armors[]            -> 4 点 PolygonStamped（points[0].z=id, points[1].z=large）
//   未配对 light_bars[] -> 2 点 PolygonStamped（points[0].z=angle, points[1].z=length）
// 这样建模/EKF/可视化/rviz 全部不用改，只换输入源。
// 两种输入不要同时跑：draft 和 detection_hsv 同时发会重复喂同一块板。
static void ArmorDetectionCallback(const detection_node::ArmorDetection::ConstPtr& msg)
{
    if (!msg) return;
    ++g_cnt_det;
    const size_t n = msg->light_bars.size();

    // 一帧一条 ArmorDetection：先清掉上一帧的灯条绘制缓存。否则同一批灯条
    // 会一直 push，叠加图上出现成百上千根红/绿线的"拖影"。
    {
        std::lock_guard<std::mutex> lock(g_bars_mutex);
        g_bar_draw.clear();
        g_bar_draw_stamp = msg->header.stamp;
        g_model.bar_used = 0;
    }

    detection_node::modeling_testConfig cfg;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg = g_cfg;
    }
    cv::Mat K, D;
    std::string cam_frame;
    {
        std::lock_guard<std::mutex> lock(g_cam_mutex);
        K = g_cam_K;
        D = g_cam_D;
        cam_frame = g_cam_frame;
    }

    // ---- 已配对装甲板：按图像 x 从左到右，两两预配对（同车才绑定）----
    struct DetPlate {
        int         id     = 0;
        bool        large  = false;
        cv::Point2f center;
        cv::Rect2f  bbox;
        double      az     = 0.0;
        bool        az_ok  = false;
        std::vector<cv::Point2f> quad;
    };

    std::vector<DetPlate> det;
    det.reserve(msg->armors.size());
    for (size_t i = 0; i < msg->armors.size(); ++i) {
        const detection_node::Armor& a = msg->armors[i];
        if (a.left_bar_index >= n || a.right_bar_index >= n) continue;

        DetPlate d;
        d.id    = static_cast<int>(a.id);
        d.large = a.large;

        // 不要用 a.vertices：MakeArmorLight 里经过 RotateToTopLeft（按 x+y 最小找起点），
        // 大倾角时起点会换角，PnP 会解出翻 90°/180° 的姿态，夹角配对和 4 板模型都会歪。
        // 用左右灯条下标重建四角：左上、右上、右下、左下。
        const detection_node::LightBar& L = msg->light_bars[a.left_bar_index];
        const detection_node::LightBar& R = msg->light_bars[a.right_bar_index];
        const geometry_msgs::Point32 q[4] = {L.top, R.top, R.bottom, L.bottom};
        bool ok = true;
        for (int j = 0; j < 4; ++j) {
            const cv::Point2f p(q[j].x, q[j].y);
            if (!std::isfinite(p.x) || !std::isfinite(p.y)) { ok = false; break; }
            d.quad.push_back(p);
        }
        if (!ok) continue;

        d.center = 0.25f * (d.quad[0] + d.quad[1] + d.quad[2] + d.quad[3]);
        const cv::Rect bb = cv::boundingRect(d.quad);
        d.bbox = cv::Rect2f(static_cast<float>(bb.x), static_cast<float>(bb.y),
                            static_cast<float>(bb.width), static_cast<float>(bb.height));

        if (!K.empty())
            d.az_ok = SolvePlateAzimuth(d.quad, d.large, msg->header, K, D, cam_frame, cfg, d.az);
        det.push_back(d);
    }

    // ---- 未配对灯条 -> 候选装甲板 ----
    // 蓝方车常见：detection_hsv 只配出左侧一块板，前方另一块板的两根灯条
    // 留在 light_bars 里当"未配对"。这里把两根平行、等高、间距像一块板的
    // 灯条配成候选板，再做一次 PnP；候选板会和已配对板一起按 80~100° 夹角
    // 判断是否同一台车，从而让 4 板模型真正被"另一块板"撑住。
    std::vector<char> cand_bar_used(n, 0);
    if (cfg.model_pair_enable && !K.empty() && !det.empty()) {
        std::vector<int> free_bars;
        for (size_t i = 0; i < n; ++i) {
            const detection_node::LightBar& b = msg->light_bars[i];
            if (b.paired) continue;
            if (!std::isfinite(b.length) || b.length < 3.0f) continue;
            free_bars.push_back(static_cast<int>(i));
        }
        // 噪声场景下别做 O(n²) 全配对；只取最长的 24 根
        if (free_bars.size() > 24) {
            std::sort(free_bars.begin(), free_bars.end(),
                      [&](int a, int b) {
                          return msg->light_bars[a].length > msg->light_bars[b].length;
                      });
            free_bars.resize(24);
        }

        const double ref_w = std::max(20.0, static_cast<double>(det[0].bbox.width));
        struct CandPair { int a; int b; double score; };
        std::vector<CandPair> cands;
        for (size_t ai = 0; ai < free_bars.size(); ++ai) {
            for (size_t bi = ai + 1; bi < free_bars.size(); ++bi) {
                const detection_node::LightBar& A = msg->light_bars[free_bars[ai]];
                const detection_node::LightBar& B = msg->light_bars[free_bars[bi]];
                const double la = A.length, lb = B.length;
                if (la < 3.0 || lb < 3.0) continue;
                if (std::min(la, lb) / std::max(la, lb) < 0.5) continue;
                if (std::fabs(A.angle - B.angle) > 12.0) continue;      // 两根灯条要平行

                const cv::Point2f ca(0.5f * (A.top.x + A.bottom.x),
                                     0.5f * (A.top.y + A.bottom.y));
                const cv::Point2f cb(0.5f * (B.top.x + B.bottom.x),
                                     0.5f * (B.top.y + B.bottom.y));
                const double dx = std::fabs(ca.x - cb.x);
                // 灯条间距像一块板：0.35~2.2 倍参考板宽
                if (dx < 0.35 * ref_w || dx > 2.2 * ref_w) continue;
                const double max_len = std::max(la, lb);
                if (std::fabs(A.top.y - B.top.y) > 0.6 * max_len) continue;
                if (std::fabs(A.bottom.y - B.bottom.y) > 0.6 * max_len) continue;

                const double score = std::fabs(A.angle - B.angle) / 12.0 +
                                     std::fabs(la - lb) / max_len +
                                     std::fabs(dx - ref_w) / std::max(1.0, ref_w);
                CandPair c;
                c.a = free_bars[ai];
                c.b = free_bars[bi];
                c.score = score;
                cands.push_back(c);
            }
        }
        std::sort(cands.begin(), cands.end(),
                  [](const CandPair& a, const CandPair& b) { return a.score < b.score; });

        int added = 0;
        std::vector<char> used(n, 0);
        for (size_t ci = 0; ci < cands.size() && added < 2; ++ci) {
            const CandPair& c = cands[ci];
            if (used[c.a] || used[c.b]) continue;
            const detection_node::LightBar& A = msg->light_bars[c.a];
            const detection_node::LightBar& B = msg->light_bars[c.b];
            const detection_node::LightBar& L =
                (0.5f * (A.top.x + A.bottom.x) < 0.5f * (B.top.x + B.bottom.x)) ? A : B;
            const detection_node::LightBar& R = (&L == &A) ? B : A;

            DetPlate d;
            d.id    = 1000 + added;
            d.large = det[0].large;
            d.quad.push_back(cv::Point2f(L.top.x, L.top.y));
            d.quad.push_back(cv::Point2f(R.top.x, R.top.y));
            d.quad.push_back(cv::Point2f(R.bottom.x, R.bottom.y));
            d.quad.push_back(cv::Point2f(L.bottom.x, L.bottom.y));
            d.center = 0.25f * (d.quad[0] + d.quad[1] + d.quad[2] + d.quad[3]);
            const cv::Rect bb = cv::boundingRect(d.quad);
            d.bbox = cv::Rect2f(static_cast<float>(bb.x), static_cast<float>(bb.y),
                                static_cast<float>(bb.width), static_cast<float>(bb.height));

            // 候选板的 large/small 不能直接抄已配对板：蓝方车经常是"左侧大、前方小"。
            // 用候选板自己的像素宽 / 已配对板像素宽粗判（大:小 ≈ 235:120 ≈ 1.96）。
            const double wr = d.bbox.width / std::max(1.0f, det[0].bbox.width);
            d.large = det[0].large;
            if (wr > 1.45) d.large = true;
            else if (wr < 0.70) d.large = false;

            // 候选板也要过 PnP；过不了就当噪声，不参与配对
            if (!SolvePlateAzimuth(d.quad, d.large, msg->header, K, D, cam_frame, cfg, d.az))
                continue;
            d.az_ok = true;
            det.push_back(d);
            used[c.a] = used[c.b] = 1;
            cand_bar_used[c.a] = cand_bar_used[c.b] = 1;
            ++added;
        }
    }

    std::sort(det.begin(), det.end(),
              [](const DetPlate& a, const DetPlate& b) { return a.center.x < b.center.x; });

    std::vector<std::vector<int> > groups;
    if (!det.empty()) {
        if (!cfg.model_pair_enable || det.size() <= 1) {
            std::vector<int> all;
            for (size_t i = 0; i < det.size(); ++i) all.push_back(static_cast<int>(i));
            groups.push_back(all);
        } else {
            const double amin = std::min(cfg.model_pair_angle_min, cfg.model_pair_angle_max);
            const double amax = std::max(cfg.model_pair_angle_min, cfg.model_pair_angle_max);
            size_t i = 0;
            while (i < det.size()) {
                bool bound = false;
                if (i + 1 < det.size() && det[i].az_ok && det[i + 1].az_ok) {
                    const double dang =
                        std::fabs(WrapPi(det[i].az - det[i + 1].az)) * 180.0 / CV_PI;
                    if (dang >= amin && dang <= amax) {
                        std::vector<int> g;
                        g.push_back(static_cast<int>(i));
                        g.push_back(static_cast<int>(i + 1));
                        groups.push_back(g);
                        i += 2;
                        bound = true;
                    }
                }
                if (!bound) {
                    std::vector<int> g;
                    g.push_back(static_cast<int>(i));
                    groups.push_back(g);
                    ++i;
                }
            }
        }
    }

    // 每台车一个 ROI；主车 = 板数最多、其次面积最大
    std::vector<VehicleRoi> rois;
    int    primary = -1;
    int    best_plates = -1;
    double best_area   = -1.0;
    for (size_t gi = 0; gi < groups.size(); ++gi) {
        cv::Rect2f r = det[groups[gi][0]].bbox;
        for (size_t t = 0; t < groups[gi].size(); ++t) r |= det[groups[gi][t]].bbox;
        // 可见板只给出车的一部分；ROI 按板尺度的 2 倍外扩，覆盖整台车
        // （蓝方车常见：只检到左侧一块板，前方另一块板只剩未配对灯条）。
        // 板宽只给出车的一边；每侧外扩 0.5 个板宽 + rqt 的 margin，
        // 这样 ROI 覆盖整车，但不会一张图全绿。
        const float mg = static_cast<float>(cfg.model_pair_roi_margin) +
                         0.5f * std::max(r.width, r.height);
        VehicleRoi v;
        v.rect   = cv::Rect2f(r.x - mg, r.y - mg, r.width + 2.0f * mg, r.height + 2.0f * mg);
        v.plates = static_cast<int>(groups[gi].size());
        v.index  = static_cast<int>(gi);
        const double area = v.rect.width * v.rect.height;
        if (v.plates > best_plates || (v.plates == best_plates && area > best_area)) {
            best_plates = v.plates;
            best_area   = area;
            primary     = static_cast<int>(gi);
        }
        rois.push_back(v);
    }
    if (primary >= 0 && primary < static_cast<int>(rois.size()))
        rois[primary].primary = true;

    {
        std::lock_guard<std::mutex> lock(g_roi_mutex);
        g_vehicle_rois = rois;
        g_primary_roi  = (primary >= 0) ? rois[primary].rect : cv::Rect2f();
        g_primary_roi_stamp = msg->header.stamp;
    }

    // 只把主车的板喂给当前单模型；其他车先只画 ROI（多车 EKF 是下一步）
    if (primary >= 0) {
        for (size_t t = 0; t < groups[primary].size(); ++t) {
            const DetPlate& d = det[groups[primary][t]];
            geometry_msgs::PolygonStamped::Ptr poly(new geometry_msgs::PolygonStamped);
            poly->header = msg->header;
            poly->polygon.points.resize(4);
            for (int j = 0; j < 4; ++j) {
                poly->polygon.points[j].x = d.quad[j].x;
                poly->polygon.points[j].y = d.quad[j].y;
                poly->polygon.points[j].z = 0.0f;
            }
            poly->polygon.points[0].z = static_cast<float>(d.id);
            poly->polygon.points[1].z = d.large ? 1.0f : 0.0f;
            QuadCallback(poly);
        }
    }

    // ---- 没参与配对的灯条：撑住看不见的板 ----
    for (size_t i = 0; i < n; ++i) {
        const detection_node::LightBar& b = msg->light_bars[i];
        if (b.paired || cand_bar_used[i]) continue;
        if (!std::isfinite(b.length) || b.length < 3.0f) continue;

        geometry_msgs::PolygonStamped::Ptr poly(new geometry_msgs::PolygonStamped);
        poly->header = msg->header;
        poly->polygon.points.resize(2);
        poly->polygon.points[0] = b.top;
        poly->polygon.points[1] = b.bottom;
        poly->polygon.points[0].z = b.angle;
        poly->polygon.points[1].z = b.length;
        BarsCallback(poly);
    }
}

// t 时刻哪块板最正对相机（开火要打的那块）：外法线·指向相机 最大的
static int SelectHitPlate(const TargetModel& m, double t, const cv::Vec3d& cam_pos,
                          double tilt_deg, std::vector<Plate>& plates)
{
    BuildPlates(m, t, tilt_deg, plates);
    int    best   = -1;
    double best_s = 0.0;
    for (size_t i = 0; i < plates.size(); ++i) {
        const cv::Vec3d to_cam = Unit(cam_pos - plates[i].p);
        const cv::Vec3d u = m.e1 * std::cos(plates[i].az) + m.e2 * std::sin(plates[i].az);
        const double s = u.dot(to_cam);
        if (s > best_s) { best_s = s; best = static_cast<int>(i); }
    }
    return best;      // <0 表示 4 块板都背对相机
}

// 预测：t_hit = d(t)/X 不动点迭代，d 用"命中板"到相机的距离
static bool PredictHit(const TargetModel& m, const cv::Vec3d& cam_pos,
                       const detection_node::modeling_testConfig& cfg,
                       double& t_hit, int& hit_k, std::vector<Plate>& pred)
{
    const double X = cfg.bullet_speed;
    if (X < 1e-3) return false;

    double t = Len(PlateCenterAt(m, 0, 0.0) - cam_pos) / X;
    int    k = -1;
    for (int it = 0; it < 6; ++it) {
        k = SelectHitPlate(m, t, cam_pos, cfg.armor_tilt_deg, pred);
        if (k < 0) return false;
        const double d = Len(pred[k].p - cam_pos);
        const double t_new = d / X;
        const double diff = std::fabs(t_new - t);
        t = t_new;
        if (diff < 1e-4) break;
    }
    k = SelectHitPlate(m, t, cam_pos, cfg.armor_tilt_deg, pred);
    if (k < 0) return false;
    if (t > cfg.aim_max_flight) return false;

    // 弹道补偿（当前版本默认关）：整组预测板一起上抬，命中板本来就包含在 pred 里
    if (cfg.ballistic_enable) {
        const cv::Vec3d lift = Unit(m.up) * (0.5 * cfg.ballistic_g * t * t);
        for (size_t i = 0; i < pred.size(); ++i) pred[i].p = pred[i].p + lift;
    }

    t_hit = t;
    hit_k = k;
    return true;
}

// ===== 发布：rviz MarkerArray =====
static visualization_msgs::Marker MakeMarker(const std_msgs::Header& hdr, const std::string& ns,
                                             int id, int type, const cv::Scalar& bgr, double width)
{
    visualization_msgs::Marker m;
    m.header = hdr;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.color.a = 0.95;
    m.color.r = static_cast<float>(bgr[2]);
    m.color.g = static_cast<float>(bgr[1]);
    m.color.b = static_cast<float>(bgr[0]);
    m.scale.x = width;
    m.scale.y = width;
    m.scale.z = width;
    m.lifetime = ros::Duration(0.3);      // 短暂保留：上游断了 marker 自己消失
    return m;
}

// 装甲板 4 个角（左上、右上、右下、左下；x 轴指向图像左、y 轴朝上）
static void PlateCorners(const Plate& pl, double w, double h, vector<cv::Point3f>& out)
{
    const cv::Vec3d ax(pl.R(0, 0), pl.R(1, 0), pl.R(2, 0));
    const cv::Vec3d ay(pl.R(0, 1), pl.R(1, 1), pl.R(2, 1));
    const cv::Vec3d hx = ax * (w * 0.5);
    const cv::Vec3d hy = ay * (h * 0.5);
    out = {cv::Point3f(pl.p + hx + hy), cv::Point3f(pl.p - hx + hy),
           cv::Point3f(pl.p - hx - hy), cv::Point3f(pl.p + hx - hy)};
}

static void AddQuadMarker(visualization_msgs::Marker& m, const Plate& pl, double w, double h)
{
    vector<cv::Point3f> c;
    PlateCorners(pl, w, h, c);
    for (int i = 0; i < 4; ++i) {
        const cv::Point3f& a = c[i];
        const cv::Point3f& b = c[(i + 1) % 4];
        geometry_msgs::Point pa, pb;
        pa.x = a.x; pa.y = a.y; pa.z = a.z;
        pb.x = b.x; pb.y = b.y; pb.z = b.z;
        m.points.push_back(pa);
        m.points.push_back(pb);
    }
}

// 只要一个位置、不要姿态的 Plate（画圆心 / 轴线用）
static Plate PointPlate(const cv::Vec3d& p)
{
    Plate pl;
    pl.p = p;
    return pl;
}

// 滤波系 -> 相机系
static Plate PlateToCam(const Plate& in, const TfPose& T_F_C)
{
    Plate out = in;
    out.p = T_F_C.R.t() * (in.p - T_F_C.t);
    out.R = T_F_C.R.t() * in.R;
    return out;
}

// ===== 发布：armor_predict 叠加图 =====
static bool ProjectPlate(const Plate& pl, double w, double h, const cv::Mat& K, const cv::Mat& D,
                         vector<cv::Point2f>& uv)
{
    if (K.empty()) return false;

    // PlateCorners 给的**已经是相机系坐标**（中心 ± 轴向偏移），所以这里用零位姿直接投，
    // 不要再把 rvec/tvec 乘一遍 —— 那样等于把整块板绕自己再转一次。
    vector<cv::Point3f> obj;
    PlateCorners(pl, w, h, obj);

    try {
        const cv::Mat zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::projectPoints(obj, zero, zero, K, D, uv);
    } catch (const cv::Exception&) {
        return false;
    }
    return uv.size() == 4;
}

static void DrawDashedLine(cv::Mat& img, const cv::Point2f& a, const cv::Point2f& b,
                           const cv::Scalar& c, int thick, double dash = 9.0, double gap = 6.0);

static void DrawPoly(cv::Mat& img, const vector<cv::Point2f>& uv, const cv::Scalar& c, int thick,
                     const std::string& label, const cv::Scalar& text_c, bool dashed = false)
{
    for (int i = 0; i < 4; ++i) {
        const cv::Point2f& a = uv[i];
        const cv::Point2f& b = uv[(i + 1) % 4];
        if (a.x < -1e4f || a.y < -1e4f || b.x < -1e4f || b.y < -1e4f) continue;   // 投到相机后面
        if (a.x > 1e5f || a.y > 1e5f || b.x > 1e5f || b.y > 1e5f) continue;
        if (dashed) DrawDashedLine(img, a, b, c, thick);
        else        cv::line(img, a, b, c, thick, cv::LINE_AA);
    }
    if (!label.empty()) {
        cv::putText(img, label, uv[0] + cv::Point2f(4, -4), cv::FONT_HERSHEY_SIMPLEX, 0.45,
                    text_c, 1, cv::LINE_AA);
    }
}

// 虚线（见实遮虚的"虚"）
static void DrawDashedLine(cv::Mat& img, const cv::Point2f& a, const cv::Point2f& b,
                           const cv::Scalar& c, int thick, double dash, double gap)
{
    const cv::Point2f d = b - a;
    const double len = std::sqrt(static_cast<double>(d.x) * d.x + static_cast<double>(d.y) * d.y);
    if (!(len > 1e-3) || !std::isfinite(len)) return;
    const cv::Point2f u = d / static_cast<float>(len);

    double t = 0.0;
    while (t < len) {
        const double t2 = std::min(len, t + dash);
        cv::line(img, a + u * static_cast<float>(t), a + u * static_cast<float>(t2), c, thick,
                 cv::LINE_AA);
        t = t2 + gap;
    }
}

// 车体矩形的 4 个角（按图纸：半深 b 沿 u(φ)，半宽 a 沿 u(φ+90°)）
//   角点顺序：+b+a、−b+a、−b−a、+b−a（顺时针/逆时针不影响画框）
static void BodyBoxCorners(const TargetModel& m, const cv::Mat& x, double t, double h,
                          cv::Vec3d c[4])
{
    const double phi = x.at<double>(6) + x.at<double>(7) * t;
    const cv::Vec3d u0 = m.e1 * std::cos(phi) + m.e2 * std::sin(phi);
    const cv::Vec3d u1 = m.e1 * (-std::sin(phi)) + m.e2 * std::cos(phi);
    const cv::Vec3d P(x.at<double>(0) + x.at<double>(3) * t,
                      x.at<double>(1) + x.at<double>(4) * t,
                      x.at<double>(2) + x.at<double>(5) * t);
    const double ha = x.at<double>(kHalfA);
    const double hb = x.at<double>(kHalfB);
    const cv::Vec3d up = m.up * h;
    c[0] = P + u0 * hb + u1 * ha + up;
    c[1] = P - u0 * hb + u1 * ha + up;
    c[2] = P - u0 * hb - u1 * ha + up;
    c[3] = P + u0 * hb - u1 * ha + up;
}

// 板的上边缘中点（沿板面向上 h/2）
static cv::Vec3d PlateTopMid(const Plate& pl, double plate_h)
{
    const cv::Vec3d yax(pl.R(0, 1), pl.R(1, 1), pl.R(2, 1));
    return pl.p + yax * (plate_h * 0.5);
}

// 车体（近似成半径 R 的竖圆柱）会不会挡住这块板：相机 -> 板 的线段是否穿进圆柱内部。
// 返回 true = 看得见（实线）；false = 被车体挡住（虚线）。这就是"见实遮虚"的判据。
static bool PlateVisibleFrom(const cv::Vec3d& p, const cv::Vec3d& cam, const cv::Vec3d& C,
                             const cv::Vec3d& up, double R)
{
    // 只谈俯视方向上的遮挡：把三个点投到水平面
    const cv::Vec3d p2   = p   - up * (p   - C).dot(up);
    const cv::Vec3d cam2 = cam - up * (cam - C).dot(up);
    const cv::Vec3d C2   = C   - up * cv::Vec3d(0.0, 0.0, 0.0);   // C 本身就在轴上

    const cv::Vec3d d  = p2 - cam2;
    const double    dd = d.dot(d);
    if (dd < 1e-6) return true;

    double t = (C2 - cam2).dot(d) / dd;          // 圆心在"相机->板"方向上的投影参数
    t = std::max(0.0, std::min(1.0, t));
    const double dist = Len(C2 - (cam2 + d * t));

    // 最近点落在中间且距离小于半径 -> 线段穿进车体 -> 被挡
    return !(dist < R - 0.02 && t < 0.98);
}

// 相机系点 -> 像素（点本身就在相机系，用零位姿投）
static bool ProjectCamPt(const cv::Vec3d& pc, const cv::Mat& K, const cv::Mat& D, cv::Point2f& uv)
{
    if (K.empty() || pc[2] <= 0.05) return false;
    vector<cv::Point3f> obj(1);
    obj[0] = cv::Point3f(static_cast<float>(pc[0]), static_cast<float>(pc[1]),
                         static_cast<float>(pc[2]));
    vector<cv::Point2f> out;
    try {
        const cv::Mat zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::projectPoints(obj, zero, zero, K, D, out);
    } catch (const cv::Exception&) {
        return false;
    }
    if (out.size() != 1) return false;
    uv = out[0];
    return true;
}

// 画"车体中心 + 每块板上边缘中点 -> 中心"的连线。
// 见实遮虚：这块板看得见就实线，被车体挡住就虚线。
static void DrawCenterWeb(cv::Mat& img, const std::vector<cv::Vec3d>& pts,
                          const std::vector<cv::Matx33d>& rots, const std::vector<char>& vis,
                          const cv::Vec3d& center, double plate_h, const cv::Mat& K,
                          const cv::Mat& D, const cv::Scalar& line_c, const cv::Scalar& dot_c,
                          int thick)
{
    cv::Point2f cuv;
    const bool has_c = ProjectCamPt(center, K, D, cuv);

    for (size_t i = 0; i < pts.size() && i < rots.size(); ++i) {
        if (!has_c) break;
        const cv::Vec3d yax(rots[i](0, 1), rots[i](1, 1), rots[i](2, 1));
        const cv::Vec3d top_mid = pts[i] + yax * (plate_h * 0.5);

        cv::Point2f tuv;
        if (!ProjectCamPt(top_mid, K, D, tuv)) continue;

        const bool visible = (i < vis.size()) ? (vis[i] != 0) : true;
        if (visible) cv::line(img, tuv, cuv, line_c, thick, cv::LINE_AA);
        else         DrawDashedLine(img, tuv, cuv, line_c, thick);

        // 上边缘中点画个小方块，方便和装甲板框对上
        cv::rectangle(img, tuv - cv::Point2f(3, 3), tuv + cv::Point2f(3, 3), dot_c, 1, cv::LINE_AA);
    }

    if (has_c) {
        // 车体中心：圆环 + 十字 + 标签
        cv::circle(img, cuv, 7, dot_c, 1, cv::LINE_AA);
        cv::line(img, cuv - cv::Point2f(11, 0), cuv + cv::Point2f(11, 0), dot_c, 1, cv::LINE_AA);
        cv::line(img, cuv - cv::Point2f(0, 11), cuv + cv::Point2f(0, 11), dot_c, 1, cv::LINE_AA);
        cv::putText(img, "C", cuv + cv::Point2f(9, -9), cv::FONT_HERSHEY_SIMPLEX, 0.45, dot_c, 1,
                    cv::LINE_AA);
    }
}

// 画车体矩形（图纸里那圈红线）：4 条边，按对应板的可见性走实线/虚线
static void DrawBodyBox(cv::Mat& img, const std::vector<cv::Vec3d>& corners,
                        const std::vector<char>& vis, const cv::Mat& K, const cv::Mat& D,
                        const cv::Scalar& col, int thick)
{
    if (corners.size() < 4) return;
    cv::Point2f uv[4];
    for (int i = 0; i < 4; ++i)
        if (!ProjectCamPt(corners[i], K, D, uv[i])) return;

    for (int i = 0; i < 4; ++i) {
        const int  plate = (i + 1) % 4;                     // 这条边属于哪块板所在的"面"
        const bool visible = (plate < static_cast<int>(vis.size())) ? (vis[plate] != 0) : true;
        if (visible) cv::line(img, uv[i], uv[(i + 1) % 4], col, thick, cv::LINE_AA);
        else         DrawDashedLine(img, uv[i], uv[(i + 1) % 4], col, thick);
    }
}

// 每台车的图像 ROI：主车绿色加粗，其他车橙色；V1/V2… 只是配对结果编号
static void DrawVehicleRois(cv::Mat& img)
{
    std::vector<VehicleRoi> rois;
    {
        std::lock_guard<std::mutex> lock(g_roi_mutex);
        rois = g_vehicle_rois;
    }
    for (size_t i = 0; i < rois.size(); ++i) {
        const cv::Scalar c = rois[i].primary ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 160, 255);
        const cv::Rect r(cvRound(rois[i].rect.x), cvRound(rois[i].rect.y),
                         cvRound(rois[i].rect.width), cvRound(rois[i].rect.height));
        cv::rectangle(img, r, c, rois[i].primary ? 2 : 1, cv::LINE_AA);
        char label[32];
        std::snprintf(label, sizeof(label), "V%d%s", rois[i].index + 1,
                      rois[i].primary ? "*" : "");
        const int lx = std::max(0, std::min(img.cols - 60, r.x + 4));
        const int ly = std::max(16, r.y - 5);
        cv::putText(img, label, cv::Point(lx, ly), cv::FONT_HERSHEY_SIMPLEX, 0.55, c, 1, cv::LINE_AA);
    }
}

static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg)
{
    if (msg->data.empty()) return;

    detection_node::modeling_testConfig cfg;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg = g_cfg;
    }
    if (!cfg.model_enable || (!cfg.model_publish_image && !cfg.model_publish_view)) return;

    cv::Mat K, D;
    {
        std::lock_guard<std::mutex> lock(g_cam_mutex);
        K = g_cam_K;
        D = g_cam_D;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception&) {
        return;
    }
    cv::Mat raw = cv_ptr->image.clone();          // 两种图都 clone 自原图
    cv::Mat img = raw.clone();                    // armor_predict：完整叠加图
    if (K.empty()) {
        if (cfg.model_publish_image && pub_predict_img) {
            cv_bridge::CvImage out;
            out.header = msg->header;
            out.encoding = sensor_msgs::image_encodings::BGR8;
            out.image = img;
            pub_predict_img.publish(out.toImageMsg());
        }
        return;
    }

    RenderData r;
    {
        std::lock_guard<std::mutex> lock(g_render_mutex);
        r = g_render;
    }
    std::vector<BarDraw> bars_draw;
    {
        std::lock_guard<std::mutex> lock(g_bars_mutex);
        bars_draw = g_bar_draw;
        if (bars_draw.size() > 128)                     // 时间戳异常的兜底：只画最近 128 根
            bars_draw.erase(bars_draw.begin(), bars_draw.end() - 128);
    }

    const double pl_w = r.large ? cfg.armor_large_w : cfg.armor_small_w;
    const double pl_h = cfg.armor_h;

    if (r.valid && !r.cur_p.empty()) {
        vector<cv::Point2f> uv;
        // 现在：绿；预测：橙；命中板：黄加粗
        for (size_t i = 0; i < r.cur_p.size(); ++i) {
            Plate pl;
            pl.p = r.cur_p[i];
            pl.R = r.cur_R[i];
            const double w_pl = (i < r.cur_w.size()) ? r.cur_w[i] : pl_w;
            if (!ProjectPlate(pl, w_pl, pl_h, K, D, uv)) continue;
            const bool hit = (static_cast<int>(i) == r.matched);
            const bool vis = (i < r.cur_vis.size()) ? (r.cur_vis[i] != 0) : true;
            DrawPoly(img, uv, hit ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 200, 0),
                     hit ? 2 : 1, cv::format("%d", static_cast<int>(i)),
                     cv::Scalar(0, 255, 255), !vis);
        }
        for (size_t i = 0; i < r.pred_p.size(); ++i) {
            Plate pl;
            pl.p = r.pred_p[i];
            pl.R = r.pred_R[i];
            const double w_pl = (i < r.pred_w.size()) ? r.pred_w[i] : pl_w;
            if (!ProjectPlate(pl, w_pl, pl_h, K, D, uv)) continue;
            const bool hit = (static_cast<int>(i) == r.hit);
            const bool vis = (i < r.pred_vis.size()) ? (r.pred_vis[i] != 0) : true;
            DrawPoly(img, uv, hit ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 140, 255),
                     hit ? 3 : 2, hit ? cv::format("HIT %d", static_cast<int>(i)) : std::string(),
                     cv::Scalar(0, 255, 255), !vis);
        }
        if (r.has_meas) {
            for (int i = 0; i < 4; ++i)
                cv::line(img, r.meas[i], r.meas[(i + 1) % 4], cv::Scalar(255, 255, 255), 1,
                         cv::LINE_AA);
        }

        // 车体矩形（图纸里的车身框，灰色）
        DrawBodyBox(img, r.body_p, r.body_vis, K, D, cv::Scalar(150, 150, 150), 1);

        // 车体中心 + 每块板上边缘中点到中心的连线（见实遮虚）。
        // 这里只画"现在的板"；预测的板 + 它们的连线在 armor_view 里（避免主图太挤）。
        if (r.has_center) {
            DrawCenterWeb(img, r.cur_p, r.cur_R, r.cur_vis, r.center_cam, pl_h, K, D,
                          cv::Scalar(0, 220, 0), cv::Scalar(0, 255, 255), 1);
        }

        // 提前量箭头：从"现在这块板"指向"弹丸飞到时的位置"，箭头长度就是补偿量
        if (r.has_lead) {
            vector<cv::Point3f> pts(2);
            pts[0] = cv::Point3f(static_cast<float>(r.lead_from[0]),
                                 static_cast<float>(r.lead_from[1]),
                                 static_cast<float>(r.lead_from[2]));
            pts[1] = cv::Point3f(static_cast<float>(r.lead_to[0]),
                                 static_cast<float>(r.lead_to[1]),
                                 static_cast<float>(r.lead_to[2]));
            vector<cv::Point2f> uv;
            try {
                const cv::Mat zero = cv::Mat::zeros(3, 1, CV_64F);
                cv::projectPoints(pts, zero, zero, K, D, uv);   // 点本身就在相机系
                if (uv.size() == 2) {
                    cv::arrowedLine(img, uv[0], uv[1], cv::Scalar(0, 255, 255), 2,
                                    cv::LINE_AA, 0, 0.25);
                    cv::putText(img, cv::format("lead %.0fcm",
                                                100.0 * cv::norm(r.lead_to - r.lead_from)),
                                uv[1] + cv::Point2f(8, 14), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
                }
            } catch (const cv::Exception&) {
            }
        }

        // 未配对灯条：绿 = 关联到模型某块板并参与了更新，红 = 没关联上（当干扰丢掉）
        int bar_ok = 0;
        for (size_t i = 0; i < bars_draw.size(); ++i) {
            const BarDraw& b = bars_draw[i];
            if (b.matched) {
                ++bar_ok;
                cv::line(img, b.top, b.bottom, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
                cv::circle(img, b.pred, 4, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
                cv::putText(img, cv::format("%d%c", b.k, b.side ? 'R' : 'L'),
                            b.top + cv::Point2f(5, -5), cv::FONT_HERSHEY_SIMPLEX, 0.4,
                            cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
            } else {
                cv::line(img, b.top, b.bottom, cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
            }
        }

        // HUD：和 detection 一样的左上角风格
        const string txt[4] = {
            cv::format("MODEL  plates=%d  d=%.2fm  bars=%d/%d",
                       static_cast<int>(r.cur_p.size()), r.d, bar_ok,
                       static_cast<int>(bars_draw.size())),
            cv::format("omega=%.1f deg/s  t_hit=%.3fs", r.omega * 180.0 / CV_PI, r.t_hit),
            cv::format("hit=%d  matched=%d  X=%.0f m/s", r.hit, r.matched, cfg.bullet_speed),
            cv::format("plate_kin k=%d  w=%.1f deg/s  R=%.3f m",
                       r.plate_kin_k, r.plate_omega * 180.0 / CV_PI, r.plate_radius)
        };
        for (int i = 0; i < 4; ++i)
            cv::putText(img, txt[i], cv::Point(10, 28 + i * 26), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                        cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    } else {
        cv::putText(img, "MODEL  no target", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    }

    // ROI 超时：目标消失后别让旧 ROI 继续过滤灯条 / 画在图上
    {
        std::lock_guard<std::mutex> lock(g_roi_mutex);
        if (!g_primary_roi_stamp.isZero() &&
            (msg->header.stamp - g_primary_roi_stamp).toSec() > 0.5) {
            g_vehicle_rois.clear();
            g_primary_roi = cv::Rect2f();
            g_primary_roi_stamp = ros::Time();
        }
    }

    DrawVehicleRois(img);

    if (cfg.model_publish_image && pub_predict_img) {
        cv_bridge::CvImage out;
        out.header = msg->header;
        out.encoding = sensor_msgs::image_encodings::BGR8;
        out.image = img;
        pub_predict_img.publish(out.toImageMsg());
    }

    // ---- armor_view：只画"预测的装甲板（绿框）+ 到车体中心的连线（黄线）"----
    if (cfg.model_publish_view && pub_view_img) {
        cv::Mat view = raw.clone();
        if (r.valid && !r.pred_p.empty() && r.has_center) {
            for (size_t i = 0; i < r.pred_p.size(); ++i) {
                Plate pl;
                pl.p = r.pred_p[i];
                pl.R = r.pred_R[i];
                vector<cv::Point2f> uv;
                const double w_pl = (i < r.pred_w.size()) ? r.pred_w[i] : pl_w;
                if (!ProjectPlate(pl, w_pl, pl_h, K, D, uv)) continue;
                const bool vis = (i < r.pred_vis.size()) ? (r.pred_vis[i] != 0) : true;
                DrawPoly(view, uv, cv::Scalar(0, 255, 0), 2,
                         cv::format("%d", static_cast<int>(i)), cv::Scalar(0, 255, 0), !vis);
            }
            DrawBodyBox(view, r.body_pred_p, r.body_vis, K, D, cv::Scalar(0, 255, 0), 2);
            DrawCenterWeb(view, r.pred_p, r.pred_R, r.pred_vis, r.center_pred_cam, pl_h, K, D,
                          cv::Scalar(0, 255, 255), cv::Scalar(0, 255, 255), 2);
        }

        DrawVehicleRois(view);

        cv_bridge::CvImage out;
        out.header = msg->header;
        out.encoding = sensor_msgs::image_encodings::BGR8;
        out.image = view;
        pub_view_img.publish(out.toImageMsg());
    }
}

// ===== 主处理：一次角点 -> PnP -> 匹配板号 -> 更新模型 -> 建 4 块板 -> 发 marker =====
static void QuadCallback(const geometry_msgs::PolygonStamped::ConstPtr& msg)
{
    if (msg->polygon.points.size() < 4) return;
    ++g_cnt_recv;
    if (!msg->header.stamp.isZero()) g_last_stamp = msg->header.stamp;

    detection_node::modeling_testConfig cfg;
    {
        std::lock_guard<std::mutex> lock(g_cfg_mutex);
        cfg = g_cfg;
    }
    if (!cfg.model_enable) return;

    cv::Mat K, D;
    std::string cam_frame;
    {
        std::lock_guard<std::mutex> lock(g_cam_mutex);
        K = g_cam_K;
        D = g_cam_D;
        cam_frame = g_cam_frame;
    }
    if (K.empty()) {
        ++g_cnt_nocam;
        static int warn = 0;
        if (++warn % 50 == 1) ROS_WARN("modeling: 还没收到 camera_info，跳过");
        return;
    }

    vector<cv::Point2f> quad(4);
    for (int i = 0; i < 4; ++i)
        quad[i] = cv::Point2f(msg->polygon.points[i].x, msg->polygon.points[i].y);
    const bool large = msg->polygon.points[1].z > 0.5f;

    const double w = large ? cfg.armor_large_w : cfg.armor_small_w;
    const double h = cfg.armor_h;
    const std::string frame = msg->header.frame_id.empty() ? cam_frame : msg->header.frame_id;

    cv::Vec3d up_cam(0.0, -1.0, 0.0);
    LookupUp(frame, msg->header.stamp, up_cam);

    const ArmorPose pose = SolveArmorPose(quad, w, h, K, D, up_cam, cfg.armor_tilt_deg);
    if (!pose.valid) { ++g_cnt_invalid; return; }
    if (pose.reproj > cfg.pnp_max_reproj) return;
    if (pose.tvec[2] < cfg.pnp_min_dist || pose.tvec[2] > cfg.pnp_max_dist) { ++g_cnt_dist; return; }
    ++g_cnt_ok;

    // 画图 / 灯条过滤用的 ROI：ArmorDetection 配对路径会先给整组 ROI（同 stamp），
    // 这里只在没有新 ROI 时退回单板包围盒（draft 路径）。
    {
        std::lock_guard<std::mutex> lock(g_roi_mutex);
        if (g_primary_roi_stamp.isZero() || msg->header.stamp > g_primary_roi_stamp) {
            const cv::Rect bb = cv::boundingRect(quad);
            const float mg = static_cast<float>(cfg.model_pair_roi_margin);
            g_primary_roi = cv::Rect2f(bb.x - mg, bb.y - mg,
                                       bb.width + 2.0f * mg, bb.height + 2.0f * mg);
            g_primary_roi_stamp = msg->header.stamp;
        }
    }

    // ---- 1) 换到滤波系 ----
    std::string filt_frame;
    TfPose T_F_C;
    if (!ResolveFilterLink(cfg, msg->header.stamp, cam_frame, filt_frame, T_F_C)) {
        static int warn = 0;
        if (++warn % 100 == 1)
            ROS_WARN("modeling: 没有 odom/base_link，建模退回相机系（云台运动会当成目标在动）");
    }

    const cv::Vec3d   p_F = T_F_C.R * pose.tvec + T_F_C.t;
    const cv::Matx33d R_F_armor = T_F_C.R * pose.R;

    const cv::Vec3d up_F = UpInFrame(filt_frame, cam_frame, msg->header.stamp);
    cv::Vec3d e1, e2;
    HorizontalBasis(up_F, e1, e2);

    double az = 0.0;
    if (!MeasureAzimuth(R_F_armor, up_F, e1, e2, az)) { ++g_cnt_invalid; return; }

    // ---- 2) 车的参数变了 / 换滤波系 → 重建 ----
    TargetModel& m = g_model;
    const int    n = std::max(3, std::min(4, static_cast<int>(cfg.model_plate_num)));
    if (m.frame != filt_frame || m.plate_num != n) {
        const bool had = m.init;
        m = TargetModel();
        m.frame     = filt_frame;
        m.plate_num = n;
        m.h[0] = cfg.model_h_a;  m.h[1] = cfg.model_h_b;
        // 每块板默认宽度：偶数号（前/后）小装甲，奇数号（左/右）大装甲。
        // 看到实物后按 k 用 detection 的 large 覆盖。
        for (int i = 0; i < 8; ++i)
            m.plate_w[i] = (i % 2 == 0) ? cfg.armor_small_w : cfg.armor_large_w;
        if (had) ROS_INFO("modeling: 车身参数/滤波系变化，重建整车模型");
    }
    m.up = up_F;
    m.e1 = e1;
    m.e2 = e2;
    m.coplanar = cfg.model_coplanar;
    m.h[0] = cfg.model_h_a;   // 高度差允许在线改（rqt 拖动即时生效）
    m.h[1] = cfg.model_h_b;
    m.tilt_deg = cfg.armor_tilt_deg;
    m.plate_h  = cfg.armor_h;
    m.large    = large;
    m.last_seen = msg->header.stamp;

    // ---- 3) 匹配板号 + 滤波更新 ----
    bool fed = false;
    double w_prev = 0.0;
    if (m.init) {
        w_prev = m.x.at<double>(7);
        ModelPredict(m, msg->header.stamp, cfg);
    }

    if (!m.init) {
        ModelReset(m, p_F, az, 0, msg->header.stamp, cfg, false);
        fed = true;
    } else {
        double cost = 0.0;
        const int k = MatchPlate(m, p_F, az, cost);
        const double dth = std::fabs(WrapPi(az - WrapPi(m.x.at<double>(6) + k * 2.0 * CV_PI / n)));
        const double dp  = Len(p_F - PlateCenterAt(m, k, 0.0));
        if (dth > cfg.ekf_reset_angle * CV_PI / 180.0 || dp > cfg.model_update_dist) {
            // 换板 / PnP 野值：保留 v/ω，只重置位置，避免一步把平移速度带飞
            ModelReset(m, p_F, az, k, msg->header.stamp, cfg, true);
            ROS_DEBUG("modeling: 匹配跳变 cost=%.2f dp=%.2f", cost, dp);
        } else {
            // 这块板这次有多正对相机（0~1）。
            // 注意不能拿 PnP 的法线去算 —— 检测器本来就只报"看起来是正面"的板，那个值恒≈1。
            // 用图像里的透视缩短更实在：观测到的板宽 / 理论板宽（fx·W/Z），斜视时按 cos 缩短。
            const double obs_w = cv::norm(quad[1] - quad[0]);      // 上边 = 板宽方向
            const double exp_w = std::max(1.0, K.at<double>(0, 0) * w / std::max(0.5, pose.tvec[2]));
            const double face  = std::max(0.0, std::min(1.0, obs_w / exp_w));
            ++g_cnt_face_n;
            g_sum_face += face;
            if (face > 0.8) ++g_cnt_face_ok;

            // 实测倾角：PnP 原始解里 y 轴偏离竖直的角度（我们假设它是 armor_tilt_deg=15°）
            if (pose.tilt_deg > 0.0 && pose.tilt_deg < 60.0) {
                g_sum_tilt += pose.tilt_deg;
                ++g_cnt_tilt;
            }

            // 先用这次观测学一下"这块板自己的高度"，再喂滤波器 ——
            // 滤波更新会把垂直残差吸收进中心高度，之后再学就没有信号了（实测只能学到一半）。
            if (face >= cfg.model_face_min)
                LearnPlateHeight(m, k, p_F, cfg.model_h_alpha);
            ModelUpdate(m, p_F, az, k, face, cfg);
        }
        m.last_id = k;
        fed = true;
    }
    if (!m.init) return;
    if (m.last_id >= 0 && m.last_id < 8)
        m.plate_w[m.last_id] = large ? cfg.armor_large_w : cfg.armor_small_w;
    if (fed) ++m.updates;
    ++g_cnt_model;

    // ---- 3.2) 逐板运动学：同一块板的锚点 -> 当前观测，算 ω / 旋转半径 ----
    // 不在每一帧都用"上一帧"做差：慢速自旋时两帧只转 1°，弦长被 PnP 噪声淹没，
    // R 会解出 3~8 m 的荒唐值。做法是保留一个锚点，等累计转角 >= min_dtheta 再结算；
    // 结算后锚点才刷新。用户口径：
    //   ω = Δaz / Δt
    //   R = (弦长/2) / sin(Δaz/2)          （等腰三角形两边长）
    if (cfg.model_plate_kin_enable && m.last_id >= 0 && m.last_id < n) {
        const int kk = m.last_id;
        PlateKin& kin = m.kin[kk];
        const double dt = kin.valid ? (msg->header.stamp - kin.stamp).toSec() : 0.0;

        if (!kin.valid) {
            kin.valid = true;
            kin.p     = p_F;
            kin.az    = az;
            kin.stamp = msg->header.stamp;
        } else if (dt < cfg.model_plate_min_dt) {
            // 基线太短：不刷新锚点，等下一次
        } else if (dt > cfg.model_plate_max_dt) {
            // 隔太久：旧锚点不可信，重新起
            kin.p     = p_F;
            kin.az    = az;
            kin.stamp = msg->header.stamp;
        } else {
            const double dth  = WrapPi(az - kin.az);
            const double adth = std::fabs(dth);
            if (adth >= cfg.model_plate_min_dtheta) {
                const double omega = dth / dt;

                // 弦长取同一块板中心在水平面内的位移（用户定义，不扣 v）
                cv::Vec3d dp = p_F - kin.p;
                dp = dp - m.up * dp.dot(m.up);
                const double chord = Len(dp);

                double R = 0.0;
                if (chord > 0.005)
                    R = 0.5 * chord / std::sin(0.5 * adth);

                // 同一块板两帧位移不可能有 0.5 m 量级（除急机动），
                // 这种多半是板号换了/深度跳了；不拿它算 R，并重置锚点。
                const bool chord_ok = chord < 0.35;
                const bool r_ok = chord_ok && std::isfinite(R) && R > 0.05 && R < 0.60;
                const bool accept = std::isfinite(omega) &&
                                    std::fabs(omega - w_prev) <= cfg.model_plate_omega_gate;
                if (accept) {
                    PlateKinUpdate(m, kk, omega, r_ok ? R : 0.0, cfg);
                    m.plate_omega = omega;
                    m.plate_kin_k = kk;
                    if (r_ok) m.plate_radius = R;
                    ROS_INFO_THROTTLE(1.0,
                        "modeling: plate_kin k=%d w=%.1f deg/s R=%.3f m dt=%.3fs chord=%.3f",
                        kk, omega * 180.0 / CV_PI, R, dt, chord);
                }
                // 结算后刷新锚点；被 ω 门限拒绝时也刷新，避免一直卡在旧值
                kin.p     = p_F;
                kin.az    = az;
                kin.stamp = msg->header.stamp;
            }
            // 转角还不够大：保留旧锚点继续累计
        }
    }

    // 板高记忆：放在"喂给滤波器之前"学 —— 滤波更新会把残差吃掉，之后学就没信号了
    (void)0;
    m.last_armor_p     = p_F;
    m.last_armor_R     = R_F_armor;
    m.last_armor_k     = m.last_id;
    m.last_armor_stamp = msg->header.stamp;

    // ---- 3.5) PnP 板面左右倾角（图 2 的 L1-x 夹角）：低通后给四块板用 ----
    // 这个角不进 EKF 协方差：它主要影响“框的上边方向”，进状态会和 yaw 强耦合；
    // 低通足够稳，也避免 PnP 斜视时的 roll 抖动直接带歪 ω。
    {
        const double alpha = std::max(0.0, std::min(1.0, cfg.model_roll_alpha));
        const double rmax  = std::max(5.0, cfg.model_roll_max) * CV_PI / 180.0;
        if (alpha <= 1e-6) {
            m.roll = 0.0;
            m.roll_ok = false;
        } else if (!m.roll_ok) {
            m.roll = pose.roll;
            m.roll_ok = true;
        } else {
            m.roll = WrapPi(m.roll + alpha * WrapPi(pose.roll - m.roll));
        }
        m.roll = std::max(-rmax, std::min(rmax, m.roll));
    }

    // ---- 4) 出图/预测锚定到这次测量：位置用测出来的，速度/角速度用滤波的 ----
    // 不直接用滤波后的中心，是因为目标 2 m/s 机动时滤波位置会滞后 0.2~0.3 m，
    // 那个滞后会原封不动变成瞄准点的偏差（面板只有 0.12~0.235 m 宽）。
    const cv::Vec3d u_obs = m.e1 * std::cos(az) + m.e2 * std::sin(az);
    const double    R_now    = StateHalf(m.x, m.last_id);
    const cv::Vec3d C_anchor = p_F - u_obs * R_now - m.up * PlateHeight(m, m.last_id);
    const double    th_anchor = WrapPi(az - m.last_id * 2.0 * CV_PI / n);

    TargetModel am = m;                                 // 锚定副本：只用来建板出图
    am.x.at<double>(0) = C_anchor[0];
    am.x.at<double>(1) = C_anchor[1];
    am.x.at<double>(2) = C_anchor[2];
    am.x.at<double>(6) = th_anchor;

    vector<Plate> cur;
    BuildPlates(am, 0.0, cfg.armor_tilt_deg, cur);

    // 实测那块板：位置/姿态直接用 PnP 的（含图 2 的 L1-x 左右倾角），
    // 不再用"yaw + 固定 tilt"去重建它 —— 这是贴合度最直接的来源。
    if (m.last_id >= 0 && m.last_id < static_cast<int>(cur.size())) {
        cur[m.last_id].p = m.last_armor_p;
        cur[m.last_id].R = m.last_armor_R;
    }

    const cv::Vec3d cam_pos = T_F_C.t;                  // 相机原点在滤波系里的位置
    double t_hit = 0.0;
    int    hit = -1;
    vector<Plate> pred;
    const bool predicted = cfg.aim_predict &&
                           PredictHit(am, cam_pos, cfg, t_hit, hit, pred);

    // 预测的命中板如果就是刚才实测的那块，姿态用实测 PnP 姿态绕 up 转 ω·t_hit，
    // 这样框的上边方向会跟着真实装甲的左右倾角走，而不是重建的固定 tilt。
    if (predicted && hit >= 0 && hit == m.last_id && hit < static_cast<int>(pred.size())) {
        pred[hit].R = RotateAboutAxis(m.up, m.x.at<double>(7) * t_hit) * m.last_armor_R;
    }

    m.d      = Len(PlateCenterAt(am, m.last_id, 0.0) - cam_pos);
    m.omega  = m.x.at<double>(7);
    m.t_hit  = predicted ? t_hit : 0.0;
    if (predicted) ++g_cnt_hit;

    // ---- 5) marker（相机系，rviz 里和实测 armor_* 并排看） ----
    std_msgs::Header hdr = msg->header;
    hdr.frame_id = frame;
    visualization_msgs::MarkerArray arr;

    for (size_t i = 0; i < cur.size(); ++i) {
        const Plate pl = PlateToCam(cur[i], T_F_C);
        visualization_msgs::Marker mk = MakeMarker(hdr, "armor_now", static_cast<int>(i),
                                                   visualization_msgs::Marker::LINE_LIST,
                                                   (static_cast<int>(i) == m.last_id)
                                                       ? cv::Scalar(0, 220, 0) : cv::Scalar(160, 160, 0), 0.012);
        AddQuadMarker(mk, pl, w, h);
        arr.markers.push_back(mk);

        visualization_msgs::Marker tx = MakeMarker(hdr, "armor_now_text", static_cast<int>(i),
                                                   visualization_msgs::Marker::TEXT_VIEW_FACING,
                                                   cv::Scalar(0, 220, 0), 0.06);
        tx.pose.position.x = pl.p[0];
        tx.pose.position.y = pl.p[1];
        tx.pose.position.z = pl.p[2];
        tx.text = cv::format("now %d", static_cast<int>(i));
        arr.markers.push_back(tx);
    }

    for (size_t i = 0; i < pred.size(); ++i) {
        const Plate pl = PlateToCam(pred[i], T_F_C);
        visualization_msgs::Marker mk = MakeMarker(hdr, "armor_pred", static_cast<int>(i),
                                                   visualization_msgs::Marker::LINE_LIST,
                                                   (static_cast<int>(i) == hit)
                                                       ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 140, 255), 0.014);
        AddQuadMarker(mk, pl, w, h);
        arr.markers.push_back(mk);

        visualization_msgs::Marker tx = MakeMarker(hdr, "armor_pred_text", static_cast<int>(i),
                                                   visualization_msgs::Marker::TEXT_VIEW_FACING,
                                                   cv::Scalar(0, 140, 255), 0.06);
        tx.pose.position.x = pl.p[0];
        tx.pose.position.y = pl.p[1];
        tx.pose.position.z = pl.p[2];
        tx.text = (static_cast<int>(i) == hit) ? cv::format("HIT %d  t=%.3fs", static_cast<int>(i), t_hit)
                                               : cv::format("pred %d", static_cast<int>(i));
        arr.markers.push_back(tx);
    }

    // 车体矩形（图纸里的车身框）+ 竖直轴 + 中心球
    {
        const int base = kStateN * 2;            // 给上面那些 marker 留出 id 空间
        const cv::Vec3d C_world(m.x.at<double>(0), m.x.at<double>(1), m.x.at<double>(2));

        visualization_msgs::Marker box = MakeMarker(hdr, "model_frame", base,
                                                    visualization_msgs::Marker::LINE_LIST,
                                                    cv::Scalar(150, 150, 150), 0.006);
        double h_sum = 0.0;
        for (int k = 0; k < m.plate_num; ++k) h_sum += PlateHeight(m, k);
        cv::Vec3d bc[4];
        BodyBoxCorners(am, am.x, 0.0, m.plate_num > 0 ? h_sum / m.plate_num : 0.0, bc);
        for (int e = 0; e < 4; ++e) {
            const Plate pa = PlateToCam(PointPlate(bc[e]), T_F_C);
            const Plate pb = PlateToCam(PointPlate(bc[(e + 1) % 4]), T_F_C);
            geometry_msgs::Point g1, g2;
            g1.x = pa.p[0]; g1.y = pa.p[1]; g1.z = pa.p[2];
            g2.x = pb.p[0]; g2.y = pb.p[1]; g2.z = pb.p[2];
            box.points.push_back(g1);
            box.points.push_back(g2);
        }
        arr.markers.push_back(box);

        visualization_msgs::Marker axis = MakeMarker(hdr, "model_frame", base + 1,
                                                     visualization_msgs::Marker::LINE_LIST,
                                                     cv::Scalar(200, 120, 0), 0.006);
        const Plate lo = PlateToCam(PointPlate(C_world - m.up * 0.35), T_F_C);
        const Plate hi = PlateToCam(PointPlate(C_world + m.up * 0.35), T_F_C);
        geometry_msgs::Point a0, a1;
        a0.x = lo.p[0]; a0.y = lo.p[1]; a0.z = lo.p[2];
        a1.x = hi.p[0]; a1.y = hi.p[1]; a1.z = hi.p[2];
        axis.points.push_back(a0);
        axis.points.push_back(a1);
        arr.markers.push_back(axis);

        visualization_msgs::Marker center = MakeMarker(hdr, "model_frame", base + 2,
                                                       visualization_msgs::Marker::SPHERE,
                                                       cv::Scalar(0, 200, 200), 0.03);
        const Plate ctr = PlateToCam(PointPlate(C_world), T_F_C);
        center.pose.position.x = ctr.p[0];
        center.pose.position.y = ctr.p[1];
        center.pose.position.z = ctr.p[2];
        arr.markers.push_back(center);

        visualization_msgs::Marker info = MakeMarker(hdr, "model_info", base + 3,
                                                     visualization_msgs::Marker::TEXT_VIEW_FACING,
                                                     cv::Scalar(0, 255, 255), 0.07);
        info.pose.position.x = ctr.p[0];
        info.pose.position.y = ctr.p[1];
        info.pose.position.z = ctr.p[2] + 0.35;
        info.text = cv::format("d=%.2fm  w=%.0f deg/s  t=%.3fs  matched=%d  hit=%d",
                               m.d, m.omega * 180.0 / CV_PI, m.t_hit, m.last_id, hit);
        arr.markers.push_back(info);
    }

    // 8 根"模型认为应该在哪"的灯条：和实测的未配对灯条对照，一眼能看出关联对不对
    {
        visualization_msgs::Marker bm = MakeMarker(hdr, "bar_pred", 0,
                                                   visualization_msgs::Marker::LINE_LIST,
                                                   cv::Scalar(0, 90, 255), 0.006);
        for (int k = 0; k < m.plate_num; ++k) {
            for (int side = 0; side < 2; ++side) {
                cv::Vec3d c, yax;
                BarGeom(am, am.x, k, side, c, yax);
                const Plate t1 = PlateToCam(PointPlate(c + yax * (m.plate_h * 0.5)), T_F_C);
                const Plate t2 = PlateToCam(PointPlate(c - yax * (m.plate_h * 0.5)), T_F_C);
                geometry_msgs::Point p1, p2;
                p1.x = t1.p[0]; p1.y = t1.p[1]; p1.z = t1.p[2];
                p2.x = t2.p[0]; p2.y = t2.p[1]; p2.z = t2.p[2];
                bm.points.push_back(p1);
                bm.points.push_back(p2);
            }
        }
        arr.markers.push_back(bm);
    }

    if (pub_markers) pub_markers.publish(arr);

    // ---- 6) 存一份相机系的渲染数据，给 armor_predict 图用 ----
    {
        std::lock_guard<std::mutex> lock(g_render_mutex);
        g_render = RenderData();
        g_render.valid    = true;
        g_render.has_meas = true;
        for (int i = 0; i < 4; ++i) g_render.meas[i] = quad[i];
        g_render.large    = large;
        g_render.matched  = m.last_id;
        if (predicted && m.last_id < static_cast<int>(cur.size()) && hit >= 0) {
            g_render.has_lead  = true;
            g_render.lead_from = PlateToCam(cur[m.last_id], T_F_C).p;
            g_render.lead_to   = PlateToCam(pred[hit], T_F_C).p;
        }
        g_render.hit      = predicted ? hit : -1;
        g_render.d        = m.d;
        g_render.omega    = m.omega;
        g_render.t_hit    = predicted ? t_hit : 0.0;
        g_render.plate_omega  = m.plate_omega;
        g_render.plate_radius = m.plate_radius;
        g_render.plate_kin_k  = m.plate_kin_k;
        for (size_t i = 0; i < cur.size(); ++i) {
            const Plate pl = PlateToCam(cur[i], T_F_C);
            g_render.cur_p.push_back(pl.p);
            g_render.cur_R.push_back(pl.R);
            g_render.cur_w.push_back(pl.w);
        }
        for (size_t i = 0; i < pred.size(); ++i) {
            const Plate pl = PlateToCam(pred[i], T_F_C);
            g_render.pred_p.push_back(pl.p);
            g_render.pred_R.push_back(pl.R);
            g_render.pred_w.push_back(pl.w);
        }

        // ---- 车体中心 + 每块板的可见性（见实遮虚）----
        const cv::Vec3d C_now(am.x.at<double>(0), am.x.at<double>(1), am.x.at<double>(2));
        const cv::Vec3d V_now(am.x.at<double>(3), am.x.at<double>(4), am.x.at<double>(5));
        const cv::Vec3d C_pred = C_now + V_now * (predicted ? t_hit : 0.0);
        const double    R_now2 = 0.5 * (am.x.at<double>(kHalfA) + am.x.at<double>(kHalfB));

        g_render.has_center    = true;
        g_render.center_cam    = T_F_C.R.t() * (C_now - T_F_C.t);
        g_render.center_pred_cam = T_F_C.R.t() * (C_pred - T_F_C.t);

        // 车体矩形（按图纸的矩形车体）：当前 & t_hit；边的可见性沿用对应板的 vis
        double h_sum = 0.0;
        for (int k = 0; k < m.plate_num; ++k) h_sum += PlateHeight(m, k);
        const double h_mid = m.plate_num > 0 ? h_sum / m.plate_num : 0.0;

        cv::Vec3d box[4];
        BodyBoxCorners(am, am.x, 0.0, h_mid, box);
        g_render.body_p.clear();
        for (int i = 0; i < 4; ++i) g_render.body_p.push_back(T_F_C.R.t() * (box[i] - T_F_C.t));

        // t_hit 时刻的车体矩形（armor_view 里板是预测的，框也要跟着预测才对得上）
        cv::Vec3d box_p[4];
        BodyBoxCorners(am, am.x, predicted ? t_hit : 0.0, h_mid, box_p);
        g_render.body_pred_p.clear();
        for (int i = 0; i < 4; ++i)
            g_render.body_pred_p.push_back(T_F_C.R.t() * (box_p[i] - T_F_C.t));
        g_render.body_vis.clear();
        for (int i = 0; i < m.plate_num && i < 4; ++i)
            g_render.body_vis.push_back((i < (int)g_render.cur_vis.size()) ? g_render.cur_vis[i] : 1);
        while (g_render.body_vis.size() < 4) g_render.body_vis.push_back(1);

        g_render.cur_vis.clear();
        for (size_t i = 0; i < cur.size(); ++i)
            g_render.cur_vis.push_back(
                PlateVisibleFrom(cur[i].p, cam_pos, C_now, m.up, R_now2) ? 1 : 0);
        g_render.pred_vis.clear();
        for (size_t i = 0; i < pred.size(); ++i)
            g_render.pred_vis.push_back(
                PlateVisibleFrom(pred[i].p, cam_pos, C_pred, m.up, R_now2) ? 1 : 0);
    }
}

