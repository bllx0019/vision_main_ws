// solution
// 输入: ArmorDetection + camera_info
// 流程: 四角 -> PnP -> 装甲板位姿 -> 8D EKF -> 命中点预测 -> /ft 话题 + TF
// 调试: /hk_camera/image_pre_debug
// 不打印日志, 状态都画在图上

#include<algorithm>
#include<cmath>
#include<mutex>
#include<string>
#include<vector>

#include<ros/ros.h>
#include<nodelet/nodelet.h>
#include<pluginlib/class_list_macros.h>
#include<boost/shared_ptr.hpp>
#include<detection_node/ArmorDetection.h>
#include<detection_node/FtDetection.h>
#include<detection_node/FtTrack.h>
#include<detection_node/FtTarget.h>
#include<detection_node/detectionConfig.h>
#include<dynamic_reconfigure/server.h>
#include<sensor_msgs/CameraInfo.h>
#include<sensor_msgs/CompressedImage.h>
#include<sensor_msgs/Image.h>
#include<sensor_msgs/image_encodings.h>
#include<cv_bridge/cv_bridge.h>
#include<tf2/LinearMath/Matrix3x3.h>
#include<tf2/LinearMath/Quaternion.h>
#include<tf2/exceptions.h>
#include<tf2_ros/buffer.h>
#include<tf2_ros/transform_listener.h>
#include<tf2_ros/transform_broadcaster.h>
#include<geometry_msgs/TransformStamped.h>
#include<visualization_msgs/Marker.h>
#include<opencv2/opencv.hpp>

using namespace std;

static const char* kDetectionTopic = "/detection_node/armor_detection";
static const char* kCameraInfoTopic = "/hk_camera/camera_info";
static const char* kImageTopic = "/hk_camera/image_raw/compressed";
static const char* kDebugTopic = "/hk_camera/image_pre_debug";
static const char* kFtDebugTopic = "/ft/debug/image";
static const char* kFtDetectionTopic = "/ft/detection";
static const char* kFtTrackTopic = "/ft/track";
static const char* kFtTargetTopic = "/ft/target";
static const char* kFtMarkerTopic = "/ft/debug/marker";
static const char* kNodeName = "solution";
static const char* kBaseFrame = "base_link";

// 消息里的一根灯条
// 只留 PnP 需要的上下端点
struct BarObs {
    cv::Point2f top;     // 上端点, 像素
    cv::Point2f bottom;  // 下端点
    float length = 0.0f; // 灯条长度, 像素
};

// 消息里的一块装甲板
// left/right 是灯条数组下标
struct ArmorObs {
    int id = -1;         // 检测器给的帧内 id
    bool large = false;  // 检测器判的大板
    int left = -1;  // 左灯条下标
    int right = -1;  // 右灯条下标
};

// 一帧检测的中间表示
// 回调里先拷贝到队列, 再交给预测线程
struct DetectionFrame {
    std_msgs::Header header;  // 原始时间戳/坐标系
    ros::Time received;       // 本地接收时间
    vector<BarObs> bars;  // 灯条观测
    vector<ArmorObs> armors;  // 装甲板观测
    bool valid = false;  // 本帧是否有效
};

// 预测开关和滤波基本参数
// 掉线超时/重置距离/重置角度都在这
static bool g_predict_enable = true;  // 预测总开关
static bool g_ekf_enable = true;  // EKF 开关
static string g_ekf_frame;  // 滤波坐标系, 空则自动找
static double g_ekf_armor_radius = 0.15;  // 初始半径, 轨迹会自己修正
static double g_ekf_timeout = 0.50;  // 丢轨迹超时, 秒
static double g_ekf_reset_dist = 1.00;  // 新轨迹距离门限
static double g_ekf_reset_angle = 60.0;  // 新轨迹角度门限, 度

// 物理参数
// 子弹速度/板尺寸/PnP 距离和重投影门限
static double g_bullet_speed = 20.0;  // 弹速, m/s
static double g_armor_h = 0.058;  // 板高, 米
static double g_armor_small_w = 0.120;  // 小板宽, 米
static double g_armor_large_w = 0.235;  // 大板宽, 米
static double g_armor_tilt = 15.0;  // 装甲板 tilt, 度
static double g_pnp_max_reproj = 2.0;  // PnP 重投影门限, 像素
static double g_pnp_min_dist = 0.30;  // PnP 最近距离, 米
static double g_pnp_max_dist = 8.00;  // PnP 最远距离, 米
static bool g_pnp_auto_size = true;  // 自动选大小板

// 数据关联门限
// 距离/角度/更新距离/换板比例
static double g_track_dist = 0.60;  // 关联距离门限, 米
static double g_track_angle = 110.0;  // 关联角度门限, 度
static int g_hold_frames = 10;  // 纯预测保留帧数
static double g_update_dist = 0.30;  // 位置更新门限, 米
static double g_switch_ratio = 1.2;  // 换板比例

// EKF 噪声
// meas/yaw 是观测噪声, accel/yaw_accel 是过程噪声
// latency 是相机到发弹的固定延迟
static double g_predict_meas_noise = 0.12;  // 位置观测噪声
static double g_predict_yaw_noise = 0.12;  // 角度观测噪声
static double g_predict_accel_noise = 0.60;  // 加速度过程噪声
static double g_predict_yaw_accel_noise = 1.20;  // 角加速度过程噪声
static double g_predict_max_speed = 4.00;  // 速度上限, m/s
static double g_predict_latency   = 0.04;  // 固定延迟, 秒

// 角度更新门限
// 超过就不信这一帧的角度
static double g_theta_gate = 25.0 * CV_PI / 180.0;  // 角度更新门限, 弧度

// 命中点预测
// 关掉就只发当前位置
static bool g_aim_predict = true;  // 命中点预测开关
static double g_aim_max_flight = 0.50;  // 最大飞行时间, 秒
static bool g_ballistic_enable = false;  // 弹道下坠开关
static double g_ballistic_g = 9.81;  // 重力加速度

// 调试和发布
// 调试图限频, /ft 话题可整体关
static bool g_pre_debug_enable = true;  // 调试图开关
static double g_pre_debug_fps = 30.0;  // 调试图限频
static string g_image_topic = kImageTopic;  // 输入图话题
static ros::Time g_last_debug_stamp;  // 上次调试图时间
static ros::Publisher g_pub_debug;
static ros::Publisher g_pub_ft_debug;
static ros::Publisher g_pub_ft_detection;
static ros::Publisher g_pub_ft_track;
static ros::Publisher g_pub_ft_target;
static ros::Publisher g_pub_ft_marker;
static bool g_publish_ft = true;  // /ft 发布开关
static bool g_use_blue = false;  // true 蓝色, false 红色
static int g_ft_lock_id = -1;  // 当前锁定的轨迹 id
static double g_min_fps = 0.0;  // 最小 fps
static double g_max_fps = 0.0;  // 最大 fps
static int g_fps_warmup = 10;  // fps 热身帧数

// 相机内参缓存
// camera_info 到达前不能做 PnP
static double g_cam_focal_px = 0.0;  // 焦距, 像素
static bool g_have_cam = false;  // camera_info 是否到了
static cv::Mat g_cam_K;
static cv::Mat g_cam_D;
static string g_cam_frame = "camera_optical_frame";  // 默认相机 frame
static tf2_ros::Buffer* g_tf_buffer = nullptr;
static tf2_ros::TransformBroadcaster* g_tf_broadcaster = nullptr;
// armor_pred_<slot> 的槽位
// 不直接用 track id, 避免 TF 名字乱跳
static const int kTfSlots = 8;  // 预测 TF 槽位数
static bool g_tf_slot_used[kTfSlots] = {false};

// EKF 维度
// 8 维状态, 4 维观测: p(3) + theta
static const int kStateN = 8;  // 状态维数
static const int kMeasN = 4;  // 观测维数

// PnP 结果
// 相机系下的平移和旋转, 以及重投影误差
struct ArmorPose3D {
    bool valid = false;
    cv::Vec3d tvec;       // 装甲板中心, 相机系
    cv::Matx33d R;        // 装甲板坐标系到相机系
    double reproj = 0.0;  // 平均重投影误差, 像素
    double roll = 0.0;    // 绕装甲板法线的滚转
};

// 一块检测板转成 3D 观测量
// 同时保留像素四角, 后面重投影和调试图要用
struct ArmorObs3D {
    int armor_index = -1;  // 对应检测消息里的 armors 下标
    bool large = false;    // 最终选中的大小
    double w = 0.0;        // 选中的板宽, 米
    double h = 0.0;        // 板高, 米
    ArmorPose3D pose_cam;  // 相机系 PnP
    cv::Point2f quad[4];   // 左上/右上/右下/左下
    cv::Vec3d p_F;         // 滤波系下的位置
    cv::Matx33d R_F;       // 滤波系下姿态
    double theta = 0.0;    // 装甲板法线方位角
    double d_tri = 0.0;    // 灯条长度三角测距, 只用来选大小
};

// 一条装甲板轨迹
// 8D 状态: p(3) v(3) theta omega
// 位置是装甲板中心, 不是车中心
struct ArmorTrack3D {
    int id = -1;            // 轨迹 id, 掉线后不复用
    bool init = false;      // EKF 是否已初始化
    bool large = false;  // 是否大板
    string frame;           // 滤波坐标系
    cv::Vec3d up;           // 世界 up 在滤波系下的方向
    cv::Vec3d e1;           // 水平基向量 1
    cv::Vec3d e2;           // 水平基向量 2
    cv::Mat x;              // 8x1 状态
    cv::Mat P;              // 8x8 协方差
    ros::Time stamp;        // 上次预测/更新的时间
    ros::Time last_seen;    // 最后一次有观测的时间
    int updates = 0;        // 累计观测次数
    int missed = 0;         // 连续丢帧数
    double w = 0.0;         // 板宽, 米
    double h = 0.0;         // 板高, 米
    int tf_slot = -1;       // armor_pred_<slot> 占用的槽位
    bool tf_published = false;

    // 最近两帧 PnP 的短时运动
    // EKF 的 v 在换板/丢帧后可能还是旧方向
    bool obs_prev_valid = false;
    cv::Vec3d obs_prev_p;
    double obs_prev_theta = 0.0;
    ros::Time obs_prev_stamp;
    bool meas_motion_valid = false;
    cv::Vec3d v_meas;
    double omega_meas = 0.0;

    // 当前帧观测缓存
    int det_index = -1;
    bool has_meas = false;
    cv::Vec3d p_meas_F;
    cv::Matx33d R_meas_F;
    cv::Vec3d p_meas_cam;
    cv::Matx33d R_meas_cam;
    cv::Point2f quad_meas[4];
    double reproj = 0.0;  // 重投影误差, 像素
    double distance = 0.0;  // 距离, 米
    double t_hit = 0.0;  // 预测飞行时间, 秒

    // 预测缓存, 给 /ft 和画图
    bool pred_valid = false;  // 是否有预测
    cv::Vec3d p_pred_cam;  // 命中时刻位置, 相机系
    cv::Matx33d R_pred_cam;  // 命中时刻姿态
    cv::Point2f quad_pred[4];
};

// 一帧里给外部看的一块板
// 同时装当前观测和预测, 调试图/FT 都从这里取
struct ArmorPrediction {
    int armor_index = -1;  // 检测消息里的板下标
    int track_id = -1;  // 轨迹 id
    bool held = false;       // true 表示本帧没观测, 纯预测
    int missed = 0;  // 连续丢帧数
    bool large = false;  // 是否大板
    double w = 0.0;  // 板宽, 米
    double h = 0.0;  // 板高, 米
    bool pnp_valid = false;  // PnP 是否有效
    bool pred_valid = false;  // 是否有预测
    bool rot_valid = false;  // 旋转中心是否有效
    cv::Point2f rot_px;      // 旋转中心投影
    cv::Vec3d p_cam;         // 当前观测位置, 相机系
    cv::Matx33d R_cam;       // 当前观测姿态
    cv::Point2f quad[4];     // 当前观测四角
    cv::Vec3d p_pred_cam;    // 命中时刻预测位置
    cv::Matx33d R_pred_cam;  // 命中时刻姿态
    cv::Point2f pred_quad[4];  // 预测四角
    double reproj = 0.0;  // 重投影误差, 像素
    double distance = 0.0;  // 距离, 米
    double t_hit = 0.0;      // 预测飞行时间, 秒
    double omega = 0.0;      // rad/s
    double radius = 0.0;     // 旋转半径
    double pred_distance = 0.0;  // 预测距离, 米
    cv::Vec3d v;             // 相机系速度
    int updates = 0;  // 累计更新次数
};

// 一帧完整预测结果
// 也是调试 HUD 的数据源
struct PredictionFrame {
    bool valid = false;  // 本帧是否有效
    bool camera_ok = false;  // 相机内参是否可用
    bool tf_ok = false;  // TF 是否可用
    bool enabled = false;  // 预测是否启用
    string filter_frame;  // 滤波坐标系
    string status;           // ok/hold/no armor/pnp failed...
    std_msgs::Header header;  // 原始消息头
    ros::Time stamp;  // 本帧时间
    int frame = 0;  // 帧号
    size_t tracks = 0;  // 轨迹总数
    int pnp_ok = 0;  // PnP 成功数
    int pnp_fail = 0;  // PnP 失败数
    int assoc = 0;           // 关联上的观测数
    int new_tracks = 0;  // 新建轨迹数
    int resets = 0;  // 重置次数
    int switches = 0;  // 换板次数
    int yaw_skips = 0;       // 角度门限跳过的更新
    int tf_count = 0;  // 发出去的预测 TF 数
    int misses = 0;          // 纯预测的板数
    int dropped = 0;         // 本帧删掉的轨迹数
    vector<ArmorPrediction> armors;  // 装甲板观测
};

// 轨迹表
// 图像线程只读 g_prediction, 预测只在 DetectionCallback 里改 g_tracks
static vector<ArmorTrack3D> g_tracks;
static string g_track_frame;
static int g_track_seq = 0;
static int g_pred_frame = 0;
static mutex g_pred_mutex;
static PredictionFrame g_prediction;

// 帧率统计
// 前几帧热身, 之后维护 min/max
static double fps_statistics(double t) {
    const double fps = (t > 1e-9) ? (1.0 / t) : 0.0;
    if (g_fps_warmup > 0) {
        --g_fps_warmup;
    } else if (fps > 0.0) {
        g_min_fps = (g_min_fps <= 0.0 || fps < g_min_fps) ? fps : g_min_fps;
        g_max_fps = std::max(g_max_fps, fps);
    }
    return fps;
}

// 三维长度
static double Len3(const cv::Vec3d& v) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// 归一化
// 零向量返回零, 不抛异常
static cv::Vec3d Unit3(const cv::Vec3d& v) {
    const double n = Len3(v);
    if (n < 1e-9) return cv::Vec3d(0.0, 0.0, 0.0);
    return cv::Vec3d(v[0] / n, v[1] / n, v[2] / n);
}

// 角度折到 (-pi, pi]
static double WrapPi3(double a) {
    while (a > CV_PI) a -= 2.0 * CV_PI;
    while (a <= -CV_PI) a += 2.0 * CV_PI;
    return a;
}

// 罗德里格斯旋转
// 绕单位轴转 angle
static cv::Matx33d RotateAboutAxis3(const cv::Vec3d& axis, double angle) {
    const cv::Vec3d a = Unit3(axis);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const double t = 1.0 - c;
    return cv::Matx33d(t * a[0] * a[0] + c, t * a[0] * a[1] - s * a[2], t * a[0] * a[2] + s * a[1],
                       t * a[0] * a[1] + s * a[2], t * a[1] * a[1] + c, t * a[1] * a[2] - s * a[0],
                       t * a[0] * a[2] - s * a[1], t * a[1] * a[2] + s * a[0], t * a[2] * a[2] + c);
}

// 由 up 构造水平正交基
// e1 尽量接近全局 x, e2 = up x e1
static void HorizontalBasis3(const cv::Vec3d& up_in, cv::Vec3d& e1, cv::Vec3d& e2) {
    const cv::Vec3d up = Unit3(up_in);
    cv::Vec3d ex(1.0, 0.0, 0.0);
    if (std::fabs(ex.dot(up)) > 0.95) ex = cv::Vec3d(0.0, 1.0, 0.0);
    e1 = Unit3(ex - up * ex.dot(up));
    e2 = up.cross(e1);
}

struct TfPose {
    cv::Matx33d R;
    cv::Vec3d t;
    TfPose() : R(cv::Matx33d::eye()), t(0.0, 0.0, 0.0) {}
};

// 查 TF
// 先按时间戳查, 失败再取最新
static bool LookupTf3(const string& parent, const string& child,
                      const ros::Time& stamp, TfPose& out) {
    out = TfPose();
    if (g_tf_buffer == nullptr || parent.empty() || child.empty()) return false;
    if (parent == child) return true;

    geometry_msgs::TransformStamped ts;
    try {
        try {
            ts = g_tf_buffer->lookupTransform(parent, child, stamp, ros::Duration(0.0));
        } catch (const tf2::TransformException&) {
            ts = g_tf_buffer->lookupTransform(parent, child, ros::Time(0), ros::Duration(0.0));
        }
    } catch (const tf2::TransformException&) {
        return false;
    }

    const geometry_msgs::Quaternion& q = ts.transform.rotation;
    const tf2::Matrix3x3 m(tf2::Quaternion(q.x, q.y, q.z, q.w));
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) out.R(r, c) = m.getRow(r)[c];
    out.t = cv::Vec3d(ts.transform.translation.x,
                      ts.transform.translation.y,
                      ts.transform.translation.z);
    return true;
}

// 相机系下的 up
// 用 base_link 的 z 轴当世界 up
static bool LookupUp3(const string& cam_frame, const ros::Time& stamp, cv::Vec3d& up) {
    TfPose T;
    if (!LookupTf3(cam_frame, kBaseFrame, stamp, T)) return false;
    const cv::Vec3d z = T.R * cv::Vec3d(0.0, 0.0, 1.0);
    if (Len3(z) < 1e-6) return false;
    up = Unit3(z);
    return true;
}

// 任意坐标系下的 up
// 查不到就退化到相机系 -y
static cv::Vec3d UpInFrame3(const string& frame, const string& cam_frame,
                            const ros::Time& stamp) {
    if (frame == cam_frame) {
        cv::Vec3d up(0.0, -1.0, 0.0);
        LookupUp3(frame, stamp, up);
        return Unit3(up);
    }
    TfPose T;
    if (LookupTf3(frame, kBaseFrame, stamp, T)) {
        const cv::Vec3d z = T.R * cv::Vec3d(0.0, 0.0, 1.0);
        if (Len3(z) > 1e-6) return Unit3(z);
    }
    return cv::Vec3d(0.0, 0.0, 1.0);
}

// 选滤波坐标系
// 优先用参数指定, 再试 odom/base_link, 最后退回相机系
static bool ResolveFilterLink3(const string& want, const ros::Time& stamp,
                               const string& cam_frame, string& frame, TfPose& T_F_C) {
    T_F_C = TfPose();
    if (!want.empty() && LookupTf3(want, cam_frame, stamp, T_F_C)) {
        frame = want;
        return true;
    }
    const char* cand[2] = {"odom", "base_link"};
    for (int i = 0; i < 2; ++i) {
        const string f = cand[i];
        if (f == cam_frame) {
            frame = f;
            T_F_C = TfPose();
            return true;
        }
        TfPose T;
        if (LookupTf3(f, cam_frame, stamp, T)) {
            T_F_C = T;
            frame = f;
            return true;
        }
    }
    frame = cam_frame;
    return false;
}

// 单块板 PnP
// IPPE 出多解, 先挑法线朝向相机的解
// 再用 up 把法线拉到水平, 叠 tilt, 算 roll
static ArmorPose3D SolveArmorPose3D(const vector<cv::Point2f>& quad,
                                    const vector<cv::Point3f>& obj,
                                    const cv::Mat& K, const cv::Mat& D,
                                    const cv::Vec3d& up_cam, double tilt_deg) {
    ArmorPose3D out;
    if (quad.size() != 4 || obj.size() != 4 || K.empty()) return out;

    vector<cv::Mat> rvecs, tvecs;
    int n = 0;
    try {
        n = cv::solvePnPGeneric(obj, quad, K, D, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    } catch (const cv::Exception&) {
        return out;
    }
    if (n <= 0) return out;

    double best_score = 0.0;
    int best = -1;
    for (int i = 0; i < n; ++i) {
        vector<cv::Point2f> proj;
        cv::projectPoints(obj, rvecs[i], tvecs[i], K, D, proj);

        double err = 0.0;
        for (size_t k = 0; k < quad.size(); ++k) err += cv::norm(quad[k] - proj[k]);
        err /= static_cast<double>(quad.size());

        cv::Mat Rm;
        cv::Matx33d R;
        cv::Rodrigues(rvecs[i], Rm);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) R(r, c) = Rm.at<double>(r, c);

        const cv::Vec3d t(tvecs[i].at<double>(0),
                          tvecs[i].at<double>(1),
                          tvecs[i].at<double>(2));
        const cv::Vec3d nz = R * cv::Vec3d(0.0, 0.0, 1.0);
        const bool front = (-nz).dot(t) > 0.0;
        const double score = front ? err : err + 1e6;
        if (best < 0 || score < best_score) {
            best = i;
            best_score = score;
            out.reproj = err;
            out.tvec = t;
            out.R = R;
        }
    }
    if (best < 0 || out.tvec[2] <= 0.0) return out;
    const cv::Matx33d R_raw = out.R;

    cv::Vec3d up = up_cam;
    if (Len3(up) < 1e-6) up = cv::Vec3d(0.0, -1.0, 0.0);
    else up = Unit3(up);

    const cv::Vec3d n_raw = out.R * cv::Vec3d(0.0, 0.0, 1.0);
    const cv::Vec3d n_h = n_raw - up * n_raw.dot(up);
    const double nh = Len3(n_h);
    if (nh < 0.2) return out;

    const cv::Vec3d z0 = n_h / nh;
    const cv::Vec3d x0 = up.cross(z0);
    const double th = tilt_deg * CV_PI / 180.0;
    const cv::Vec3d y = up * std::cos(th) - z0 * std::sin(th);
    const cv::Vec3d z_obj = up * std::sin(th) + z0 * std::cos(th);
    const cv::Vec3d x_obj = x0;

    {
        const cv::Vec3d xr = R_raw * cv::Vec3d(1.0, 0.0, 0.0);
        cv::Vec3d xp = xr - z_obj * xr.dot(z_obj);
        if (Len3(xp) > 1e-6) {
            xp = Unit3(xp);
            out.roll = WrapPi3(std::atan2(xp.dot(z_obj.cross(x_obj)), xp.dot(x_obj)));
        }
    }

    cv::Matx33d R_obj;
    for (int i = 0; i < 3; ++i) {
        R_obj(i, 0) = x_obj[i];
        R_obj(i, 1) = y[i];
        R_obj(i, 2) = z_obj[i];
    }
    if (std::fabs(out.roll) > 1e-6)
        R_obj = RotateAboutAxis3(z_obj, out.roll) * R_obj;

    out.R = R_obj;
    out.valid = true;
    return out;
}

// 把板四角投到像素
// 画预测框和算重投影都用
static void ProjectArmorQuad(const cv::Matx33d& R_cam, const cv::Vec3d& t_cam,
                             double w, double h, const cv::Mat& K, const cv::Mat& D,
                             cv::Point2f out[4]) {
    for (int i = 0; i < 4; ++i) out[i] = cv::Point2f(0.0f, 0.0f);
    if (K.empty() || w <= 0.0 || h <= 0.0) return;

    const float hw = static_cast<float>(w * 0.5);
    const float hh = static_cast<float>(h * 0.5);
    const vector<cv::Point3f> obj = {
        cv::Point3f(-hw, hh, 0.f), cv::Point3f( hw, hh, 0.f),
        cv::Point3f( hw, -hh, 0.f), cv::Point3f(-hw, -hh, 0.f)};

    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(R_cam), rvec);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << t_cam[0], t_cam[1], t_cam[2]);
    vector<cv::Point2f> proj;
    try {
        cv::projectPoints(obj, rvec, tvec, K, D, proj);
    } catch (const cv::Exception&) {
        return;
    }
    for (int i = 0; i < 4 && i < static_cast<int>(proj.size()); ++i) out[i] = proj[i];
}

// 单点投影
// 点在相机后面直接失败
static bool ProjectPoint(const cv::Vec3d& p_cam, const cv::Mat& K, const cv::Mat& D,
                         cv::Point2f& uv) {
    if (K.empty() || p_cam[2] <= 0.05) return false;
    vector<cv::Point3f> obj = {cv::Point3f(0.f, 0.f, 0.f)};
    cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << p_cam[0], p_cam[1], p_cam[2]);
    vector<cv::Point2f> proj;
    try {
        cv::projectPoints(obj, rvec, tvec, K, D, proj);
    } catch (const cv::Exception&) {
        return false;
    }
    if (proj.size() != 1) return false;
    uv = proj[0];
    return true;
}

// 发 armor_pred_<slot>
// z 是板法线, x 是板面内方向, y = z x x
static bool PublishPredictedTf(int slot, const string& parent, const ros::Time& stamp,
                               const cv::Vec3d& p, const cv::Vec3d& x_in,
                               const cv::Vec3d& z_in) {
    if (g_tf_broadcaster == nullptr || parent.empty() || slot < 0) return false;

    const cv::Vec3d z = Unit3(z_in);
    cv::Vec3d x = x_in - z * x_in.dot(z);
    if (Len3(x) < 1e-6 || Len3(z) < 0.5) return false;
    x = Unit3(x);
    const cv::Vec3d y = z.cross(x);

    tf2::Matrix3x3 m(x[0], y[0], z[0],
                     x[1], y[1], z[1],
                     x[2], y[2], z[2]);
    tf2::Quaternion q;
    m.getRotation(q);
    q.normalize();

    geometry_msgs::TransformStamped ts;
    ts.header.stamp = stamp;
    ts.header.frame_id = parent;
    ts.child_frame_id = "armor_pred_" + std::to_string(slot);
    ts.transform.translation.x = p[0];
    ts.transform.translation.y = p[1];
    ts.transform.translation.z = p[2];
    ts.transform.rotation.x = q.x();
    ts.transform.rotation.y = q.y();
    ts.transform.rotation.z = q.z();
    ts.transform.rotation.w = q.w();
    g_tf_broadcaster->sendTransform(ts);
    return true;
}

// 旋转矩阵转 ROS 四元数
static geometry_msgs::Quaternion QuatFromR(const cv::Matx33d& R) {
    tf2::Matrix3x3 m(R(0, 0), R(0, 1), R(0, 2),
                     R(1, 0), R(1, 1), R(1, 2),
                     R(2, 0), R(2, 1), R(2, 2));
    tf2::Quaternion q;
    m.getRotation(q);
    q.normalize();
    geometry_msgs::Quaternion out;
    out.x = q.x();
    out.y = q.y();
    out.z = q.z();
    out.w = q.w();
    return out;
}

// /ft 用的 armor_<id>
// 只在 publish_ft 打开时发
static void PublishArmorTf(const string& parent, const ros::Time& stamp, int id,
                           const cv::Vec3d& p, const cv::Matx33d& R) {
    if (!g_publish_ft || g_tf_broadcaster == nullptr || parent.empty() || id < 0)
        return;
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]))
        return;

    geometry_msgs::TransformStamped ts;
    ts.header.stamp = stamp;
    ts.header.frame_id = parent;
    ts.child_frame_id = "armor_" + std::to_string(id);
    ts.transform.translation.x = p[0];
    ts.transform.translation.y = p[1];
    ts.transform.translation.z = p[2];
    ts.transform.rotation = QuatFromR(R);
    g_tf_broadcaster->sendTransform(ts);
}

// 选一个 TF 里真实存在的相机帧
// camera_info 可能给 hk_camera_ca 这种不在 TF 里的名字
static string FtCameraFrame(const string& requested) {
    // 有些 bag 的 camera_info 给 hk_camera_ca 这种名字
    // 它在 /tf 里不存在, 直接拿去做 TF 会失败
    // 消息frame照旧, TF 先要一个真实存在的 frame
    // 指定 frame 不在 TF 里时才退到 optical/link 名
    if (!g_tf_buffer || requested.empty()) return requested;
    const string all = g_tf_buffer->allFramesAsString();
    const string want = "Frame " + requested + " exists";
    if (all.empty() || all.find(want) != string::npos) return requested;

    const char* cand[] = {"camera_optical_frame", "camera_link",
                          "camera2_optical_frame"};
    for (size_t i = 0; i < sizeof(cand) / sizeof(cand[0]); ++i) {
        const string f = string("Frame ") + cand[i] + " exists";
        if (all.find(f) != string::npos) return string(cand[i]);
    }
    return requested;
}

// 填 /ft/detection
// 每块 PnP 有效的板发一个 FtArmor, 同时发 armor_<id> TF
static void PublishFtDetection(const vector<ArmorObs3D>& obs,
                               const string& cam_frame, const ros::Time& stamp) {
    if (!g_publish_ft) return;

    const string frame = FtCameraFrame(cam_frame);
    detection_node::FtDetection out;
    out.header.stamp = stamp;
    out.header.frame_id = frame;
    for (size_t i = 0; i < obs.size(); ++i) {
        const ArmorObs3D& o = obs[i];
        if (!o.pose_cam.valid) continue;
        const cv::Vec3d& p = o.pose_cam.tvec;
        if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]))
            continue;

        detection_node::FtArmor a;
        a.id = static_cast<uint32_t>(i);
        a.is_red = !g_use_blue;
        a.is_large_armor = o.large;
        a.pose.position.x = p[0];
        a.pose.position.y = p[1];
        a.pose.position.z = p[2];
        a.pose.orientation = QuatFromR(o.pose_cam.R);
        out.detections.push_back(a);

        // /ft 用 camera -> armor_<id>
        // armor_pred_<slot> 继续给 EKF 预测
        PublishArmorTf(frame, stamp, static_cast<int>(i), p, o.pose_cam.R);
    }
    g_pub_ft_detection.publish(out);
}

// 找一个空预测 TF 槽
static int AllocTfSlot() {
    for (int i = 0; i < kTfSlots; ++i) {
        if (!g_tf_slot_used[i]) {
            g_tf_slot_used[i] = true;
            return i;
        }
    }
    return -1;
}

// 释放槽
static void FreeTfSlot(int slot) {
    if (slot >= 0 && slot < kTfSlots) g_tf_slot_used[slot] = false;
}

// 把预测 TF 挂到 armor_pred_lost
// RViz 里立刻消失
static void HidePredictedTf(int slot, const ros::Time& stamp) {
    if (g_tf_broadcaster == nullptr || slot < 0 || slot >= kTfSlots) return;
    geometry_msgs::TransformStamped ts;
    ts.header.stamp = stamp;
    ts.header.frame_id = "armor_pred_lost";
    ts.child_frame_id = "armor_pred_" + std::to_string(slot);
    ts.transform.rotation.w = 1.0;
    g_tf_broadcaster->sendTransform(ts);
}

// 清空所有轨迹
// 先收 TF 再清数组
static void ClearTracks(const ros::Time& stamp) {
    for (size_t i = 0; i < g_tracks.size(); ++i) {
        ArmorTrack3D& t = g_tracks[i];
        if (t.tf_published) HidePredictedTf(t.tf_slot, stamp);
        FreeTfSlot(t.tf_slot);
    }
    g_tracks.clear();
}

// 新轨迹/重置
// 位置和角度重置, 可选保留速度和角速度
static void TrackReset(ArmorTrack3D& s, const cv::Vec3d& p, double theta,
                       const ros::Time& stamp, bool keep_motion, bool keep_velocity = true) {
    double vx = 0.0, vy = 0.0, vz = 0.0, omega = 0.0;
    if (keep_motion && s.init && !s.x.empty()) {
        omega = s.x.at<double>(7);
        if (keep_velocity) {
            vx = s.x.at<double>(3);
            vy = s.x.at<double>(4);
            vz = s.x.at<double>(5);
        }
    }

    s.x = cv::Mat::zeros(kStateN, 1, CV_64F);
    s.x.at<double>(0) = p[0];
    s.x.at<double>(1) = p[1];
    s.x.at<double>(2) = p[2];
    s.x.at<double>(3) = vx;
    s.x.at<double>(4) = vy;
    s.x.at<double>(5) = vz;
    s.x.at<double>(6) = WrapPi3(theta);
    s.x.at<double>(7) = omega;

    const double sp = std::max(1e-3, g_predict_meas_noise);
    const double st = std::max(1e-3, g_predict_yaw_noise);
    const double sv = keep_velocity ? 0.5 : 2.0;
    const double sw = keep_motion ? 2.0 : 3.0;

    s.P = cv::Mat::zeros(kStateN, kStateN, CV_64F);
    for (int i = 0; i < 3; ++i) {
        s.P.at<double>(i, i) = 4.0 * sp * sp;
        s.P.at<double>(i + 3, i + 3) = sv * sv;
    }
    s.P.at<double>(6, 6) = st * st;
    s.P.at<double>(7, 7) = sw * sw;
    s.stamp = stamp;
    s.init = true;
    s.obs_prev_valid = false;
    s.meas_motion_valid = false;
    s.v_meas = cv::Vec3d(0.0, 0.0, 0.0);
    s.omega_meas = 0.0;
    if (!keep_motion) s.updates = 0;
}

// EKF 预测
// 位置随速度走, 再叠装甲板圆周运动项
// 角度按 omega 积分
static void TrackPredict(ArmorTrack3D& s, const ros::Time& stamp) {
    if (!s.init || s.stamp.isZero() || stamp.isZero()) return;
    const double dt = (stamp - s.stamp).toSec();
    if (dt <= 0.0) return;
    if (dt > std::max(0.05, g_ekf_timeout)) {
        s.init = false;
        return;
    }

    const double th0 = s.x.at<double>(6);
    // 先把角度预测出来
    const double th1 = WrapPi3(th0 + s.x.at<double>(7) * dt);
    const cv::Vec3d u0 = s.e1 * std::cos(th0) + s.e2 * std::sin(th0);
    const cv::Vec3d u1 = s.e1 * std::cos(th1) + s.e2 * std::sin(th1);
    const cv::Vec3d du0 = s.e1 * (-std::sin(th0)) + s.e2 * std::cos(th0);
    const cv::Vec3d du1 = s.e1 * (-std::sin(th1)) + s.e2 * std::cos(th1);
    const double r = g_ekf_armor_radius;

    // 位置 = 匀速项 + 圆周项
    for (int i = 0; i < 3; ++i)
        s.x.at<double>(i) += s.x.at<double>(i + 3) * dt + r * (u1[i] - u0[i]);
    s.x.at<double>(6) = th1;

    cv::Mat F = cv::Mat::eye(kStateN, kStateN, CV_64F);
    for (int i = 0; i < 3; ++i) {
        F.at<double>(i, i + 3) = dt;
        F.at<double>(i, 6) = r * (du1[i] - du0[i]);
        F.at<double>(i, 7) = r * du1[i] * dt;
    }
    F.at<double>(6, 7) = dt;

    const double qa = g_predict_accel_noise * g_predict_accel_noise;
    const double qw = g_predict_yaw_accel_noise * g_predict_yaw_accel_noise;
    const double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;

    cv::Mat Q = cv::Mat::zeros(kStateN, kStateN, CV_64F);
    for (int a = 0; a < 3; ++a) {
        Q.at<double>(a, a) = qa * dt4 * 0.25;
        Q.at<double>(a, a + 3) = qa * dt3 * 0.5;
        Q.at<double>(a + 3, a) = qa * dt3 * 0.5;
        Q.at<double>(a + 3, a + 3) = qa * dt2;
    }
    Q.at<double>(6, 6) = qw * dt4 * 0.25;
    Q.at<double>(6, 7) = qw * dt3 * 0.5;
    Q.at<double>(7, 6) = qw * dt3 * 0.5;
    Q.at<double>(7, 7) = qw * dt2;

    s.P = F * s.P * F.t() + Q;
    s.stamp = stamp;
}

// EKF 更新
// 观测是 p 和 theta, theta 超门限就不更新角度
static void TrackUpdate(ArmorTrack3D& s, const cv::Vec3d& p, double theta) {
    if (!s.init) return;

    const ros::Time stamp = s.stamp;
    const double r = g_ekf_armor_radius;
    const double th = s.x.at<double>(6);
    const cv::Vec3d du = s.e1 * (-std::sin(th)) + s.e2 * std::cos(th);

    // 用相邻两帧 PnP 量平移速度和角速度
    // p 是板中心, 观测到的速度里包含绕车体的圆弧项
    // 这里减掉圆弧项, 存进状态的 v 只留平移
    if (s.obs_prev_valid && !s.obs_prev_stamp.isZero() && !stamp.isZero()) {
        const double dt_m = (stamp - s.obs_prev_stamp).toSec();
        const cv::Vec3d dp_m = p - s.obs_prev_p;
        const double dth_m = WrapPi3(theta - s.obs_prev_theta);
        if (dt_m > 0.03 && dt_m < 0.20 && Len3(dp_m) < 0.20 &&
            std::fabs(dth_m) < 0.80) {
            const cv::Vec3d v_armor = dp_m / dt_m;
            const double om_m = dth_m / dt_m;
            const double th_mid = WrapPi3(s.obs_prev_theta + dth_m * 0.5);
            const cv::Vec3d du_mid = s.e1 * (-std::sin(th_mid)) + s.e2 * std::cos(th_mid);
            const cv::Vec3d v_trans = v_armor - du_mid * (r * om_m);
            if (Len3(v_trans) < g_predict_max_speed * 1.5 && std::fabs(om_m) < 15.0) {
                if (!s.meas_motion_valid) {
                    s.v_meas = v_trans;
                    s.omega_meas = om_m;
                } else {
                    s.v_meas = s.v_meas * 0.55 + v_trans * 0.45;
                    s.omega_meas = s.omega_meas * 0.55 + om_m * 0.45;
                }
                s.meas_motion_valid = true;
            }
        }
    }
    const cv::Vec3d h(s.x.at<double>(0), s.x.at<double>(1), s.x.at<double>(2));

    cv::Mat H = cv::Mat::zeros(kMeasN, kStateN, CV_64F);
    H.at<double>(0, 0) = H.at<double>(1, 1) = H.at<double>(2, 2) = 1.0;
    for (int i = 0; i < 3; ++i) H.at<double>(i, 6) = r * du[i];
    H.at<double>(3, 6) = 1.0;

    // 角度差太大就只更新位置, 不更新角度
    // 防止板翻转/换板时把角度带跑
    const double dth = WrapPi3(theta - th);
    const bool yaw_ok = (std::fabs(dth) <= g_theta_gate);

    cv::Mat y = cv::Mat::zeros(kMeasN, 1, CV_64F);
    y.at<double>(0) = p[0] - h[0];
    y.at<double>(1) = p[1] - h[1];
    y.at<double>(2) = p[2] - h[2];
    y.at<double>(3) = yaw_ok ? dth : 0.0;
    if (!yaw_ok) H.at<double>(3, 6) = 0.0;

    const double sp = std::max(1e-3, g_predict_meas_noise);
    const double st = std::max(1e-3, g_predict_yaw_noise);
    cv::Mat R = cv::Mat::zeros(kMeasN, kMeasN, CV_64F);
    R.at<double>(0, 0) = R.at<double>(1, 1) = R.at<double>(2, 2) = sp * sp;
    R.at<double>(3, 3) = st * st;

    const cv::Mat S = H * s.P * H.t() + R;
    const cv::Mat Sinv = S.inv(cv::DECOMP_CHOLESKY);
    if (Sinv.empty()) return;
    const cv::Mat K = s.P * H.t() * Sinv;

    s.x = s.x + K * y;
    s.P = s.P - K * S * K.t();
    s.P = (s.P + s.P.t()) * 0.5;

    // 位置仍然直接取 PnP, 免得滤波滞后把瞄准点拖后
    // yaw 必须走滤波器, 不能每帧重置成 PnP 原值
    // 否则 PnP 抖动和两个 IPPE 解切换会原样进 TF, 装甲板左右摆
    for (int i = 0; i < 3; ++i) s.x.at<double>(i) = p[i];
    s.x.at<double>(6) = WrapPi3(s.x.at<double>(6));
    s.x.at<double>(7) = std::max(-15.0, std::min(15.0, s.x.at<double>(7)));

    // 位置是 measurement-reset
    // theta 的协方差保留 KF 更新后的值
    for (int i = 0; i < 3; ++i) s.P.at<double>(i, i) = sp * sp;

    cv::Vec3d v(s.x.at<double>(3), s.x.at<double>(4), s.x.at<double>(5));
    const double vn = Len3(v);
    const double vmax = std::max(0.2, g_predict_max_speed);
    if (vn > vmax) {
        v = v * (vmax / vn);
        s.x.at<double>(3) = v[0];
        s.x.at<double>(4) = v[1];
        s.x.at<double>(5) = v[2];
    }

    s.obs_prev_valid = true;
    s.obs_prev_p = p;
    s.obs_prev_theta = theta;
    s.obs_prev_stamp = stamp;

    // 短时观测比 EKF 的旧速度可靠
    if (s.meas_motion_valid) {
        s.x.at<double>(3) = s.v_meas[0];
        s.x.at<double>(4) = s.v_meas[1];
        s.x.at<double>(5) = s.v_meas[2];
        s.x.at<double>(7) = s.omega_meas;
    }

    if (std::isnan(s.x.at<double>(0)) || std::isnan(s.P.at<double>(0, 0)))
        s.init = false;
}

// 当前时刻的板中心
static cv::Vec3d TrackArmorPos(const ArmorTrack3D& s, double) {
    return cv::Vec3d(s.x.at<double>(0), s.x.at<double>(1), s.x.at<double>(2));
}

// 指定时刻的板中心
// 同时返回该时刻角度
static cv::Vec3d TrackArmorPosAt(const ArmorTrack3D& s, double t, double& theta_out) {
    const double th0 = s.x.at<double>(6);
    const double th1 = WrapPi3(th0 + s.x.at<double>(7) * t);
    theta_out = th1;
    const cv::Vec3d u0 = s.e1 * std::cos(th0) + s.e2 * std::sin(th0);
    const cv::Vec3d u1 = s.e1 * std::cos(th1) + s.e2 * std::sin(th1);
    return cv::Vec3d(s.x.at<double>(0) + s.x.at<double>(3) * t,
                     s.x.at<double>(1) + s.x.at<double>(4) * t,
                     s.x.at<double>(2) + s.x.at<double>(5) * t) +
           g_ekf_armor_radius * (u1 - u0);
}

// 从板姿态提方位角
// 板法线投影到水平面, 再和 e1/e2 做 atan2
static bool MeasureAzimuth3(const cv::Matx33d& R_F, const cv::Vec3d& up,
                            const cv::Vec3d& e1, const cv::Vec3d& e2, double& theta) {
    const cv::Vec3d n(R_F(0, 2), R_F(1, 2), R_F(2, 2));
    cv::Vec3d h = n - up * n.dot(up);
    const double hn = Len3(h);
    if (hn < 1e-3) return false;
    h = Unit3(h);
    theta = std::atan2(h.dot(e2), h.dot(e1));
    return true;
}

// 弹道下坠补偿
// 关掉时返回零
static cv::Vec3d AimCompensation3(const cv::Vec3d& up, double t_hit) {
    if (!g_ballistic_enable) return cv::Vec3d(0.0, 0.0, 0.0);
    return Unit3(up) * (0.5 * g_ballistic_g * t_hit * t_hit);
}

// 命中点预测
// 先按飞行时间迭代位置, 再叠固定延迟和重力
// 超过最大飞行时间就失败
static bool EstimateHit3(const ArmorTrack3D& s, const cv::Vec3d& cam_F,
                         double& t_hit, cv::Vec3d& p_hit, double& theta_hit,
                         double latency = 0.0) {
    const double X = g_bullet_speed;
    if (X < 1e-3) return false;

    ArmorTrack3D s2 = s;
    double vx = s2.x.at<double>(3), vy = s2.x.at<double>(4), vz = s2.x.at<double>(5);
    // 3 帧后已经有 v；之前用 10 帧会把前 0.1~0.3 s 的预测强制成"静止"，
    // 看起来就是预测点滞后
    if (s.updates < 3) {
        vx = vy = vz = 0.0;
    } else {
        const double vn = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (vn > g_predict_max_speed) {
            const double k = g_predict_max_speed / vn;
            vx *= k; vy *= k; vz *= k;
        }
    }
    s2.x.at<double>(3) = vx;
    s2.x.at<double>(4) = vy;
    s2.x.at<double>(5) = vz;

    const double th0 = s2.x.at<double>(6);
    double t = Len3(TrackArmorPos(s2, th0) - cam_F) / X;
    double th = th0;
    for (int it = 0; it < 8; ++it) {
        const cv::Vec3d p = TrackArmorPosAt(s2, t, th);
        const double t_new = Len3(p - cam_F) / X;
        const double diff = std::fabs(t_new - t);
        t = t_new;
        if (diff < 1e-4) break;
    }
    // 图像检测是“过去”的：从 detection 到 solution/执行还有处理延迟
    // 只按 t 外推会稳定地落在真实命中点后方；把这段延迟加进预测时间
    const double t_lead = t + std::max(0.0, latency);
    if (t_lead > g_aim_max_flight) return false;
    cv::Vec3d p = TrackArmorPosAt(s2, t_lead, th);

    p += AimCompensation3(s.up, t_lead);
    t_hit = t_lead;
    p_hit = p;
    theta_hit = th;
    return true;
}

// 把预测结果拷到全局
// 图像线程拿锁读
static void StorePrediction(const PredictionFrame& pf) {
    lock_guard<mutex> lock(g_pred_mutex);
    g_prediction = pf;
}

// 发布 /ft/track /ft/target /ft/debug/marker
// 选择锁定目标, 计算相机系位置/速度
static void PublishFtTrackAndTarget(const PredictionFrame& pf,
                                    const string& cam_frame,
                                    const cv::Matx33d& R_F_C,
                                    const ros::Time& stamp) {
    if (!g_publish_ft) return;

    const string frame = FtCameraFrame(cam_frame);
    int sel = -1;
    if (g_ft_lock_id >= 0) {
        for (size_t i = 0; i < pf.armors.size(); ++i) {
            if (pf.armors[i].track_id == g_ft_lock_id) {
                sel = static_cast<int>(i);
                break;
            }
        }
    }
    if (sel < 0) {
        // 基础单目标模式, 锁第一个当前观测
        // 锁定后跨帧保持同一个 id
        // 纯预测也保留, 只有轨迹被删才放锁
        double best = 1e9;
        for (size_t i = 0; i < pf.armors.size(); ++i) {
            const ArmorPrediction& a = pf.armors[i];
            if (a.held) continue;
            if (a.track_id < 0) continue;
            if (a.distance < best) {
                best = a.distance;
                sel = static_cast<int>(i);
            }
        }
        if (sel >= 0) g_ft_lock_id = pf.armors[sel].track_id;
    }
    if (sel < 0 && g_ft_lock_id >= 0) {
        bool still_there = false;
        for (size_t i = 0; i < pf.armors.size(); ++i) {
            if (pf.armors[i].track_id == g_ft_lock_id) {
                still_there = true;
                break;
            }
        }
        if (!still_there) g_ft_lock_id = -1;
    }

    detection_node::FtTrack tr;
    tr.header.stamp = stamp;
    tr.header.frame_id = frame;
    tr.id = (g_ft_lock_id >= 0) ? static_cast<uint32_t>(g_ft_lock_id) : 0;
    tr.tracking = false;
    tr.position.x = tr.position.y = tr.position.z = 0.0;
    tr.velocity.x = tr.velocity.y = tr.velocity.z = 0.0;

    detection_node::FtTarget target;
    target.header.stamp = stamp;
    target.header.frame_id = frame;
    target.valid = false;
    target.target_id = tr.id;
    target.position.x = target.position.y = target.position.z = 0.0;
    target.position_predict = target.position;

    visualization_msgs::Marker marker;
    marker.header.stamp = stamp;
    marker.header.frame_id = frame;
    marker.ns = "ft_prediction";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::DELETE;
    marker.pose.orientation.w = 1.0;

    if (sel >= 0) {
        const ArmorPrediction& a = pf.armors[sel];
        tr.id = static_cast<uint32_t>(a.track_id);
        tr.tracking = !a.held;
        tr.position.x = a.p_cam[0];
        tr.position.y = a.p_cam[1];
        tr.position.z = a.p_cam[2];

        const cv::Vec3d v_cam = R_F_C.t() * a.v;
        tr.velocity.x = v_cam[0];
        tr.velocity.y = v_cam[1];
        tr.velocity.z = v_cam[2];

        target.target_id = tr.id;
        target.valid = !a.held;
        target.position = tr.position;
        target.position_predict = tr.position;
        if (a.pred_valid && std::isfinite(a.p_pred_cam[0]) &&
            std::isfinite(a.p_pred_cam[1]) && std::isfinite(a.p_pred_cam[2])) {
            target.position_predict.x = a.p_pred_cam[0];
            target.position_predict.y = a.p_pred_cam[1];
            target.position_predict.z = a.p_pred_cam[2];
        }

        if (target.valid && a.pred_valid && a.p_pred_cam[2] > 0.05) {
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position = target.position_predict;
            marker.scale.x = marker.scale.y = marker.scale.z = 0.08;
            marker.color.r = 0.1f;
            marker.color.g = 1.0f;
            marker.color.b = 0.2f;
            marker.color.a = 0.9f;
            marker.lifetime = ros::Duration(0.20);
        }
    }

    g_pub_ft_track.publish(tr);
    g_pub_ft_target.publish(target);
    g_pub_ft_marker.publish(marker);
}

// 预测主流程
// 先预测所有轨迹, 再逐块 PnP, 关联/更新/新建
// 最后删超时轨迹, 发布 FT
static void UpdatePrediction3D(const DetectionFrame& f, const ros::Time& received) {
    ros::Time stamp = f.header.stamp.isZero() ? received : f.header.stamp;
    if (stamp.isZero()) stamp = received;

    PredictionFrame pf;
    pf.valid = true;
    pf.header = f.header;
    pf.header.stamp = stamp;
    pf.stamp = stamp;
    pf.frame = ++g_pred_frame;
    pf.enabled = g_predict_enable && g_ekf_enable;
    pf.camera_ok = g_have_cam && !g_cam_K.empty();
    pf.status = "ok";

    if (!pf.enabled) {
        pf.status = "predict disabled";
        ClearTracks(stamp);
        StorePrediction(pf);
        return;
    }
    if (!pf.camera_ok) {
        pf.status = "camera_info missing";
        ClearTracks(stamp);
        StorePrediction(pf);
        return;
    }

    // 相机系优先用检测消息的 frame, 没有就用 camera_info 的
    const string cam_frame = f.header.frame_id.empty() ? g_cam_frame : f.header.frame_id;
    string frame;
    TfPose T_F_C;
    pf.tf_ok = ResolveFilterLink3(g_ekf_frame, stamp, cam_frame, frame, T_F_C);
    pf.filter_frame = frame;
    if (frame != g_track_frame) {
        ClearTracks(stamp);
        g_track_frame = frame;
    }

    const cv::Vec3d up_F = UpInFrame3(frame, cam_frame, stamp);
    cv::Vec3d e1, e2;
    HorizontalBasis3(up_F, e1, e2);
    const cv::Vec3d up_cam = Unit3(T_F_C.R.t() * up_F);
    const cv::Vec3d cam_F = T_F_C.t;

    for (size_t i = 0; i < g_tracks.size(); ++i) {
        ArmorTrack3D& t = g_tracks[i];
        // 先预测到本帧时间, 再做关联
        if (!t.init) continue;
        if (stamp > t.stamp) TrackPredict(t, stamp);
        else if (stamp < t.stamp) t.init = false;
    }

    vector<ArmorObs3D> obs;
    const size_t nbar = f.bars.size();
    for (size_t k = 0; k < f.armors.size(); ++k) {
        const ArmorObs& a = f.armors[k];
        if (a.left < 0 || a.right < 0) continue;
        if (static_cast<size_t>(a.left) >= nbar || static_cast<size_t>(a.right) >= nbar) continue;

        const BarObs& L = f.bars[a.left];
        const BarObs& R = f.bars[a.right];
        if (L.length < 1.0f || R.length < 1.0f) continue;
        const vector<cv::Point2f> quad = {L.top, R.top, R.bottom, L.bottom};

        const double bar_len = 0.5 * (L.length + R.length);
        const double d_tri = (g_cam_focal_px > 0.0 && g_armor_h > 0.0 && bar_len > 1.0)
                           ? g_cam_focal_px * g_armor_h / bar_len : 0.0;

        double best_score = 1e9;
        ArmorPose3D best;
        double best_w = 0.0;
        bool best_large = a.large;

        for (int h = 0; h < 2; ++h) {
            const bool large = (h == 0) ? a.large : !a.large;
            const double w = large ? g_armor_large_w : g_armor_small_w;
            if (w <= 0.0 || g_armor_h <= 0.0) continue;

            const float hw = static_cast<float>(w * 0.5);
            const float hh = static_cast<float>(g_armor_h * 0.5);
            const vector<cv::Point3f> obj = {
                cv::Point3f(-hw, hh, 0.f), cv::Point3f(hw, hh, 0.f),
                cv::Point3f(hw, -hh, 0.f), cv::Point3f(-hw, -hh, 0.f)};

            ArmorPose3D p = SolveArmorPose3D(quad, obj, g_cam_K, g_cam_D,
                                             up_cam, g_armor_tilt);
            if (!p.valid) continue;

            double score;
            if (g_pnp_auto_size && d_tri > 0.1)
                score = std::fabs(p.tvec[2] - d_tri) / d_tri;
            else
                score = (large == a.large) ? 0.0 : 1.0;
            score += 0.01 * p.reproj;

            if (!best.valid || score < best_score) {
                best_score = score;
                best = p;
                best_w = w;
                best_large = large;
            }
        }

        if (!best.valid) { ++pf.pnp_fail; continue; }
        if (best.reproj > g_pnp_max_reproj) { ++pf.pnp_fail; continue; }
        if (best.tvec[2] < g_pnp_min_dist || best.tvec[2] > g_pnp_max_dist) {
            ++pf.pnp_fail;
            continue;
        }

        ArmorObs3D o;
        o.armor_index = static_cast<int>(k);
        o.large = best_large;
        o.w = best_w;
        o.h = g_armor_h;
        o.pose_cam = best;
        o.d_tri = d_tri;
        for (int j = 0; j < 4; ++j) o.quad[j] = quad[j];
        o.p_F = T_F_C.R * best.tvec + T_F_C.t;
        o.R_F = T_F_C.R * best.R;
        if (!MeasureAzimuth3(o.R_F, up_F, e1, e2, o.theta)) { ++pf.pnp_fail; continue; }

        // PnP 的 z 可能戳进车里
        // 状态里 p 是板中心, theta 是外法线
        // 这里强制 theta 朝相机
        const cv::Vec3d u_theta = e1 * std::cos(o.theta) + e2 * std::sin(o.theta);
        if (u_theta.dot(cam_F - o.p_F) < 0.0)
            o.theta = WrapPi3(o.theta + CV_PI);

        ++pf.pnp_ok;
        obs.push_back(o);
    }

    // /ft/detection 直接发 PnP 结果, 不经过 EKF
    // id 是帧内的, 位姿在相机系
    PublishFtDetection(obs, cam_frame, stamp);

    struct Cand { double cost; size_t track; size_t obs; };
    vector<Cand> cand;
    const double max_ang = g_track_angle * CV_PI / 180.0;
    for (size_t ti = 0; ti < g_tracks.size(); ++ti) {
        const ArmorTrack3D& t = g_tracks[ti];
        if (!t.init) continue;
        const cv::Vec3d p_pred = TrackArmorPos(t, t.x.at<double>(6));
        for (size_t oi = 0; oi < obs.size(); ++oi) {
            const ArmorObs3D& o = obs[oi];
            const double dp = Len3(o.p_F - p_pred);
            const double dl = t.has_meas ? Len3(o.p_F - t.p_meas_F) : dp;
            const double d = std::min(dp, dl);
            if (d > g_track_dist) continue;
            // o.theta 已经由上面的 outward 检查钉成外法线；这里不能再拿
            // theta+π 去匹配否则会把同一块板配到"背面"，θ 翻 180°，
            // ω 符号和 TF 旋转方向都会跟着左右切换
            const double dth = std::fabs(WrapPi3(o.theta - t.x.at<double>(6)));
            if (dth > max_ang) continue;
            Cand c;
            c.track = ti;
            c.obs = oi;
            c.cost = d + 0.25 * dth + (o.large == t.large ? 0.0 : 0.15);
            cand.push_back(c);
        }
    }
    sort(cand.begin(), cand.end(),
         [](const Cand& a, const Cand& b) { return a.cost < b.cost; });

    vector<int> obs_track(obs.size(), -1);
    vector<char> track_used(g_tracks.size(), 0);
    for (size_t k = 0; k < cand.size(); ++k) {
        if (obs_track[cand[k].obs] >= 0 || track_used[cand[k].track]) continue;
        obs_track[cand[k].obs] = static_cast<int>(cand[k].track);
        track_used[cand[k].track] = 1;
        ++pf.assoc;
    }

    const size_t n0 = g_tracks.size();
    for (size_t oi = 0; oi < obs.size(); ++oi) {
        ArmorObs3D& o = obs[oi];
        const int ti = obs_track[oi];
        if (ti >= 0) {
            ArmorTrack3D& t = g_tracks[ti];
            // 保持观测 theta 的外法线方向；不再为了贴近 track 而 +π
            // 那一步会把 outward 的 θ 翻成 inward，track 的 ω 符号也随之反相
            const double dp = Len3(o.p_F - TrackArmorPos(t, t.x.at<double>(6)));
            const double dth = std::fabs(WrapPi3(o.theta - t.x.at<double>(6)));
            const double switch_dist = g_switch_ratio * std::max(0.08, t.w);
            const bool board_switch = (dp > switch_dist);
            const bool jump = board_switch || (dp > g_ekf_reset_dist) ||
                              (dth > g_ekf_reset_angle * CV_PI / 180.0);
            const bool outlier = !board_switch && (dp > g_update_dist);

            t.up = up_F;
            t.e1 = e1;
            t.e2 = e2;

            if (jump) {
                // 换板时保留旧速度会把新板往旧方向带
                TrackReset(t, o.p_F, o.theta, stamp, !board_switch, !board_switch);
                ++pf.resets;
                if (board_switch) ++pf.switches;
            } else if (outlier) {
                TrackReset(t, o.p_F, o.theta, stamp, true, false);
                ++pf.resets;
            } else {
                if (std::fabs(dth) > g_theta_gate) ++pf.yaw_skips;
                TrackUpdate(t, o.p_F, o.theta);
                if (!t.init) TrackReset(t, o.p_F, o.theta, stamp, false);
                t.stamp = stamp;
            }

            t.init = true;
            t.last_seen = stamp;
            t.missed = 0;
            t.has_meas = true;
            t.det_index = o.armor_index;
            t.large = o.large;
            t.w = o.w;
            t.h = o.h;
            t.reproj = o.pose_cam.reproj;
            t.p_meas_F = o.p_F;
            t.R_meas_F = o.R_F;
            t.p_meas_cam = o.pose_cam.tvec;
            t.R_meas_cam = o.pose_cam.R;
            for (int j = 0; j < 4; ++j) t.quad_meas[j] = o.quad[j];
            ++t.updates;
        } else {
            ArmorTrack3D t;
            t.id = ++g_track_seq;
            t.tf_slot = AllocTfSlot();
            t.frame = frame;
            t.up = up_F;
            t.e1 = e1;
            t.e2 = e2;
            t.large = o.large;
            t.w = o.w;
            t.h = o.h;
            t.init = false;
            TrackReset(t, o.p_F, o.theta, stamp, false);
            t.last_seen = stamp;
            t.missed = 0;
            t.has_meas = true;
            t.det_index = o.armor_index;
            t.reproj = o.pose_cam.reproj;
            t.p_meas_F = o.p_F;
            t.R_meas_F = o.R_F;
            t.p_meas_cam = o.pose_cam.tvec;
            t.R_meas_cam = o.pose_cam.R;
            for (int j = 0; j < 4; ++j) t.quad_meas[j] = o.quad[j];
            t.updates = 1;
            g_tracks.push_back(t);
            ++pf.new_tracks;
        }
    }

    for (size_t ti = 0; ti < n0; ++ti) {
        ArmorTrack3D& t = g_tracks[ti];
        if (track_used[ti] || !t.init) continue;
        t.has_meas = false;
        t.det_index = -1;
        ++t.missed;
        ++pf.misses;
    }

    // 自动补 detection 时间戳到回调时间的延迟；再加可调的固定延迟
    // 只接受 0~0.2 s，防止 bag 的 header 时间和墙钟不一致时把预测甩飞
    double latency = std::max(0.0, g_predict_latency);
    if (!stamp.isZero() && !received.isZero()) {
        const double d = (received - stamp).toSec();
        if (d >= 0.0 && d <= 0.20) latency += d;
    }
    latency = std::min(0.30, latency);

    const double stale = std::max(0.05, g_ekf_timeout);
    bool published_slots[kTfSlots] = {false};
    for (size_t ti = 0; ti < g_tracks.size(); ++ti) {
        ArmorTrack3D& t = g_tracks[ti];
        if (!t.init) continue;

        const double age = (stamp >= t.last_seen) ? (stamp - t.last_seen).toSec() : 0.0;
        if (age > stale) continue;
        if (!t.has_meas && (g_hold_frames <= 0 || t.missed > g_hold_frames)) continue;

        cv::Vec3d p_now_F;
        cv::Matx33d R_now_F;
        if (t.has_meas) {
            p_now_F = t.p_meas_F;
            R_now_F = t.R_meas_F;
        } else {
            p_now_F = TrackArmorPos(t, t.x.at<double>(6));
            R_now_F = RotateAboutAxis3(t.up, t.x.at<double>(7) * age) * t.R_meas_F;
        }

        const cv::Vec3d p_now_cam = T_F_C.R.t() * (p_now_F - T_F_C.t);
        const cv::Matx33d R_now_cam = T_F_C.R.t() * R_now_F;
        if (p_now_cam[2] <= 0.05) continue;

        ArmorPrediction ap;
        ap.armor_index = t.has_meas ? t.det_index : -1;
        ap.track_id = t.id;
        ap.held = !t.has_meas;
        ap.missed = t.missed;
        ap.large = t.large;
        ap.w = t.w;
        ap.h = t.h;
        ap.pnp_valid = t.has_meas;
        ap.p_cam = p_now_cam;
        ap.R_cam = R_now_cam;
        ap.reproj = t.reproj;
        ap.omega = t.x.at<double>(7);
        ap.radius = g_ekf_armor_radius;
        ap.updates = t.updates;
        ap.distance = Len3(p_now_F - cam_F);
        ap.v = cv::Vec3d(t.x.at<double>(3), t.x.at<double>(4), t.x.at<double>(5));

        if (std::fabs(t.x.at<double>(7)) > 0.05) {
            const double th0 = t.x.at<double>(6);
            const double th1 = th0 + t.x.at<double>(7) * 0.10;
            const cv::Vec3d u0 = t.e1 * std::cos(th0) + t.e2 * std::sin(th0);
            const cv::Vec3d u1 = t.e1 * std::cos(th1) + t.e2 * std::sin(th1);
            const cv::Vec3d p_rot_F = p_now_F + (u1 - u0) * g_ekf_armor_radius;
            const cv::Vec3d p_rot_cam = T_F_C.R.t() * (p_rot_F - T_F_C.t);
            ap.rot_valid = ProjectPoint(p_rot_cam, g_cam_K, g_cam_D, ap.rot_px);
        }

        if (t.has_meas) {
            for (int j = 0; j < 4; ++j) ap.quad[j] = t.quad_meas[j];
        } else {
            ProjectArmorQuad(R_now_cam, p_now_cam, t.w, t.h, g_cam_K, g_cam_D, ap.quad);
        }

        double t_hit = 0.0, theta_hit = 0.0;
        cv::Vec3d p_hit_F;
        const bool aimed = g_aim_predict && t.updates >= 3 &&
                           EstimateHit3(t, cam_F, t_hit, p_hit_F, theta_hit, latency);
        if (aimed) {
            const cv::Matx33d R_hit_F =
                RotateAboutAxis3(t.up, t.x.at<double>(7) * t_hit) * R_now_F;
            ap.p_pred_cam = T_F_C.R.t() * (p_hit_F - T_F_C.t);
            ap.R_pred_cam = T_F_C.R.t() * R_hit_F;
            ap.t_hit = t_hit;
            ap.pred_distance = Len3(p_hit_F - cam_F);
            if (ap.p_pred_cam[2] > 0.05) {
                ProjectArmorQuad(ap.R_pred_cam, ap.p_pred_cam, t.w, t.h,
                                 g_cam_K, g_cam_D, ap.pred_quad);
                ap.pred_valid = true;

                const double th_tf = WrapPi3(theta_hit);
                const cv::Vec3d u_tf = t.e1 * std::cos(th_tf) + t.e2 * std::sin(th_tf);
                const cv::Vec3d du_tf = t.e1 * (-std::sin(th_tf)) + t.e2 * std::cos(th_tf);
                // TF 是姿态帧，x 轴必须连续不要拿 sign(omega) 翻 x：
                // ω 在 0 附近抖一下，整个子坐标系就绕 z 转 180°，rviz 里看起来
                // 就是左右切换旋转方向看 theta/omega 或图中的 ROT 箭头
                if (PublishPredictedTf(t.tf_slot, frame, stamp, p_hit_F,
                                       du_tf, -u_tf)) {
                    t.tf_published = true;
                    if (t.tf_slot >= 0 && t.tf_slot < kTfSlots)
                        published_slots[t.tf_slot] = true;
                    ++pf.tf_count;
                }
            }
        }

        t.distance = ap.distance;
        t.t_hit = ap.t_hit;
        t.pred_valid = ap.pred_valid;
        t.p_pred_cam = ap.p_pred_cam;
        t.R_pred_cam = ap.R_pred_cam;
        for (int j = 0; j < 4; ++j) t.quad_pred[j] = ap.pred_quad[j];

        pf.armors.push_back(ap);
    }

    for (size_t ti = 0; ti < g_tracks.size(); ++ti) {
        ArmorTrack3D& t = g_tracks[ti];
        if (t.tf_published &&
            (t.tf_slot < 0 || t.tf_slot >= kTfSlots || !published_slots[t.tf_slot])) {
            HidePredictedTf(t.tf_slot, stamp);
            t.tf_published = false;
        }
    }

    {
        vector<ArmorTrack3D> keep;
        keep.reserve(g_tracks.size());
        for (size_t ti = 0; ti < g_tracks.size(); ++ti) {
            ArmorTrack3D& t = g_tracks[ti];
            bool keep_t = t.init;
            if (keep_t) {
                const double age = (stamp >= t.last_seen) ? (stamp - t.last_seen).toSec() : 0.0;
                if (age > stale) keep_t = false;
                if (!t.has_meas && (g_hold_frames <= 0 || t.missed > g_hold_frames))
                    keep_t = false;
            }
            if (keep_t) {
                keep.push_back(t);
            } else {
                if (t.tf_published) HidePredictedTf(t.tf_slot, stamp);
                FreeTfSlot(t.tf_slot);
            }
        }
        pf.dropped = static_cast<int>(g_tracks.size() - keep.size());
        g_tracks.swap(keep);
    }

    pf.tracks = g_tracks.size();
    if (pf.armors.empty()) {
        pf.status = (pf.pnp_ok == 0 && !f.armors.empty()) ? "pnp failed" : "no armor";
    } else if (pf.misses > 0) {
        pf.status = "hold";
    }
    // 所有轨迹处理完再发 /ft, 保证 track/target 一致
    PublishFtTrackAndTarget(pf, cam_frame, T_F_C.R, stamp);
    StorePrediction(pf);
}

// 画四边形
static void DrawQuad(cv::Mat& img, const cv::Point2f q[4], const cv::Scalar& color,
                     int thickness) {
    vector<cv::Point> pts;
    pts.reserve(4);
    for (int i = 0; i < 4; ++i)
        pts.push_back(cv::Point(cvRound(q[i].x), cvRound(q[i].y)));
    cv::polylines(img, pts, true, color, thickness, cv::LINE_AA);
    for (int i = 0; i < 4; ++i)
        cv::circle(img, pts[i], 2, color, -1, cv::LINE_AA);
}

// 画板坐标系三轴
// x 红, y 绿, z 蓝, 长度单位米
static void DrawPoseAxes(cv::Mat& img, const cv::Matx33d& R, const cv::Vec3d& p,
                         double length) {
    if (img.empty() || g_cam_K.empty() || !g_have_cam || p[2] <= 0.05) return;
    vector<cv::Point3f> obj = {
        cv::Point3f(0.f, 0.f, 0.f),
        cv::Point3f(static_cast<float>(length), 0.f, 0.f),
        cv::Point3f(0.f, static_cast<float>(length), 0.f),
        cv::Point3f(0.f, 0.f, static_cast<float>(length))
    };
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(R), rvec);
    const cv::Mat tvec = (cv::Mat_<double>(3, 1) << p[0], p[1], p[2]);
    vector<cv::Point2f> proj;
    try {
        cv::projectPoints(obj, rvec, tvec, g_cam_K, g_cam_D, proj);
    } catch (const cv::Exception&) {
        return;
    }
    if (proj.size() != 4) return;
    const cv::Point o(cvRound(proj[0].x), cvRound(proj[0].y));
    cv::line(img, o, cv::Point(cvRound(proj[1].x), cvRound(proj[1].y)),
             cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    cv::line(img, o, cv::Point(cvRound(proj[2].x), cvRound(proj[2].y)),
             cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::line(img, o, cv::Point(cvRound(proj[3].x), cvRound(proj[3].y)),
             cv::Scalar(255, 0, 0), 2, cv::LINE_AA);
    cv::circle(img, o, 3, cv::Scalar(255, 255, 0), -1, cv::LINE_AA);
}

// 调试图总绘制
// 当前框/预测框/轴/椭圆/HUD
static void DrawPrediction(const PredictionFrame& pf, cv::Mat& img) {
    if (img.empty()) return;

    cv::putText(img,
                cv::format("SOLUTION frame=%d filter=%s TF=%d cam=%d enabled=%d tracks=%zu",
                           pf.frame, pf.filter_frame.empty() ? "-" : pf.filter_frame.c_str(),
                           pf.tf_ok ? 1 : 0, pf.camera_ok ? 1 : 0, pf.enabled ? 1 : 0,
                           pf.tracks),
                cv::Point(10, 52), cv::FONT_HERSHEY_SIMPLEX, 0.62,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);

    cv::putText(img,
                cv::format("pnp=%d/%d assoc=%d new=%d reset=%d switch=%d yawskip=%d tf=%d miss=%d drop=%d status=%s",
                           pf.pnp_ok, pf.pnp_fail, pf.assoc, pf.new_tracks,
                           pf.resets, pf.switches, pf.yaw_skips, pf.tf_count,
                           pf.misses, pf.dropped, pf.status.c_str()),
                cv::Point(10, 78), cv::FONT_HERSHEY_SIMPLEX, 0.62,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);

    cv::putText(img,
                cv::format("bullet=%.1f m/s r0=%.2f m armor_h=%.3f m tilt=%.0f deg switch_x=%.1f hold=%d q=%.2f/%.2f r=%.2f/%.2f",
                           g_bullet_speed, g_ekf_armor_radius, g_armor_h, g_armor_tilt,
                           g_switch_ratio, g_hold_frames,
                           g_predict_accel_noise, g_predict_yaw_accel_noise,
                           g_predict_meas_noise, g_predict_yaw_noise),
                cv::Point(10, 104), cv::FONT_HERSHEY_SIMPLEX, 0.62,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);

    if (pf.armors.empty()) {
        cv::putText(img, "no 3D prediction", cv::Point(10, 138),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 128, 255), 2,
                    cv::LINE_AA);
        return;
    }

    for (size_t i = 0; i < pf.armors.size(); ++i) {
        const ArmorPrediction& a = pf.armors[i];
        const cv::Scalar color = a.held ? cv::Scalar(0, 165, 255)
                                       : cv::Scalar(0, 255, 0);

        cv::Point now_px(0, 0);
        if (a.pnp_valid) {
            DrawQuad(img, a.quad, cv::Scalar(210, 210, 210), 1);
            DrawPoseAxes(img, a.R_cam, a.p_cam, 0.12);
            for (int j = 0; j < 4; ++j) {
                now_px.x += cvRound(a.quad[j].x);
                now_px.y += cvRound(a.quad[j].y);
            }
            now_px.x /= 4;
            now_px.y /= 4;
            cv::circle(img, now_px, 3, cv::Scalar(255, 0, 255), -1, cv::LINE_AA);
        }

        if (!a.pred_valid) continue;

        vector<cv::Point> pts;
        pts.reserve(4);
        cv::Point pred_px(0, 0);
        for (int j = 0; j < 4; ++j) {
            pts.push_back(cv::Point(cvRound(a.pred_quad[j].x),
                                    cvRound(a.pred_quad[j].y)));
            pred_px += pts.back();
        }
        pred_px.x /= 4;
        pred_px.y /= 4;

        cv::polylines(img, pts, true, color, 2, cv::LINE_AA);
        for (int j = 0; j < 4; ++j)
            cv::circle(img, pts[j], 3, color, -1, cv::LINE_AA);
        cv::circle(img, pred_px, 5, color, -1, cv::LINE_AA);

        if (a.pnp_valid && now_px.x > 0 && now_px.y > 0) {
            cv::line(img, now_px, pred_px, color, 1, cv::LINE_AA);
            const cv::Point rot_px(cvRound(a.rot_px.x), cvRound(a.rot_px.y));
            if (a.rot_valid && cv::norm(rot_px - now_px) > 8.0) {
                cv::arrowedLine(img, now_px, rot_px, cv::Scalar(255, 255, 0),
                                2, cv::LINE_AA, 0, 0.25);
                cv::putText(img, "ROT",
                            cv::Point(rot_px.x + 4, rot_px.y - 4),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45,
                            cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
            } else {
                cv::arrowedLine(img, now_px, pred_px, color, 1, cv::LINE_AA, 0, 0.25);
            }
        }

        const int lx = std::max(0, std::min(img.cols - 430, pred_px.x - 120));
        const int ly = std::max(24, std::min(img.rows - 10, pred_px.y - 22));
        cv::putText(img,
                    cv::format("T%d%s d=%.2f r=%.3f t=%.3f w=%.0f v=%.2f reproj=%.2f upd=%d",
                               a.track_id, a.held ? " HOLD" : "", a.distance, a.radius,
                               a.t_hit, a.omega * 180.0 / CV_PI,
                               std::sqrt(a.v.dot(a.v)), a.reproj, a.updates),
                    cv::Point(lx, ly), cv::FONT_HERSHEY_SIMPLEX,
                    0.55, color, 1, cv::LINE_AA);
    }
}

// 取最新预测快照
// 加锁拷贝, 避免读一半
static PredictionFrame GetLatestPrediction() {
    lock_guard<mutex> lock(g_pred_mutex);
    return g_prediction;
}

// 相机内参
// 只取 K/D 和 frame, 不做去畸变
static void CameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
    if (msg->K[0] <= 0.0 || msg->K[4] <= 0.0) return;

    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) K.at<double>(r, c) = msg->K[r * 3 + c];

    cv::Mat D(1, static_cast<int>(msg->D.size()), CV_64F);
    for (size_t i = 0; i < msg->D.size(); ++i)
        D.at<double>(0, static_cast<int>(i)) = msg->D[i];
    if (D.cols == 0) D = cv::Mat::zeros(1, 5, CV_64F);

    g_cam_K = K;
    g_cam_D = D;
    g_cam_focal_px = 0.5 * (msg->K[0] + msg->K[4]);
    g_have_cam = true;
    if (!msg->header.frame_id.empty()) g_cam_frame = msg->header.frame_id;
}

// 动态参数回调
// 整份配置覆盖 g_ 变量
static void cfgCallback(detection_node::detectionConfig& cfg, uint32_t) {
    g_use_blue = cfg.use_blue;
    g_predict_enable = cfg.predict_enable;
    g_ekf_enable = cfg.ekf_enable;
    g_ekf_frame = cfg.ekf_frame;

    g_bullet_speed = cfg.bullet_speed;
    g_pnp_max_reproj = cfg.pnp_max_reproj;
    g_pnp_min_dist = cfg.pnp_min_dist;
    g_pnp_max_dist = cfg.pnp_max_dist;
    g_pnp_auto_size = cfg.pnp_auto_size;

    g_track_dist = cfg.predict_track_dist;
    g_track_angle = cfg.predict_track_angle;
    g_hold_frames = std::max(0, static_cast<int>(cfg.predict_hold_frames));
    g_switch_ratio = cfg.predict_switch_ratio;

    g_predict_meas_noise = cfg.r_meas_noise;
    g_predict_yaw_noise = cfg.r_yaw_noise;
    g_predict_accel_noise = cfg.q_accel_noise;
    g_predict_yaw_accel_noise = cfg.q_yaw_accel_noise;
    g_predict_max_speed = cfg.predict_max_speed;
    g_predict_latency   = cfg.predict_latency;


    g_aim_predict = cfg.aim_predict;
    g_ballistic_enable = cfg.ballistic_enable;

    g_pre_debug_enable = cfg.pre_debug_enable;
    g_pre_debug_fps = cfg.pre_debug_fps;

    if (g_hold_frames <= 0) {
        std::lock_guard<std::mutex> lock(g_pred_mutex);
        g_prediction = PredictionFrame();
    }
}

// 检测消息入口
// 转成 DetectionFrame, 再调 UpdatePrediction3D
static void DetectionCallback(const detection_node::ArmorDetection::ConstPtr& msg) {
    DetectionFrame f;
    f.header = msg->header;
    f.received = ros::Time::now();
    if (f.received.isZero()) f.received = msg->header.stamp;
    if (f.received.isZero()) return;

    f.bars.resize(msg->light_bars.size());
    for (size_t i = 0; i < msg->light_bars.size(); ++i) {
        const detection_node::LightBar& b = msg->light_bars[i];
        BarObs& o = f.bars[i];
        o.top = cv::Point2f(b.top.x, b.top.y);
        o.bottom = cv::Point2f(b.bottom.x, b.bottom.y);
        o.length = b.length;
        if (!std::isfinite(o.top.x) || !std::isfinite(o.top.y) ||
            !std::isfinite(o.bottom.x) || !std::isfinite(o.bottom.y) ||
            !std::isfinite(o.length)) {
            o.length = 0.0f;
        }
    }

    for (size_t i = 0; i < msg->armors.size(); ++i) {
        const detection_node::Armor& a = msg->armors[i];
        if (a.left_bar_index >= f.bars.size() || a.right_bar_index >= f.bars.size())
            continue;
        ArmorObs o;
        o.id = static_cast<int>(a.id);
        o.large = a.large;
        o.left = static_cast<int>(a.left_bar_index);
        o.right = static_cast<int>(a.right_bar_index);
        if (f.bars[o.left].length < 1.0f || f.bars[o.right].length < 1.0f)
            continue;
        f.armors.push_back(o);
    }

    f.valid = true;
    UpdatePrediction3D(f, f.received);
}

// 图像入口
// 只负责画调试图和发 /ft/debug/image
static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg) {
    if (!g_pre_debug_enable) return;
    if (g_pub_debug.getNumSubscribers() == 0 &&
        g_pub_ft_debug.getNumSubscribers() == 0) return;

    const ros::Time stamp = msg->header.stamp;
    if (g_pre_debug_fps > 0.0) {
        const double period = 1.0 / g_pre_debug_fps;
        const double d = (stamp - g_last_debug_stamp).toSec();
        if (!g_last_debug_stamp.isZero() && d >= 0.0 && d < period) return;
    }
    g_last_debug_stamp = stamp;

    const double t_start = static_cast<double>(cv::getTickCount());
    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception&) {
        return;
    }

    cv::Mat out = cv_ptr->image.clone();
    PredictionFrame pf = GetLatestPrediction();
    if (!pf.stamp.isZero() && !stamp.isZero()) {
        const double age = (stamp - pf.stamp).toSec();
        if (age > std::max(0.05, g_ekf_timeout) + 0.10) {
            pf.armors.clear();
            pf.status = "stale prediction";
        }
    }
    DrawPrediction(pf, out);

    const double elapsed = (static_cast<double>(cv::getTickCount()) - t_start)
                         / cv::getTickFrequency();
    const double fps = fps_statistics(elapsed);
    cv::putText(out,
                cv::format("FPS: %.1f | max: %.1f | min: %.1f", fps, g_max_fps, g_min_fps),
                cv::Point(10, 26), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

    cv_bridge::CvImage img;
    img.header = msg->header;
    if (img.header.stamp.isZero()) img.header.stamp = stamp;
    img.encoding = sensor_msgs::image_encodings::BGR8;
    img.image = out;
    const sensor_msgs::ImagePtr image_msg = img.toImageMsg();
    g_pub_debug.publish(image_msg);
    g_pub_ft_debug.publish(image_msg);
}


// nodelet 版 solution
// 逻辑和 solution.cpp 一致, TF/EKF/发布都沿用原实现
// 全局状态沿用原节点, 一个 manager 里只加载一个实例
// TF buffer/listener/broadcaster 由 nodelet 持有, 保证生命周期覆盖回调
class SolutionNodelet : public nodelet::Nodelet {
public:
    void onInit() override {
        ros::NodeHandle nh = getNodeHandle();
        ros::NodeHandle pnh = getPrivateNodeHandle();

        pnh.param("image_topic", g_image_topic, string(kImageTopic));
        if (g_image_topic.empty()) g_image_topic = kImageTopic;
        pnh.param("publish_ft", g_publish_ft, true);

        pnh.param("armor_small_w", g_armor_small_w, g_armor_small_w);
        pnh.param("armor_large_w", g_armor_large_w, g_armor_large_w);
        pnh.param("armor_h",       g_armor_h,       g_armor_h);
        pnh.param("armor_tilt",    g_armor_tilt,    g_armor_tilt);
        pnh.param("ekf_armor_radius", g_ekf_armor_radius, g_ekf_armor_radius);
        if (g_armor_small_w <= 0.0 || g_armor_large_w <= 0.0 ||
            g_armor_h <= 0.0 || g_ekf_armor_radius <= 0.0) {
            NODELET_FATAL("armor dimensions and ekf_armor_radius must be positive");
            return;
        }

        cfg_server_.reset(new dynamic_reconfigure::Server<::detection_node::detectionConfig>(pnh));
        cfg_server_->setCallback([](::detection_node::detectionConfig& cfg, uint32_t level) {
            cfgCallback(cfg, level);
        });

        g_pub_debug = nh.advertise<sensor_msgs::Image>(kDebugTopic, 1);
        g_pub_ft_debug = nh.advertise<sensor_msgs::Image>(kFtDebugTopic, 1);
        g_pub_ft_detection = nh.advertise<::detection_node::FtDetection>(kFtDetectionTopic, 1);
        g_pub_ft_track = nh.advertise<::detection_node::FtTrack>(kFtTrackTopic, 1);
        g_pub_ft_target = nh.advertise<::detection_node::FtTarget>(kFtTargetTopic, 1);
        g_pub_ft_marker = nh.advertise<visualization_msgs::Marker>(kFtMarkerTopic, 1);

        tf_buffer_.reset(new tf2_ros::Buffer());
        tf_listener_.reset(new tf2_ros::TransformListener(*tf_buffer_));
        g_tf_buffer = tf_buffer_.get();
        tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster());
        g_tf_broadcaster = tf_broadcaster_.get();

        sub_det_ = nh.subscribe(kDetectionTopic, 10, DetectionCallback);
        sub_cam_ = nh.subscribe(kCameraInfoTopic, 1, CameraInfoCallback);
        sub_img_ = nh.subscribe(g_image_topic, 1, ImageCallback);
    }

private:
    ros::Subscriber sub_det_;
    ros::Subscriber sub_cam_;
    ros::Subscriber sub_img_;
    boost::shared_ptr<dynamic_reconfigure::Server<::detection_node::detectionConfig> > cfg_server_;
    boost::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    boost::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    boost::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};
PLUGINLIB_EXPORT_CLASS(SolutionNodelet, nodelet::Nodelet)
