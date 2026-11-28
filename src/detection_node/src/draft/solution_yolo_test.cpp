// solution_yolo_test: experimental per-armor PnP + EKF baseline for YOLO.
// Publishes /hk_camera/image_yolo_test_pre_debug and armor_pred_test_* TF.
// The whole-car multi-plate model lives in modeling_test.cpp.

#include<algorithm>
#include<cmath>
#include<mutex>
#include<string>
#include<vector>

#include<ros/ros.h>
#include<detection_node/ArmorDetection.h>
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
#include<opencv2/opencv.hpp>

using namespace std;

static const char* kDetectionTopic = "/detection_node/armor_detection";
static const char* kCameraInfoTopic = "/hk_camera/camera_info";
static const char* kImageTopic = "/hk_camera/image_raw/compressed";
static const char* kDebugTopic = "/hk_camera/image_yolo_test_pre_debug";
static const char* kNodeName = "solution_yolo_test";
static const char* kBaseFrame = "base_link";

struct BarObs {
    cv::Point2f top;
    cv::Point2f bottom;
    float length = 0.0f;
};

struct ArmorObs {
    int id = -1;
    bool large = false;
    int left = -1;
    int right = -1;
};

struct DetectionFrame {
    std_msgs::Header header;
    ros::Time received;
    vector<BarObs> bars;
    vector<ArmorObs> armors;
    bool valid = false;
};

static bool g_predict_enable = true;
static bool g_ekf_enable = true;
static string g_ekf_frame;
static double g_ekf_armor_radius = 0.15;  // initial radius; each track refines it
static double g_ekf_timeout = 0.50;
static double g_ekf_reset_dist = 1.00;
static double g_ekf_reset_angle = 60.0;

static double g_bullet_speed = 20.0;
static double g_armor_h = 0.060;
static double g_armor_small_w = 0.140;
static double g_armor_large_w = 0.235;
static double g_armor_tilt = 15.0;
static double g_pnp_max_reproj = 2.0;
static double g_pnp_min_dist = 0.30;
static double g_pnp_max_dist = 8.00;
static bool g_pnp_auto_size = true;

static double g_track_dist = 0.60;
static double g_track_angle = 110.0;
static int g_hold_frames = 10;
static double g_update_dist = 0.30;
static double g_switch_ratio = 1.2;

static double g_predict_meas_noise = 0.12;
static double g_predict_yaw_noise = 0.12;
static double g_predict_accel_noise = 0.60;
static double g_predict_yaw_accel_noise = 1.20;
static double g_predict_max_speed = 4.00;
static double g_predict_latency   = 0.04;

static double g_theta_gate = 25.0 * CV_PI / 180.0;

static bool g_aim_predict = true;
static double g_aim_max_flight = 0.50;
static bool g_ballistic_enable = false;
static double g_ballistic_g = 9.81;

static bool g_pre_debug_enable = true;
static double g_pre_debug_fps = 30.0;
static string g_image_topic = kImageTopic;
static ros::Time g_last_debug_stamp;
static ros::Publisher g_pub_debug;
static double g_min_fps = 0.0;
static double g_max_fps = 0.0;
static int g_fps_warmup = 10;

static double g_cam_focal_px = 0.0;
static bool g_have_cam = false;
static cv::Mat g_cam_K;
static cv::Mat g_cam_D;
static string g_cam_frame = "camera_optical_frame";
static tf2_ros::Buffer* g_tf_buffer = nullptr;
static tf2_ros::TransformBroadcaster* g_tf_broadcaster = nullptr;
static const int kTfSlots = 8;
static bool g_tf_slot_used[kTfSlots] = {false};

static const int kStateN = 8;
static const int kMeasN = 4;

struct ArmorPose3D {
    bool valid = false;
    cv::Vec3d tvec;
    cv::Matx33d R;
    double reproj = 0.0;
    double roll = 0.0;
};

struct ArmorObs3D {
    int armor_index = -1;
    bool large = false;
    double w = 0.0;
    double h = 0.0;
    ArmorPose3D pose_cam;
    cv::Point2f quad[4];
    cv::Vec3d p_F;
    cv::Matx33d R_F;
    double theta = 0.0;
    double d_tri = 0.0;
};

struct ArmorTrack3D {
    int id = -1;
    bool init = false;
    bool large = false;
    string frame;
    cv::Vec3d up;
    cv::Vec3d e1;
    cv::Vec3d e2;
    cv::Mat x;
    cv::Mat P;
    ros::Time stamp;
    ros::Time last_seen;
    int updates = 0;
    int missed = 0;
    double w = 0.0;
    double h = 0.0;
    int tf_slot = -1;
    bool tf_published = false;
    double radius = 0.15;
    bool obs_prev_valid = false;
    cv::Vec3d obs_prev_p;
    double obs_prev_theta = 0.0;
    ros::Time obs_prev_stamp;

    int det_index = -1;
    bool has_meas = false;
    cv::Vec3d p_meas_F;
    cv::Matx33d R_meas_F;
    cv::Vec3d p_meas_cam;
    cv::Matx33d R_meas_cam;
    cv::Point2f quad_meas[4];
    double reproj = 0.0;
    double distance = 0.0;
    double t_hit = 0.0;
    bool pred_valid = false;
    cv::Vec3d p_pred_cam;
    cv::Matx33d R_pred_cam;
    cv::Point2f quad_pred[4];
};

struct ArmorPrediction {
    int armor_index = -1;
    int track_id = -1;
    bool held = false;
    int missed = 0;
    bool large = false;
    double w = 0.0;
    double h = 0.0;
    bool pnp_valid = false;
    bool pred_valid = false;
    bool rot_valid = false;
    cv::Point2f rot_px;
    cv::Vec3d p_cam;
    cv::Matx33d R_cam;
    cv::Point2f quad[4];
    cv::Vec3d p_pred_cam;
    cv::Matx33d R_pred_cam;
    cv::Point2f pred_quad[4];
    double reproj = 0.0;
    double distance = 0.0;
    double t_hit = 0.0;
    double omega = 0.0;
    double radius = 0.0;
    double pred_distance = 0.0;
    cv::Vec3d v;
    int updates = 0;
};

struct PredictionFrame {
    bool valid = false;
    bool camera_ok = false;
    bool tf_ok = false;
    bool enabled = false;
    string filter_frame;
    string status;
    std_msgs::Header header;
    ros::Time stamp;
    int frame = 0;
    size_t tracks = 0;
    int pnp_ok = 0;
    int pnp_fail = 0;
    int assoc = 0;
    int new_tracks = 0;
    int resets = 0;
    int switches = 0;
    int yaw_skips = 0;
    int tf_count = 0;
    int misses = 0;
    int dropped = 0;
    vector<ArmorPrediction> armors;
};

static vector<ArmorTrack3D> g_tracks;
static string g_track_frame;
static int g_track_seq = 0;
static int g_pred_frame = 0;
static mutex g_pred_mutex;
static PredictionFrame g_prediction;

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

static double Len3(const cv::Vec3d& v) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static cv::Vec3d Unit3(const cv::Vec3d& v) {
    const double n = Len3(v);
    if (n < 1e-9) return cv::Vec3d(0.0, 0.0, 0.0);
    return cv::Vec3d(v[0] / n, v[1] / n, v[2] / n);
}

static double WrapPi3(double a) {
    while (a > CV_PI) a -= 2.0 * CV_PI;
    while (a <= -CV_PI) a += 2.0 * CV_PI;
    return a;
}

static cv::Matx33d RotateAboutAxis3(const cv::Vec3d& axis, double angle) {
    const cv::Vec3d a = Unit3(axis);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const double t = 1.0 - c;
    return cv::Matx33d(t * a[0] * a[0] + c, t * a[0] * a[1] - s * a[2], t * a[0] * a[2] + s * a[1],
                       t * a[0] * a[1] + s * a[2], t * a[1] * a[1] + c, t * a[1] * a[2] - s * a[0],
                       t * a[0] * a[2] - s * a[1], t * a[1] * a[2] + s * a[0], t * a[2] * a[2] + c);
}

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

static bool LookupTf3(const string& parent, const string& child,
                      const ros::Time& stamp, TfPose& out) {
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
        for (int c = 0; c < 3; ++c) out.R(r, c) = m.getRow(r)[c];
    out.t = cv::Vec3d(ts.transform.translation.x,
                      ts.transform.translation.y,
                      ts.transform.translation.z);
    return true;
}

static bool LookupUp3(const string& cam_frame, const ros::Time& stamp, cv::Vec3d& up) {
    TfPose T;
    if (!LookupTf3(cam_frame, kBaseFrame, stamp, T)) return false;
    const cv::Vec3d z = T.R * cv::Vec3d(0.0, 0.0, 1.0);
    if (Len3(z) < 1e-6) return false;
    up = Unit3(z);
    return true;
}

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
    ts.child_frame_id = "armor_pred_test_" + std::to_string(slot);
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

static int AllocTfSlot() {
    for (int i = 0; i < kTfSlots; ++i) {
        if (!g_tf_slot_used[i]) {
            g_tf_slot_used[i] = true;
            return i;
        }
    }
    return -1;
}

static void FreeTfSlot(int slot) {
    if (slot >= 0 && slot < kTfSlots) g_tf_slot_used[slot] = false;
}

static void HidePredictedTf(int slot, const ros::Time& stamp) {
    if (g_tf_broadcaster == nullptr || slot < 0 || slot >= kTfSlots) return;
    geometry_msgs::TransformStamped ts;
    ts.header.stamp = stamp;
    ts.header.frame_id = "armor_pred_test_lost";
    ts.child_frame_id = "armor_pred_test_" + std::to_string(slot);
    ts.transform.rotation.w = 1.0;
    g_tf_broadcaster->sendTransform(ts);
}

static void ClearTracks(const ros::Time& stamp) {
    for (size_t i = 0; i < g_tracks.size(); ++i) {
        ArmorTrack3D& t = g_tracks[i];
        if (t.tf_published) HidePredictedTf(t.tf_slot, stamp);
        FreeTfSlot(t.tf_slot);
    }
    g_tracks.clear();
}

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
    if (!keep_motion) {
        s.updates = 0;
        s.radius = g_ekf_armor_radius;
    }
}

static void TrackPredict(ArmorTrack3D& s, const ros::Time& stamp) {
    if (!s.init || s.stamp.isZero() || stamp.isZero()) return;
    const double dt = (stamp - s.stamp).toSec();
    if (dt <= 0.0) return;
    if (dt > std::max(0.05, g_ekf_timeout)) {
        s.init = false;
        return;
    }

    const double th0 = s.x.at<double>(6);
    const double th1 = WrapPi3(th0 + s.x.at<double>(7) * dt);
    const cv::Vec3d u0 = s.e1 * std::cos(th0) + s.e2 * std::sin(th0);
    const cv::Vec3d u1 = s.e1 * std::cos(th1) + s.e2 * std::sin(th1);
    const cv::Vec3d du0 = s.e1 * (-std::sin(th0)) + s.e2 * std::cos(th0);
    const cv::Vec3d du1 = s.e1 * (-std::sin(th1)) + s.e2 * std::cos(th1);
    const double r = std::max(0.06, std::min(0.35, s.radius));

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

static void TrackUpdate(ArmorTrack3D& s, const cv::Vec3d& p, double theta,
                        const ros::Time& stamp) {
    if (!s.init) return;

    // Single-plate radius: the same plate moves along an arc. Use the chord
    // between two accepted observations of this track and the yaw change to
    // estimate R. This needs no second plate and is kept low-passed/clamped
    // so PnP depth noise cannot run away.
    if (s.obs_prev_valid && !s.obs_prev_stamp.isZero()) {
        const double dt = (stamp - s.obs_prev_stamp).toSec();
        const double dth = WrapPi3(theta - s.obs_prev_theta);
        if (dt > 0.03 && dt < 0.50 && std::fabs(dth) > 0.06 && std::fabs(dth) < 1.20) {
            cv::Vec3d dp = p - s.obs_prev_p;
            dp = dp - s.up * dp.dot(s.up);
            const double chord = Len3(dp);
            const double den = 2.0 * std::sin(0.5 * std::fabs(dth));
            if (chord > 0.005 && chord < 0.35 && den > 1e-3) {
                const double r_obs = chord / den;
                if (std::isfinite(r_obs) && r_obs > 0.06 && r_obs < 0.35) {
                    s.radius += 0.15 * (r_obs - s.radius);
                    s.radius = std::max(0.06, std::min(0.35, s.radius));
                }
            }
        }
    }

    const double r = std::max(0.06, std::min(0.35, s.radius));
    const double th = s.x.at<double>(6);
    const cv::Vec3d du = s.e1 * (-std::sin(th)) + s.e2 * std::cos(th);
    const cv::Vec3d h(s.x.at<double>(0), s.x.at<double>(1), s.x.at<double>(2));

    cv::Mat H = cv::Mat::zeros(kMeasN, kStateN, CV_64F);
    H.at<double>(0, 0) = H.at<double>(1, 1) = H.at<double>(2, 2) = 1.0;
    for (int i = 0; i < 3; ++i) H.at<double>(i, 6) = r * du[i];
    H.at<double>(3, 6) = 1.0;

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

    // Position 仍然直接取 PnP（避免滤波滞后把瞄准点拖后）；yaw 必须走滤波器，
    // 不能每帧重置成 PnP 原始值 —— 否则 PnP 的 yaw 抖动/两个 IPPE 解切换会
    // 原封不动进 TF，rviz 里就是装甲板左右来回摆。
    for (int i = 0; i < 3; ++i) s.x.at<double>(i) = p[i];
    s.x.at<double>(6) = WrapPi3(s.x.at<double>(6));
    s.x.at<double>(7) = std::max(-15.0, std::min(15.0, s.x.at<double>(7)));

    // Position 是 measurement-reset；theta 的协方差保留 KF 更新后的值。
    for (int i = 0; i < 3; ++i) s.P.at<double>(i, i) = sp * sp;

    s.obs_prev_valid = true;
    s.obs_prev_p = p;
    s.obs_prev_theta = theta;
    s.obs_prev_stamp = stamp;

    cv::Vec3d v(s.x.at<double>(3), s.x.at<double>(4), s.x.at<double>(5));
    const double vn = Len3(v);
    const double vmax = std::max(0.2, g_predict_max_speed);
    if (vn > vmax) {
        v = v * (vmax / vn);
        s.x.at<double>(3) = v[0];
        s.x.at<double>(4) = v[1];
        s.x.at<double>(5) = v[2];
    }

    if (std::isnan(s.x.at<double>(0)) || std::isnan(s.P.at<double>(0, 0)))
        s.init = false;
}

static cv::Vec3d TrackArmorPos(const ArmorTrack3D& s, double) {
    return cv::Vec3d(s.x.at<double>(0), s.x.at<double>(1), s.x.at<double>(2));
}

static cv::Vec3d TrackArmorPosAt(const ArmorTrack3D& s, double t, double& theta_out) {
    const double th0 = s.x.at<double>(6);
    const double th1 = WrapPi3(th0 + s.x.at<double>(7) * t);
    theta_out = th1;
    const cv::Vec3d u0 = s.e1 * std::cos(th0) + s.e2 * std::sin(th0);
    const cv::Vec3d u1 = s.e1 * std::cos(th1) + s.e2 * std::sin(th1);
    return cv::Vec3d(s.x.at<double>(0) + s.x.at<double>(3) * t,
                     s.x.at<double>(1) + s.x.at<double>(4) * t,
                     s.x.at<double>(2) + s.x.at<double>(5) * t) +
           std::max(0.06, std::min(0.35, s.radius)) * (u1 - u0);
}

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

static cv::Vec3d AimCompensation3(const cv::Vec3d& up, double t_hit) {
    if (!g_ballistic_enable) return cv::Vec3d(0.0, 0.0, 0.0);
    return Unit3(up) * (0.5 * g_ballistic_g * t_hit * t_hit);
}

static bool EstimateHit3(const ArmorTrack3D& s, const cv::Vec3d& cam_F,
                         double& t_hit, cv::Vec3d& p_hit, double& theta_hit,
                         double latency = 0.0) {
    const double X = g_bullet_speed;
    if (X < 1e-3) return false;

    ArmorTrack3D s2 = s;
    double vx = s2.x.at<double>(3), vy = s2.x.at<double>(4), vz = s2.x.at<double>(5);
    // 3 帧后已经有 v；之前用 10 帧会把前 0.1~0.3 s 的预测强制成"静止"，
    // 看起来就是预测点滞后。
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
    // 图像检测是“过去”的：从 detection 到 solution/执行还有处理延迟。
    // 只按 t 外推会稳定地落在真实命中点后方；把这段延迟加进预测时间。
    const double t_lead = t + std::max(0.0, latency);
    if (t_lead > g_aim_max_flight) return false;
    cv::Vec3d p = TrackArmorPosAt(s2, t_lead, th);

    p += AimCompensation3(s.up, t_lead);
    t_hit = t_lead;
    p_hit = p;
    theta_hit = th;
    return true;
}

static void StorePrediction(const PredictionFrame& pf) {
    lock_guard<mutex> lock(g_pred_mutex);
    g_prediction = pf;
}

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

        // PnP z may point into the car. The state is the board center p,
        // and theta is the outward normal, so force theta toward the camera.
        const cv::Vec3d u_theta = e1 * std::cos(o.theta) + e2 * std::sin(o.theta);
        if (u_theta.dot(cam_F - o.p_F) < 0.0)
            o.theta = WrapPi3(o.theta + CV_PI);

        ++pf.pnp_ok;
        obs.push_back(o);
    }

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
            // theta+π 去匹配。否则会把同一块板配到"背面"，θ 翻 180°，
            // ω 符号和 TF 旋转方向都会跟着左右切换。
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
            // 保持观测 theta 的外法线方向；不再为了贴近 track 而 +π。
            // 那一步会把 outward 的 θ 翻成 inward，track 的 ω 符号也随之反相。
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
                TrackReset(t, o.p_F, o.theta, stamp, true, true);
                ++pf.resets;
                if (board_switch) ++pf.switches;
            } else if (outlier) {
                TrackReset(t, o.p_F, o.theta, stamp, true, false);
                ++pf.resets;
            } else {
                if (std::fabs(dth) > g_theta_gate) ++pf.yaw_skips;
                TrackUpdate(t, o.p_F, o.theta, stamp);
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

    // 自动补 detection 时间戳到回调时间的延迟；再加可调的固定延迟。
    // 只接受 0~0.2 s，防止 bag 的 header 时间和墙钟不一致时把预测甩飞。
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
        ap.radius = t.radius;
        ap.updates = t.updates;
        ap.distance = Len3(p_now_F - cam_F);
        ap.v = cv::Vec3d(t.x.at<double>(3), t.x.at<double>(4), t.x.at<double>(5));

        if (std::fabs(t.x.at<double>(7)) > 0.05) {
            const double th0 = t.x.at<double>(6);
            const double th1 = th0 + t.x.at<double>(7) * 0.10;
            const cv::Vec3d u0 = t.e1 * std::cos(th0) + t.e2 * std::sin(th0);
            const cv::Vec3d u1 = t.e1 * std::cos(th1) + t.e2 * std::sin(th1);
            const cv::Vec3d p_rot_F = p_now_F + (u1 - u0) * t.radius;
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
                // TF 是姿态帧，x 轴必须连续。不要拿 sign(omega) 翻 x：
                // ω 在 0 附近抖一下，整个子坐标系就绕 z 转 180°，rviz 里看起来
                // 就是左右切换。旋转方向看 theta/omega 或图中的 ROT 箭头。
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
    StorePrediction(pf);
}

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

static void DrawPrediction(const PredictionFrame& pf, cv::Mat& img) {
    if (img.empty()) return;

    cv::putText(img,
                cv::format("SOLUTION_YOLO_TEST frame=%d filter=%s TF=%d cam=%d enabled=%d tracks=%zu",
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

static PredictionFrame GetLatestPrediction() {
    lock_guard<mutex> lock(g_pred_mutex);
    return g_prediction;
}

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

static void cfgCallback(detection_node::detectionConfig& cfg, uint32_t) {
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

static void DetectionCallback(const detection_node::ArmorDetection::ConstPtr& msg) {
    DetectionFrame f;
    f.header = msg->header;
    f.received = ros::Time::now();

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

static void ImageCallback(const sensor_msgs::CompressedImage::ConstPtr& msg) {
    if (!g_pre_debug_enable) return;
    if (g_pub_debug.getNumSubscribers() == 0) return;

    const ros::Time stamp = msg->header.stamp.isZero() ? ros::Time::now()
                                                       : msg->header.stamp;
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
    img.encoding = sensor_msgs::image_encodings::BGR8;
    img.image = out;
    g_pub_debug.publish(img.toImageMsg());
}

int main(int argc, char** argv) {
    ros::init(argc, argv, kNodeName);
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    pnh.param("image_topic", g_image_topic, string(kImageTopic));
    if (g_image_topic.empty()) g_image_topic = kImageTopic;

    dynamic_reconfigure::Server<detection_node::detectionConfig> server;
    server.setCallback([](detection_node::detectionConfig& cfg, uint32_t level) {
        cfgCallback(cfg, level);
    });

    g_pub_debug = nh.advertise<sensor_msgs::Image>(kDebugTopic, 1);

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);
    g_tf_buffer = &tf_buffer;

    tf2_ros::TransformBroadcaster tf_broadcaster;
    g_tf_broadcaster = &tf_broadcaster;

    ros::Subscriber sub_det = nh.subscribe(kDetectionTopic, 10, DetectionCallback);
    ros::Subscriber sub_cam = nh.subscribe(kCameraInfoTopic, 1, CameraInfoCallback);
    ros::Subscriber sub_img = nh.subscribe(g_image_topic, 1, ImageCallback);
    (void)sub_det;
    (void)sub_cam;
    (void)sub_img; 

    ros::spin();
    return 0;
}
