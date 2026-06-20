/**
 * ArUco 6DOF 遥操作位姿输出系统 (ROS2 Node)
 * 
 * 使用 RealSense 深度相机 + ArUco 标记实现:
 * - 4个角落 ArUco (ID 0-3) 建立世界坐标系
 * - 1个运动 ArUco (ID 4) 输出 6DOF 位姿增量
 * - 通过 ROS2 TwistStamped 话题发送增量, 驱动 MoveIt Servo
 * 
 * OpenCV 4.13+ 新 ArUco API (cv::aruco::ArucoDetector)
 * 
 * ROS2 话题:
 *   /aruco_teleop/delta_twist_cmds  (geometry_msgs/TwistStamped)  增量速度
 *   /aruco_teleop/current_pose      (geometry_msgs/PoseStamped)   绝对位姿
 *   /aruco_teleop/status            (std_msgs/String)             状态信息
 * 
 * 按键:
 *   [r] - 重置参考位姿 (当前位姿作为零位)
 *   [f] - 冻结/解冻参考系更新
 *   [+/-] - 调节滤波系数 α
 *   [c] - 清除轨迹
 *   [q/ESC] - 退出
 */

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>
#include <opencv2/calib3d.hpp>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <foxglove/websocket/server_factory.hpp>
#include <foxglove/websocket/websocket_notls.hpp>
#include <nlohmann/json.hpp>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>

#include <iostream>
#include <iomanip>
#include <array>
#include <deque>
#include <cmath>
#include <algorithm>
#include <thread>
#include <chrono>
#include <atomic>

using json = nlohmann::json;
using ConnHandle = websocketpp::connection_hdl;

// ============================================================
// 配置参数
// ============================================================
struct TeleopConfig {
    // ArUco 参数
    std::array<int, 4> corner_ids = {11, 12, 17, 16};  // 角落 marker ID: 左下, 右下, 右上, 左上
    int moving_id = 20;                                // 运动 marker ID
    float marker_size = 0.058f;                      // marker 尺寸 (米): 58mm

    // 相机参数
    int width = 640;
    int height = 480;
    int fps = 30;

    // 滤波参数
    float filter_alpha = 0.4f;        // 低通滤波系数 (0~1, 越小越平滑)
    float deadzone_pos = 0.0005f;     // 位置死区 0.5mm
    float deadzone_rot = 0.005f;      // 旋转死区 ~0.3°

    // 曝光参数
    float exposure = 250.0f;
    float gain = 25.0f;
    float white_balance = 4600.0f;

    // ROS2 遥操作安全参数
    float scale_factor = 3.0f;        // 位移缩放比例 (ArUco → 机械臂) [放大10x, 让运动更明显]
    float max_delta_pos = 0.015f;     // 单帧最大位移 15mm (放宽, 减少丢弃)
    float max_delta_rot = 0.15f;      // 单帧最大旋转 ~8.6° (放宽, 减少丢弃)
    int timeout_ms = 200;             // 超时停止阈值 (ms)
    std::string command_frame = "base_link"; // 指令参考坐标系
};

// ============================================================
// 6DOF 位姿结构
// ============================================================
struct Pose6D {
    Eigen::Vector3d position;       // x, y, z (米)
    Eigen::Quaterniond orientation; // 四元数
    bool valid = false;

    Pose6D() : position(Eigen::Vector3d::Zero()), 
               orientation(Eigen::Quaterniond::Identity()), 
               valid(false) {}

    // 从 OpenCV rvec, tvec 构造
    static Pose6D fromRvecTvec(const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
        Pose6D p;
        p.position = Eigen::Vector3d(tvec[0], tvec[1], tvec[2]);

        // rvec → 旋转矩阵 → 四元数
        cv::Mat R_cv;
        cv::Rodrigues(rvec, R_cv);
        Eigen::Matrix3d R;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                R(i, j) = R_cv.at<double>(i, j);
        p.orientation = Eigen::Quaterniond(R).normalized();
        p.valid = true;
        return p;
    }

    // 获取欧拉角 (roll, pitch, yaw) 单位: 度
    Eigen::Vector3d eulerDegrees() const {
        Eigen::Vector3d euler = orientation.toRotationMatrix().eulerAngles(0, 1, 2);
        return euler * 180.0 / M_PI;
    }

    // 获取旋转矩阵
    Eigen::Matrix3d rotationMatrix() const {
        return orientation.toRotationMatrix();
    }
};

// ============================================================
// 位姿增量
// ============================================================
struct PoseIncrement {
    Eigen::Vector3d delta_pos;   // dx, dy, dz (米)
    Eigen::Vector3d delta_euler; // droll, dpitch, dyaw (弧度)
    bool valid = false;

    PoseIncrement() : delta_pos(Eigen::Vector3d::Zero()),
                      delta_euler(Eigen::Vector3d::Zero()),
                      valid(false) {}
};

// ============================================================
// 用 solvePnP 估计单个 marker 位姿 (替代已废弃的 estimatePoseSingleMarkers)
// ============================================================
bool estimateMarkerPose(const std::vector<cv::Point2f>& corners,
                        float marker_size,
                        const cv::Mat& camera_matrix,
                        const cv::Mat& dist_coeffs,
                        cv::Vec3d& rvec, cv::Vec3d& tvec) {
    // marker 四个角在物体坐标系中的位置 (marker中心为原点)
    float half = marker_size / 2.0f;
    std::vector<cv::Point3f> obj_points = {
        {-half,  half, 0},  // 左上
        { half,  half, 0},  // 右上
        { half, -half, 0},  // 右下
        {-half, -half, 0}   // 左下
    };

    return cv::solvePnP(obj_points, corners, camera_matrix, dist_coeffs,
                         rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE);
}

// ============================================================
// 参考坐标系管理
// ============================================================
class ReferenceFrame {
public:
    ReferenceFrame() : valid_(false) {}

    /**
     * 从角落 markers 的 3D 位置更新参考坐标系
     * @param corners_3d 4个角落的3D坐标 (相机系)
     * @param visible    每个角落是否可见
     */
    bool update(const std::array<Eigen::Vector3d, 4>& corners_3d,
                const std::array<bool, 4>& visible) {
        
        int visible_count = 0;
        for (auto v : visible) if (v) visible_count++;

        if (visible_count < 2) {
            return valid_;
        }

        // 存储可见角落位置
        for (int i = 0; i < 4; i++) {
            if (visible[i]) {
                last_corners_[i] = corners_3d[i];
                corner_seen_[i] = true;
            }
        }

        // 检查是否所有角落至少被看到过一次
        bool all_seen = true;
        for (auto s : corner_seen_) if (!s) all_seen = false;
        if (!all_seen && visible_count < 4) return valid_;

        // 构建坐标系:
        // Origin = marker 0, X → marker 1, Y → marker 3
        Eigen::Vector3d origin = last_corners_[0];
        Eigen::Vector3d x_raw = last_corners_[1] - last_corners_[0];
        Eigen::Vector3d y_raw = last_corners_[3] - last_corners_[0];

        Eigen::Vector3d x_axis = x_raw.normalized();
        Eigen::Vector3d z_axis = x_axis.cross(y_raw).normalized(); // 平面法向量
        Eigen::Vector3d y_axis = z_axis.cross(x_axis).normalized(); // 正交化

        // world→cam 变换矩阵
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block<3, 1>(0, 0) = x_axis;
        T.block<3, 1>(0, 1) = y_axis;
        T.block<3, 1>(0, 2) = z_axis;
        T.block<3, 1>(0, 3) = origin;

        T_world2cam_ = T;
        T_cam2world_ = T.inverse();

        ref_width_ = x_raw.norm();
        ref_height_ = y_raw.norm();

        valid_ = true;
        return true;
    }

    // 将相机坐标系中的位姿变换到世界坐标系
    Pose6D transformToWorld(const Pose6D& pose_cam) const {
        if (!valid_ || !pose_cam.valid) return Pose6D();

        Pose6D pose_world;

        // 位置变换
        Eigen::Vector4d p_cam(pose_cam.position[0], pose_cam.position[1], 
                               pose_cam.position[2], 1.0);
        Eigen::Vector4d p_world = T_cam2world_ * p_cam;
        pose_world.position = p_world.head<3>();

        // 姿态变换
        Eigen::Matrix3d R_cam2world = T_cam2world_.block<3, 3>(0, 0);
        Eigen::Matrix3d R_marker_cam = pose_cam.orientation.toRotationMatrix();
        Eigen::Matrix3d R_marker_world = R_cam2world * R_marker_cam;
        pose_world.orientation = Eigen::Quaterniond(R_marker_world).normalized();

        pose_world.valid = true;
        return pose_world;
    }

    bool isValid() const { return valid_; }
    double refWidth() const { return ref_width_; }
    double refHeight() const { return ref_height_; }

    // 获取世界坐标系原点和轴在相机坐标系中的位置 (用于可视化)
    Eigen::Vector3d origin() const { return T_world2cam_.block<3, 1>(0, 3); }
    Eigen::Vector3d xAxis() const { return T_world2cam_.block<3, 1>(0, 0); }
    Eigen::Vector3d yAxis() const { return T_world2cam_.block<3, 1>(0, 1); }
    Eigen::Vector3d zAxis() const { return T_world2cam_.block<3, 1>(0, 2); }
    const Eigen::Matrix4d& camToWorld() const { return T_cam2world_; }

private:
    Eigen::Matrix4d T_world2cam_;
    Eigen::Matrix4d T_cam2world_;
    std::array<Eigen::Vector3d, 4> last_corners_;
    std::array<bool, 4> corner_seen_ = {false, false, false, false};
    bool valid_;
    double ref_width_ = 0, ref_height_ = 0;
};

// ============================================================
// 位姿追踪器 (含增量计算和滤波)
// ============================================================
class PoseTracker {
public:
    PoseTracker(float alpha, float deadzone_pos, float deadzone_rot)
        : alpha_(alpha), deadzone_pos_(deadzone_pos), deadzone_rot_(deadzone_rot) {}

    PoseIncrement update(const Pose6D& new_pose) {
        PoseIncrement inc;

        if (!new_pose.valid) {
            lost_count_++;
            return inc;
        }
        lost_count_ = 0;

        // 滤波当前位姿
        if (!filtered_valid_) {
            filtered_pose_ = new_pose;
            filtered_valid_ = true;
            if (has_reference_) {
                inc = computeIncrement(new_pose);
            }
            prev_pose_ = new_pose;
            return inc;
        }

        // 一阶低通滤波 - 位置
        filtered_pose_.position = alpha_ * new_pose.position + 
                                   (1.0 - alpha_) * filtered_pose_.position;

        // 四元数 SLERP 滤波 - 姿态
        filtered_pose_.orientation = filtered_pose_.orientation.slerp(alpha_, new_pose.orientation);
        filtered_pose_.valid = true;

        // 计算增量
        if (has_reference_) {
            inc = computeIncrement(filtered_pose_);
        }

        prev_pose_ = filtered_pose_;
        return inc;
    }

    void resetReference() {
        if (filtered_valid_) {
            reference_pose_ = filtered_pose_;
            has_reference_ = true;
            std::cout << "\n>>> 参考位姿已重置" << std::endl;
        }
    }

    void setAlpha(float a) { alpha_ = std::clamp(a, 0.05f, 0.95f); }
    float getAlpha() const { return alpha_; }

    const Pose6D& filteredPose() const { return filtered_pose_; }
    bool hasReference() const { return has_reference_; }
    int lostCount() const { return lost_count_; }

    // 获取相对于参考位姿的绝对偏移
    Pose6D getRelativePose() const {
        if (!has_reference_ || !filtered_valid_) return Pose6D();
        Pose6D rel;
        rel.position = filtered_pose_.position - reference_pose_.position;
        rel.orientation = reference_pose_.orientation.inverse() * filtered_pose_.orientation;
        rel.valid = true;
        return rel;
    }

private:
    PoseIncrement computeIncrement(const Pose6D& current) {
        PoseIncrement inc;
        
        inc.delta_pos = current.position - prev_pose_.position;

        Eigen::Quaterniond dq = prev_pose_.orientation.inverse() * current.orientation;
        Eigen::AngleAxisd aa(dq);
        inc.delta_euler = aa.axis() * aa.angle();

        // 死区
        if (inc.delta_pos.norm() < deadzone_pos_) {
            inc.delta_pos.setZero();
        }
        if (inc.delta_euler.norm() < deadzone_rot_) {
            inc.delta_euler.setZero();
        }

        inc.valid = true;
        return inc;
    }

    float alpha_;
    float deadzone_pos_;
    float deadzone_rot_;

    Pose6D filtered_pose_;
    Pose6D prev_pose_;
    Pose6D reference_pose_;
    bool filtered_valid_ = false;
    bool has_reference_ = false;
    int lost_count_ = 0;
};

// ============================================================
// 3D点投影到像素坐标 (用于可视化)
// ============================================================
cv::Point2d projectPoint(const Eigen::Vector3d& pt3d, const cv::Mat& camera_matrix) {
    double fx = camera_matrix.at<double>(0, 0);
    double fy = camera_matrix.at<double>(1, 1);
    double cx = camera_matrix.at<double>(0, 2);
    double cy = camera_matrix.at<double>(1, 2);
    
    if (pt3d[2] < 0.001) return cv::Point2d(-1, -1);
    double u = fx * pt3d[0] / pt3d[2] + cx;
    double v = fy * pt3d[1] / pt3d[2] + cy;
    return cv::Point2d(u, v);
}

// ============================================================
// 可视化器
// ============================================================
class Visualizer {
public:
    void drawReferenceFrame(cv::Mat& img, const ReferenceFrame& ref,
                            const cv::Mat& camera_matrix, float axis_len = 0.08f) {
        if (!ref.isValid()) return;

        Eigen::Vector3d o = ref.origin();
        Eigen::Vector3d x_end = o + ref.xAxis() * axis_len;
        Eigen::Vector3d y_end = o + ref.yAxis() * axis_len;
        Eigen::Vector3d z_end = o + ref.zAxis() * axis_len;

        cv::Point2d o_px = projectPoint(o, camera_matrix);
        cv::Point2d x_px = projectPoint(x_end, camera_matrix);
        cv::Point2d y_px = projectPoint(y_end, camera_matrix);
        cv::Point2d z_px = projectPoint(z_end, camera_matrix);

        // X=红, Y=绿, Z=蓝
        cv::arrowedLine(img, o_px, x_px, cv::Scalar(0, 0, 255), 3, cv::LINE_AA);
        cv::arrowedLine(img, o_px, y_px, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);
        cv::arrowedLine(img, o_px, z_px, cv::Scalar(255, 0, 0), 3, cv::LINE_AA);

        cv::putText(img, "X", x_px, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 2);
        cv::putText(img, "Y", y_px, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 2);
        cv::putText(img, "Z", z_px, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 0), 2);
    }

    void drawMovingMarkerInfo(cv::Mat& img, const Pose6D& pose_world,
                               const PoseIncrement& inc, const Pose6D& rel_pose) {
        int y_offset = 30;

        cv::putText(img, "=== ArUco 6DOF Teleop ===", cv::Point(10, y_offset),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        y_offset += 30;

        if (pose_world.valid) {
            std::ostringstream pos_ss;
            pos_ss << std::fixed << std::setprecision(1)
                   << "Pos(mm): X=" << pose_world.position[0] * 1000
                   << " Y=" << pose_world.position[1] * 1000
                   << " Z=" << pose_world.position[2] * 1000;
            cv::putText(img, pos_ss.str(), cv::Point(10, y_offset),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
            y_offset += 25;

            Eigen::Vector3d euler = pose_world.eulerDegrees();
            std::ostringstream rot_ss;
            rot_ss << std::fixed << std::setprecision(1)
                   << "Rot(deg): R=" << euler[0]
                   << " P=" << euler[1]
                   << " Y=" << euler[2];
            cv::putText(img, rot_ss.str(), cv::Point(10, y_offset),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
            y_offset += 25;
        }

        if (rel_pose.valid) {
            std::ostringstream rel_ss;
            rel_ss << std::fixed << std::setprecision(1)
                   << "Rel(mm): dX=" << rel_pose.position[0] * 1000
                   << " dY=" << rel_pose.position[1] * 1000
                   << " dZ=" << rel_pose.position[2] * 1000;
            cv::putText(img, rel_ss.str(), cv::Point(10, y_offset),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);
            y_offset += 25;

            Eigen::Vector3d rel_euler = rel_pose.eulerDegrees();
            std::ostringstream rel_rot_ss;
            rel_rot_ss << std::fixed << std::setprecision(1)
                       << "Rel(deg): dR=" << rel_euler[0]
                       << " dP=" << rel_euler[1]
                       << " dY=" << rel_euler[2];
            cv::putText(img, rel_rot_ss.str(), cv::Point(10, y_offset),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);
            y_offset += 25;
        }

        if (inc.valid) {
            std::ostringstream inc_ss;
            inc_ss << std::fixed << std::setprecision(2)
                   << "Inc(mm): " << inc.delta_pos[0] * 1000
                   << ", " << inc.delta_pos[1] * 1000
                   << ", " << inc.delta_pos[2] * 1000;
            cv::putText(img, inc_ss.str(), cv::Point(10, y_offset),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1);
        }
    }

    void drawStatus(cv::Mat& img, float alpha, bool ref_valid, bool ref_frozen,
                    bool has_ref, int corner_count, int lost_count) {
        int y_base = img.rows - 20;

        std::ostringstream alpha_ss;
        alpha_ss << "alpha=" << std::fixed << std::setprecision(2) << alpha;
        cv::putText(img, alpha_ss.str(), cv::Point(10, y_base),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(180, 180, 180), 1);

        std::string ref_status = ref_valid ? 
            (ref_frozen ? "REF: FROZEN" : "REF: OK") : "REF: NONE";
        cv::Scalar ref_color = ref_valid ? 
            (ref_frozen ? cv::Scalar(0, 200, 255) : cv::Scalar(0, 255, 0)) : cv::Scalar(0, 0, 255);
        cv::putText(img, ref_status, cv::Point(150, y_base),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, ref_color, 1);

        std::string corner_str = "Corners: " + std::to_string(corner_count) + "/4";
        cv::putText(img, corner_str, cv::Point(300, y_base),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(180, 180, 180), 1);

        std::string ref_pose_str = has_ref ? "ZERO SET" : "[r] to set zero";
        cv::Scalar ref_pose_color = has_ref ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
        cv::putText(img, ref_pose_str, cv::Point(450, y_base),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, ref_pose_color, 1);

        if (lost_count > 0) {
            std::string lost_str = "LOST: " + std::to_string(lost_count);
            cv::putText(img, lost_str, cv::Point(img.cols - 120, 30),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);
        }
    }

    void addTrajectoryPoint(const cv::Point2d& pt) {
        trajectory_.push_back(pt);
        if (trajectory_.size() > max_trail_) {
            trajectory_.pop_front();
        }
    }

    void drawTrajectory(cv::Mat& img) {
        for (size_t i = 1; i < trajectory_.size(); i++) {
            float ratio = static_cast<float>(i) / trajectory_.size();
            int alpha_val = static_cast<int>(255 * ratio);
            cv::Scalar color(alpha_val, 255 - alpha_val / 2, 0);
            cv::line(img, trajectory_[i-1], trajectory_[i], color, 2, cv::LINE_AA);
        }
    }

    void clearTrajectory() { trajectory_.clear(); }

private:
    std::deque<cv::Point2d> trajectory_;
    size_t max_trail_ = 200;
};

// ============================================================
// 深度融合: 用 RealSense 深度修正位置
// ============================================================
Eigen::Vector3d getDepthPosition(const std::vector<cv::Point2f>& corners,
                                  const rs2::depth_frame& depth_frame,
                                  const rs2_intrinsics& intrinsics) {
    // 计算 marker 中心像素
    float cx = 0, cy = 0;
    for (const auto& c : corners) {
        cx += c.x;
        cy += c.y;
    }
    cx /= corners.size();
    cy /= corners.size();

    // 在中心区域采样多个深度值取中值
    std::vector<float> depths;
    int sample_range = 3;
    for (int dy = -sample_range; dy <= sample_range; dy++) {
        for (int dx = -sample_range; dx <= sample_range; dx++) {
            int px = static_cast<int>(cx) + dx;
            int py = static_cast<int>(cy) + dy;
            if (px >= 0 && px < depth_frame.get_width() &&
                py >= 0 && py < depth_frame.get_height()) {
                float d = depth_frame.get_distance(px, py);
                if (d > 0.05f && d < 2.0f) {
                    depths.push_back(d);
                }
            }
        }
    }

    if (depths.empty()) {
        return Eigen::Vector3d(0, 0, 0);
    }

    std::sort(depths.begin(), depths.end());
    float median_depth = depths[depths.size() / 2];

    float pixel[2] = {cx, cy};
    float point[3];
    rs2_deproject_pixel_to_point(point, &intrinsics, pixel, median_depth);

    return Eigen::Vector3d(point[0], point[1], point[2]);
}

// ============================================================
// Foxglove WebSocket 桥接
// ============================================================
class FoxgloveBridge {
public:
    FoxgloveBridge() {
        foxglove::ServerOptions options;
        options.capabilities = {};
        options.supportedEncodings = {"json"};
        options.metadata = {{"description", "ArUco 6DOF Teleop"}};
        options.sessionId = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());

        auto logHandler = [](foxglove::WebSocketLogLevel level, char const* msg) {
            if (level >= foxglove::WebSocketLogLevel::Error) {
                std::cerr << "[Foxglove] " << msg << std::endl;
            }
        };

        server_ = foxglove::ServerFactory::createServer<ConnHandle>(
            "ArUco Teleop", logHandler, options);

        foxglove::ServerHandlers<ConnHandle> handlers;
        handlers.subscribeHandler = [&](foxglove::ChannelId chanId, ConnHandle) {
            subscribed_channels_.insert(chanId);
        };
        handlers.unsubscribeHandler = [&](foxglove::ChannelId chanId, ConnHandle) {
            subscribed_channels_.erase(chanId);
        };
        server_->setHandlers(std::move(handlers));
    }

    void start(uint16_t port = 8765) {
        // 注册 SceneUpdate channel
        foxglove::ChannelWithoutId scene_ch;
        scene_ch.topic = "/aruco_scene";
        scene_ch.encoding = "json";
        scene_ch.schemaName = "foxglove.SceneUpdate";
        scene_ch.schema = "";
        scene_ch.schemaEncoding = "jsonschema";

        auto channel_ids = server_->addChannels({scene_ch});
        scene_channel_id_ = channel_ids[0];

        server_->start("0.0.0.0", port);
        std::cout << "Foxglove WebSocket 服务器已启动: ws://0.0.0.0:" << port << std::endl;
    }

    void stop() {
        server_->stop();
    }

    /**
     * 发送场景更新到 Foxglove
     * 内容: 所有检测到的marker + 角落连线 + 坐标轴
     */
    void sendSceneUpdate(
        const std::vector<int>& marker_ids,
        const std::vector<cv::Vec3d>& rvecs,
        const std::vector<cv::Vec3d>& tvecs,
        const std::array<Eigen::Vector3d, 4>& corner_positions,
        const std::array<bool, 4>& corner_visible,
        const ReferenceFrame& ref_frame,
        const TeleopConfig& config)
    {
        // 调试: 每100帧打印一次
        static int frame_count = 0;
        frame_count++;

        auto now = std::chrono::system_clock::now();
        auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch()).count();
        uint32_t sec = static_cast<uint32_t>(ns / 1000000000LL);
        uint32_t nsec = static_cast<uint32_t>(ns % 1000000000LL);

        json timestamp = {{"sec", sec}, {"nsec", nsec}};
        json entities = json::array();

        bool use_world = ref_frame.isValid();
        std::string frame_id = use_world ? "aruco_world" : "aruco_cam";

        // --- 1. 渲染每个检测到的 marker ---
        for (size_t i = 0; i < marker_ids.size(); i++) {
            int id = marker_ids[i];
            auto& tvec = tvecs[i];
            auto& rvec = rvecs[i];

            // 相机坐标系下的位姿
            Pose6D pose_cam = Pose6D::fromRvecTvec(rvec, tvec);

            // 变换到世界坐标系 (如果可用)
            Eigen::Vector3d pos;
            Eigen::Quaterniond q;
            if (use_world) {
                Pose6D pose_w = ref_frame.transformToWorld(pose_cam);
                pos = pose_w.position;
                q = pose_w.orientation;
            } else {
                pos = pose_cam.position;
                q = pose_cam.orientation;
            }

            // 判断颜色: 角落=绿, 运动=红, 其他=蓝
            json color;
            bool is_corner = false;
            for (int c = 0; c < 4; c++) {
                if (id == config.corner_ids[c]) { is_corner = true; break; }
            }
            if (is_corner) {
                color = {{"r", 0.2}, {"g", 0.8}, {"b", 0.2}, {"a", 0.8}};
            } else if (id == config.moving_id) {
                color = {{"r", 1.0}, {"g", 0.2}, {"b", 0.2}, {"a", 0.9}};
            } else {
                color = {{"r", 0.3}, {"g", 0.5}, {"b", 1.0}, {"a", 0.8}};
            }

            json entity;
            entity["timestamp"] = timestamp;
            entity["frame_id"] = frame_id;
            entity["id"] = "marker_" + std::to_string(id);
            entity["lifetime"] = {{"sec", 0}, {"nsec", 200000000}};
            entity["frame_locked"] = true;
            entity["metadata"] = json::array();
            entity["spheres"] = json::array();
            entity["cylinders"] = json::array();
            entity["triangles"] = json::array();
            entity["models"] = json::array();
            entity["lines"] = json::array();

            // 方块
            json cube;
            cube["pose"] = {
                {"position", {{"x", pos[0]}, {"y", pos[1]}, {"z", pos[2]}}},
                {"orientation", {{"x", q.x()}, {"y", q.y()}, {"z", q.z()}, {"w", q.w()}}}
            };
            cube["size"] = {{"x", config.marker_size}, {"y", config.marker_size}, {"z", 0.002}};
            cube["color"] = color;
            entity["cubes"] = {cube};

            // 坐标轴箭头
            json arrows = json::array();
            float axis_len = config.marker_size * 0.7f;
            Eigen::Matrix3d R_marker = q.toRotationMatrix();
            Eigen::Vector3d ax = R_marker.col(0), ay = R_marker.col(1), az = R_marker.col(2);

            auto makeArrow = [&](const Eigen::Vector3d& dir, json col) -> json {
                json arrow;
                Eigen::Quaterniond aq = Eigen::Quaterniond::FromTwoVectors(
                    Eigen::Vector3d(1, 0, 0), dir.normalized());
                arrow["pose"] = {
                    {"position", {{"x", pos[0]}, {"y", pos[1]}, {"z", pos[2]}}},
                    {"orientation", {{"x", aq.x()}, {"y", aq.y()}, {"z", aq.z()}, {"w", aq.w()}}}
                };
                arrow["shaft_length"] = axis_len * 0.75;
                arrow["shaft_diameter"] = 0.002;
                arrow["head_length"] = axis_len * 0.25;
                arrow["head_diameter"] = 0.005;
                arrow["color"] = col;
                return arrow;
            };
            arrows.push_back(makeArrow(ax, {{"r",1},{"g",0},{"b",0},{"a",1}}));
            arrows.push_back(makeArrow(ay, {{"r",0},{"g",1},{"b",0},{"a",1}}));
            arrows.push_back(makeArrow(az, {{"r",0},{"g",0},{"b",1},{"a",1}}));
            entity["arrows"] = arrows;

            // ID 文字标签
            json text;
            text["pose"] = {
                {"position", {{"x", pos[0]}, {"y", pos[1] - config.marker_size * 0.8}, {"z", pos[2]}}},
                {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}
            };
            text["billboard"] = true;
            text["font_size"] = 16.0;
            text["scale_invariant"] = true;
            text["color"] = {{"r", 1.0}, {"g", 1.0}, {"b", 0.0}, {"a", 1.0}};
            text["text"] = "ID " + std::to_string(id);
            entity["texts"] = {text};

            entities.push_back(entity);
        }

        // --- 2. 矩形连线 (角落 0→1→2→3→0) ---
        {
            int visible_count = 0;
            for (auto v : corner_visible) if (v) visible_count++;

            if (visible_count >= 2) {
                json line_entity;
                line_entity["timestamp"] = timestamp;
                line_entity["frame_id"] = frame_id;
                line_entity["id"] = "reference_rect";
                line_entity["lifetime"] = {{"sec", 0}, {"nsec", 200000000}};
                line_entity["frame_locked"] = true;
                line_entity["metadata"] = json::array();
                line_entity["arrows"] = json::array();
                line_entity["cubes"] = json::array();
                line_entity["spheres"] = json::array();
                line_entity["cylinders"] = json::array();
                line_entity["triangles"] = json::array();
                line_entity["texts"] = json::array();
                line_entity["models"] = json::array();

                json line;
                line["type"] = 1; // LINE_LOOP
                line["pose"] = {
                    {"position", {{"x", 0}, {"y", 0}, {"z", 0}}},
                    {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}
                };
                line["thickness"] = 0.003;
                line["scale_invariant"] = false;
                line["color"] = {{"r", 0.0}, {"g", 1.0}, {"b", 0.5}, {"a", 1.0}};

                json points = json::array();
                int order[] = {0, 1, 2, 3};
                for (int idx : order) {
                    if (corner_visible[idx]) {
                        Eigen::Vector3d p;
                        if (use_world) {
                            Eigen::Vector4d p_cam(corner_positions[idx][0],
                                                  corner_positions[idx][1],
                                                  corner_positions[idx][2], 1.0);
                            Eigen::Vector4d p_w = ref_frame.camToWorld() * p_cam;
                            p = p_w.head<3>();
                        } else {
                            p = corner_positions[idx];
                        }
                        points.push_back({{"x", p[0]}, {"y", p[1]}, {"z", p[2]}});
                    }
                }
                line["points"] = points;
                line["colors"] = json::array();
                line["indices"] = json::array();

                line_entity["lines"] = {line};
                entities.push_back(line_entity);
            }
        }

        // --- 3. 世界坐标轴 ---
        if (use_world) {
            json axis_entity;
            axis_entity["timestamp"] = timestamp;
            axis_entity["frame_id"] = frame_id;
            axis_entity["id"] = "world_axes";
            axis_entity["lifetime"] = {{"sec", 0}, {"nsec", 200000000}};
            axis_entity["frame_locked"] = true;
            axis_entity["metadata"] = json::array();
            axis_entity["cubes"] = json::array();
            axis_entity["spheres"] = json::array();
            axis_entity["cylinders"] = json::array();
            axis_entity["triangles"] = json::array();
            axis_entity["models"] = json::array();
            axis_entity["lines"] = json::array();

            // 世界坐标系下 原点=(0,0,0), 轴=标准XYZ
            float axis_len = 0.12f;
            auto makeArrow = [&](const Eigen::Vector3d& dir, json color) -> json {
                json arrow;
                Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(
                    Eigen::Vector3d(1, 0, 0), dir.normalized());
                arrow["pose"] = {
                    {"position", {{"x", 0}, {"y", 0}, {"z", 0}}},
                    {"orientation", {{"x", q.x()}, {"y", q.y()}, {"z", q.z()}, {"w", q.w()}}}
                };
                arrow["shaft_length"] = axis_len * 0.8;
                arrow["shaft_diameter"] = 0.005;
                arrow["head_length"] = axis_len * 0.2;
                arrow["head_diameter"] = 0.01;
                arrow["color"] = color;
                return arrow;
            };

            json arrows = json::array();
            arrows.push_back(makeArrow(Eigen::Vector3d(1,0,0), {{"r",1},{"g",0},{"b",0},{"a",1}}));
            arrows.push_back(makeArrow(Eigen::Vector3d(0,1,0), {{"r",0},{"g",1},{"b",0},{"a",1}}));
            arrows.push_back(makeArrow(Eigen::Vector3d(0,0,1), {{"r",0},{"g",0},{"b",1},{"a",1}}));
            axis_entity["arrows"] = arrows;

            // 原点标签
            json text;
            text["pose"] = {
                {"position", {{"x", 0}, {"y", 0}, {"z", 0.05}}},
                {"orientation", {{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}
            };
            text["billboard"] = true;
            text["font_size"] = 14.0;
            text["scale_invariant"] = true;
            text["color"] = {{"r", 1.0}, {"g", 1.0}, {"b", 1.0}, {"a", 1.0}};
            text["text"] = "World Origin";
            axis_entity["texts"] = {text};

            entities.push_back(axis_entity);
        }

        // 组装 SceneUpdate
        json scene_update;
        scene_update["deletions"] = json::array();
        scene_update["entities"] = entities;

        std::string payload = scene_update.dump();

        if (frame_count % 100 == 1) {
            std::cerr << "\n[FG] frame=" << frame_count
                      << " markers=" << marker_ids.size()
                      << " entities=" << entities.size()
                      << " world=" << (use_world ? "YES" : "no")
                      << " bytes=" << payload.size() << std::endl;
        }

        try {
            server_->broadcastMessage(
                scene_channel_id_,
                static_cast<uint64_t>(ns),
                reinterpret_cast<const uint8_t*>(payload.data()),
                payload.size());
        } catch (const std::exception& e) {
            std::cerr << "[FG ERROR] broadcastMessage: " << e.what() << std::endl;
        }
    }

private:
    std::string getSceneUpdateSchema() {
        // 使用 jsonschema 编码
        json schema;
        schema["title"] = "foxglove.SceneUpdate";
        schema["description"] = "An update to the entities displayed in a 3D scene";
        schema["type"] = "object";
        schema["properties"] = {
            {"deletions", {{"type", "array"}}},
            {"entities", {{"type", "array"}}}
        };
        return schema.dump();
    }

    std::unique_ptr<foxglove::ServerInterface<ConnHandle>> server_;
    foxglove::ChannelId scene_channel_id_ = 0;
    std::set<foxglove::ChannelId> subscribed_channels_;
};

// ============================================================
// 主程序
// ============================================================
int main(int argc, char* argv[]) try
{
    // ---- 0. ROS2 初始化 ----
    rclcpp::init(argc, argv);
    auto ros_node = rclcpp::Node::make_shared("aruco_teleop_node");

    // 声明 ROS2 参数 (可通过 launch 文件覆盖)
    ros_node->declare_parameter("scale_factor", 3.0);
    ros_node->declare_parameter("max_delta_pos", 0.015);
    ros_node->declare_parameter("max_delta_rot", 0.15);
    ros_node->declare_parameter("timeout_ms", 200);
    ros_node->declare_parameter("command_frame", std::string("base_link"));

    // 创建 Publisher
    auto twist_pub = ros_node->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/aruco_teleop/delta_twist_cmds", 10);
    auto pose_pub = ros_node->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/aruco_teleop/current_pose", 10);
    auto status_pub = ros_node->create_publisher<std_msgs::msg::String>(
        "/aruco_teleop/status", 10);

    RCLCPP_INFO(ros_node->get_logger(), "ArUco Teleop ROS2 Node 启动");

    TeleopConfig config;
    // 读取 ROS2 参数覆盖默认值
    config.scale_factor = ros_node->get_parameter("scale_factor").as_double();
    config.max_delta_pos = ros_node->get_parameter("max_delta_pos").as_double();
    config.max_delta_rot = ros_node->get_parameter("max_delta_rot").as_double();
    config.timeout_ms = ros_node->get_parameter("timeout_ms").as_int();
    config.command_frame = ros_node->get_parameter("command_frame").as_string();

    std::cout << "============================================" << std::endl;
    std::cout << "  ArUco 6DOF 遥操作系统 (ROS2)" << std::endl;
    std::cout << "============================================" << std::endl;
    std::cout << "ArUco字典: DICT_5X5_250 (5x5数据位, 7x7总格)" << std::endl;
    std::cout << "Marker尺寸: " << config.marker_size * 1000 << "mm" << std::endl;
    std::cout << "角落ID: 0(左下) 1(右下) 2(右上) 3(左上)" << std::endl;
    std::cout << "运动ID: " << config.moving_id << std::endl;
    std::cout << "缩放因子: " << config.scale_factor << std::endl;
    std::cout << "指令坐标系: " << config.command_frame << std::endl;
    std::cout << "--------------------------------------------" << std::endl;
    std::cout << "ROS2 Topics:" << std::endl;
    std::cout << "  /aruco_teleop/delta_twist_cmds  (TwistStamped)" << std::endl;
    std::cout << "  /aruco_teleop/current_pose      (PoseStamped)" << std::endl;
    std::cout << "  /aruco_teleop/status            (String)" << std::endl;
    std::cout << "--------------------------------------------" << std::endl;
    std::cout << "按键:" << std::endl;
    std::cout << "  [r]     重置参考位姿(零位)" << std::endl;
    std::cout << "  [f]     冻结/解冻参考系" << std::endl;
    std::cout << "  [+/-]   调节滤波 alpha" << std::endl;
    std::cout << "  [c]     清除轨迹" << std::endl;
    std::cout << "  [q/ESC] 退出" << std::endl;
    std::cout << "============================================" << std::endl;

    // ---- 1. RealSense 设置 ----
    rs2::pipeline pipe;
    rs2::config cfg;
    cfg.enable_stream(RS2_STREAM_COLOR, config.width, config.height, RS2_FORMAT_BGR8, config.fps);
    cfg.enable_stream(RS2_STREAM_DEPTH, config.width, config.height, RS2_FORMAT_Z16, config.fps);

    rs2::pipeline_profile profile = pipe.start(cfg);

    // 设置相机参数
    auto sensor = profile.get_device().first<rs2::color_sensor>();
    if (sensor) {
        if (sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
            sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 0);
        if (sensor.supports(RS2_OPTION_EXPOSURE))
            sensor.set_option(RS2_OPTION_EXPOSURE, config.exposure);
        if (sensor.supports(RS2_OPTION_GAIN))
            sensor.set_option(RS2_OPTION_GAIN, config.gain);
        if (sensor.supports(RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE))
            sensor.set_option(RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE, 0);
        if (sensor.supports(RS2_OPTION_WHITE_BALANCE))
            sensor.set_option(RS2_OPTION_WHITE_BALANCE, config.white_balance);
        std::cout << "相机参数已锁定" << std::endl;
    }

    // 深度对齐到彩色
    rs2::align align_to_color(RS2_STREAM_COLOR);

    // 获取相机内参
    auto color_stream = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
    rs2_intrinsics rs_intrinsics = color_stream.get_intrinsics();

    cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
        rs_intrinsics.fx, 0, rs_intrinsics.ppx,
        0, rs_intrinsics.fy, rs_intrinsics.ppy,
        0, 0, 1);
    
    cv::Mat dist_coeffs = (cv::Mat_<double>(1, 5) <<
        rs_intrinsics.coeffs[0], rs_intrinsics.coeffs[1],
        rs_intrinsics.coeffs[2], rs_intrinsics.coeffs[3],
        rs_intrinsics.coeffs[4]);

    std::cout << "相机内参: fx=" << rs_intrinsics.fx 
              << " fy=" << rs_intrinsics.fy
              << " cx=" << rs_intrinsics.ppx 
              << " cy=" << rs_intrinsics.ppy << std::endl;

    // ---- 2. ArUco 检测器设置 (OpenCV 4.13+ 新API) ----
    cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_250);
    cv::aruco::DetectorParameters det_params;
    
    // 优化检测参数: 亚像素角点细化
    det_params.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    det_params.cornerRefinementWinSize = 5;
    det_params.cornerRefinementMaxIterations = 30;
    det_params.adaptiveThreshWinSizeMin = 3;
    det_params.adaptiveThreshWinSizeMax = 23;

    cv::aruco::ArucoDetector detector(dictionary, det_params);

    // ---- 3. 核心组件 ----
    ReferenceFrame ref_frame;
    PoseTracker tracker(config.filter_alpha, config.deadzone_pos, config.deadzone_rot);
    Visualizer viz;
    FoxgloveBridge foxglove;
    bool ref_frozen = false;

    // 启动 Foxglove WebSocket 服务器
    foxglove.start(8765);

    std::cout << "\n系统就绪, 请将ArUco码放好...\n" << std::endl;
    std::cout << "Foxglove连接: ws://localhost:8765\n" << std::endl;

    // ---- 4. 主循环 ----
    while (rclcpp::ok()) {
        rs2::frameset frameset = pipe.wait_for_frames();
        frameset = align_to_color.process(frameset);
        
        rs2::video_frame color_frame = frameset.get_color_frame();
        rs2::depth_frame depth_frame = frameset.get_depth_frame();
        
        if (!color_frame || !depth_frame) continue;

        cv::Mat color_image(cv::Size(config.width, config.height), CV_8UC3,
                            (void*)color_frame.get_data(), cv::Mat::AUTO_STEP);
        cv::Mat display = color_image.clone();

        // ---- ArUco 检测 (新API) ----
        std::vector<int> marker_ids;
        std::vector<std::vector<cv::Point2f>> marker_corners;
        std::vector<std::vector<cv::Point2f>> rejected;
        detector.detectMarkers(color_image, marker_corners, marker_ids, rejected);

        // 绘制检测到的所有 marker
        if (!marker_ids.empty()) {
            cv::aruco::drawDetectedMarkers(display, marker_corners, marker_ids);
        }

        // ---- 分类角落/运动 marker ----
        std::array<Eigen::Vector3d, 4> corner_positions;
        std::array<Pose6D, 4> corner_poses;
        std::array<bool, 4> corner_visible = {false, false, false, false};
        int corner_count = 0;

        Pose6D moving_pose_cam;
        bool moving_detected = false;
        cv::Point2d moving_center_px;

        // 收集所有成功解算位姿的 marker 数据 (给 Foxglove 用)
        std::vector<int> fg_ids;
        std::vector<cv::Vec3d> fg_rvecs;
        std::vector<cv::Vec3d> fg_tvecs;

        for (size_t i = 0; i < marker_ids.size(); i++) {
            int id = marker_ids[i];

            // 用 solvePnP 估计位姿
            cv::Vec3d rvec, tvec;
            bool pose_ok = estimateMarkerPose(marker_corners[i], config.marker_size,
                                               camera_matrix, dist_coeffs, rvec, tvec);
            if (!pose_ok) continue;

            // 收集给 Foxglove
            fg_ids.push_back(id);
            fg_rvecs.push_back(rvec);
            fg_tvecs.push_back(tvec);

            // 绘制坐标轴
            cv::drawFrameAxes(display, camera_matrix, dist_coeffs, 
                             rvec, tvec, config.marker_size * 0.5f);

            // 判断是角落还是运动 marker
            for (int c = 0; c < 4; c++) {
                if (id == config.corner_ids[c]) {
                    // 深度相机获取3D位置 (更准)
                    Eigen::Vector3d depth_pos = getDepthPosition(
                        marker_corners[i], depth_frame, rs_intrinsics);
                    
                    if (depth_pos[2] > 0) {
                        corner_positions[c] = depth_pos;
                    } else {
                        // 降级: 使用 solvePnP 的 tvec
                        corner_positions[c] = Eigen::Vector3d(tvec[0], tvec[1], tvec[2]);
                    }
                    corner_poses[c] = Pose6D::fromRvecTvec(rvec, tvec);
                    corner_visible[c] = true;
                    corner_count++;
                    break;
                }
            }

            if (id == config.moving_id) {
                // 运动 marker: 姿态用 solvePnP, 位置融合深度
                moving_pose_cam = Pose6D::fromRvecTvec(rvec, tvec);

                Eigen::Vector3d depth_pos = getDepthPosition(
                    marker_corners[i], depth_frame, rs_intrinsics);
                if (depth_pos[2] > 0) {
                    moving_pose_cam.position = depth_pos;
                }

                moving_detected = true;

                // 中心像素
                float cx = 0, cy = 0;
                for (const auto& pt : marker_corners[i]) {
                    cx += pt.x; cy += pt.y;
                }
                moving_center_px = cv::Point2d(cx / 4.0, cy / 4.0);
            }
        }

        // ---- 更新参考坐标系 ----
        if (!ref_frozen) {
            ref_frame.update(corner_positions, corner_visible);
        }

        // ---- 追踪运动码 ----
        PoseIncrement increment;
        Pose6D pose_world;
        Pose6D rel_pose;

        if (moving_detected && ref_frame.isValid()) {
            pose_world = ref_frame.transformToWorld(moving_pose_cam);
            increment = tracker.update(pose_world);
            rel_pose = tracker.getRelativePose();

            viz.addTrajectoryPoint(moving_center_px);

            // ---- ROS2: 每帧都发布 TwistStamped (保持 Servo alive) ----
            auto twist_msg = geometry_msgs::msg::TwistStamped();
            twist_msg.header.stamp = ros_node->now();
            twist_msg.header.frame_id = config.command_frame;

            if (tracker.hasReference() && increment.valid) {
                // 安全检查: 超限丢弃 (检测跳变)
                bool safe = true;
                if (increment.delta_pos.norm() > config.max_delta_pos) {
                    RCLCPP_WARN_THROTTLE(ros_node->get_logger(), *ros_node->get_clock(), 500,
                        "位置增量超限 %.1fmm > %.1fmm, 丢弃帧",
                        increment.delta_pos.norm() * 1000, config.max_delta_pos * 1000);
                    safe = false;
                }
                if (increment.delta_euler.norm() > config.max_delta_rot) {
                    RCLCPP_WARN_THROTTLE(ros_node->get_logger(), *ros_node->get_clock(), 500,
                        "旋转增量超限 %.1f° > %.1f°, 丢弃帧",
                        increment.delta_euler.norm() * 180.0 / M_PI,
                        config.max_delta_rot * 180.0 / M_PI);
                    safe = false;
                }

                if (safe) {
                    // 增量(m/帧) × 帧率 × 缩放 = 速度(m/s)
                    double fps_scale = config.fps * config.scale_factor;

                    twist_msg.twist.linear.x = increment.delta_pos[0] * fps_scale;
                    twist_msg.twist.linear.y = increment.delta_pos[1] * fps_scale;
                    twist_msg.twist.linear.z = increment.delta_pos[2] * fps_scale;

                    twist_msg.twist.angular.x = increment.delta_euler[0] * fps_scale;
                    twist_msg.twist.angular.y = increment.delta_euler[1] * fps_scale;
                    twist_msg.twist.angular.z = increment.delta_euler[2] * fps_scale;
                }
                // else: twist_msg 保持零值 (安全停止)

                // 发布绝对位姿
                auto pose_msg = geometry_msgs::msg::PoseStamped();
                pose_msg.header.stamp = ros_node->now();
                pose_msg.header.frame_id = config.command_frame;
                pose_msg.pose.position.x = pose_world.position[0];
                pose_msg.pose.position.y = pose_world.position[1];
                pose_msg.pose.position.z = pose_world.position[2];
                pose_msg.pose.orientation.x = pose_world.orientation.x();
                pose_msg.pose.orientation.y = pose_world.orientation.y();
                pose_msg.pose.orientation.z = pose_world.orientation.z();
                pose_msg.pose.orientation.w = pose_world.orientation.w();
                pose_pub->publish(pose_msg);

                // 终端输出
                std::cout << "\r"
                    << std::fixed << std::setprecision(1)
                    << "Pos(mm):["
                    << std::setw(7) << rel_pose.position[0] * 1000 << ", "
                    << std::setw(7) << rel_pose.position[1] * 1000 << ", "
                    << std::setw(7) << rel_pose.position[2] * 1000 << "]  "
                    << "Rot(deg):["
                    << std::setw(6) << rel_pose.eulerDegrees()[0] << ", "
                    << std::setw(6) << rel_pose.eulerDegrees()[1] << ", "
                    << std::setw(6) << rel_pose.eulerDegrees()[2] << "]  "
                    << "Inc(mm):["
                    << std::setw(5) << std::setprecision(2) << increment.delta_pos[0] * 1000 << ", "
                    << std::setw(5) << increment.delta_pos[1] * 1000 << ", "
                    << std::setw(5) << increment.delta_pos[2] * 1000 << "]"
                    << std::flush;
            }

            // 每帧都发布 (零或非零), 保持 Servo 不超时
            twist_pub->publish(twist_msg);
        } else {
            if (!moving_detected) {
                tracker.update(Pose6D());
            }

            // 发布零速度 TwistStamped (保持 Servo alive)
            auto twist_msg = geometry_msgs::msg::TwistStamped();
            twist_msg.header.stamp = ros_node->now();
            twist_msg.header.frame_id = config.command_frame;
            twist_pub->publish(twist_msg);

            // 发布状态
            auto status_msg = std_msgs::msg::String();
            if (!ref_frame.isValid()) {
                status_msg.data = "INIT";
            } else {
                status_msg.data = "LOST";
            }
            status_pub->publish(status_msg);
        }

        // 处理 ROS2 回调 (非阻塞)
        rclcpp::spin_some(ros_node);

        // ---- 发送到 Foxglove ----
        foxglove.sendSceneUpdate(
            fg_ids, fg_rvecs, fg_tvecs,
            corner_positions, corner_visible, ref_frame, config);

        // ---- 可视化 ----
        viz.drawTrajectory(display);
        viz.drawReferenceFrame(display, ref_frame, camera_matrix);
        viz.drawMovingMarkerInfo(display, pose_world, increment, rel_pose);
        viz.drawStatus(display, tracker.getAlpha(), ref_frame.isValid(), ref_frozen,
                       tracker.hasReference(), corner_count, tracker.lostCount());

        if (ref_frame.isValid()) {
            std::ostringstream ref_ss;
            ref_ss << std::fixed << std::setprecision(0)
                   << "Ref: " << ref_frame.refWidth() * 1000 
                   << "x" << ref_frame.refHeight() * 1000 << "mm";
            cv::putText(display, ref_ss.str(), cv::Point(10, display.rows - 45),
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(180, 180, 180), 1);
        }

        cv::imshow("ArUco 6DOF Teleop", display);

        // ---- 按键处理 ----
        char key = (char)cv::waitKey(1);
        switch (key) {
            case 'q': case 27:
                std::cout << "\n\n程序退出" << std::endl;
                goto cleanup;

            case 'r':
                tracker.resetReference();
                viz.clearTrajectory();
                break;

            case 'f':
                ref_frozen = !ref_frozen;
                std::cout << "\n>>> 参考系" << (ref_frozen ? "已冻结" : "已解冻") << std::endl;
                break;

            case '+': case '=':
                tracker.setAlpha(tracker.getAlpha() + 0.05f);
                std::cout << "\n>>> alpha = " << tracker.getAlpha() << std::endl;
                break;

            case '-': case '_':
                tracker.setAlpha(tracker.getAlpha() - 0.05f);
                std::cout << "\n>>> alpha = " << tracker.getAlpha() << std::endl;
                break;

            case 'c':
                viz.clearTrajectory();
                std::cout << "\n>>> 轨迹已清除" << std::endl;
                break;
        }
    }

cleanup:
    foxglove.stop();
    pipe.stop();
    cv::destroyAllWindows();
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
catch (const rs2::error& e) {
    std::cerr << "RealSense 错误: " << e.get_failed_function() 
              << "(" << e.get_failed_args() << "): " << e.what() << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
}
catch (const std::exception& e) {
    std::cerr << "异常: " << e.what() << std::endl;
    rclcpp::shutdown();
    return EXIT_FAILURE;
}