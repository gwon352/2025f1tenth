// pure_pursuit_node.cpp
#include <algorithm>
#include <cmath>
#include <functional>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

class PurePursuitNode : public rclcpp::Node {
public:
  PurePursuitNode() : Node("pure_pursuit_node") {
    // Params
    lookahead_ = declare_parameter<double>("lookahead", 1.3);     // lookahead tuned for icra2025
    wheelbase_ = declare_parameter<double>("wheelbase", 0.34);    // [m] 고정
    v_min_     = declare_parameter<double>("speed_min", 1.2);     // 1.0 [m/s]
    v_max_     = declare_parameter<double>("speed_max", 8.1);     // 직선 가속 여유
    k_speed_   = declare_parameter<double>("k_speed",  5.8);      // 코너 속도
    k_accel_   = declare_parameter<double>("k_accel",  3.8);      // 목표 속도 추종 강하게
    a_lat_max_ = declare_parameter<double>("lateral_accel_max", 5.7); // 코너에서 허용 가속
    a_min_     = declare_parameter<double>("accel_min",-7.9);     // 코너 진입 감속
    a_max_     = declare_parameter<double>("accel_max", 7.4);     // 직선 가속
    hairpin_curv_thresh_ = declare_parameter<double>("hairpin_curvature_thresh", 0.55); // [1/m] 이상이면 헤어핀 취급
    hairpin_speed_scale_ = declare_parameter<double>("hairpin_speed_scale", 0.90);     // 헤어핀에서 목표속도 축소 비율
    hairpin_decel_gain_  = declare_parameter<double>("hairpin_decel_gain", 2.7);       // 헤어핀에서 감속 한계 배율
    lattice_path_topic_ = declare_parameter<std::string>("lattice_path_topic", "lattice_path");
    center_path_topic_ = declare_parameter<std::string>("center_path_topic", "center_path");
    left_path_topic_   = declare_parameter<std::string>("left_boundary", "left_boundary");
    right_path_topic_  = declare_parameter<std::string>("right_boundary","right_boundary");
    odom_topic_        = declare_parameter<std::string>("odom_topic", "odom0");
    drive_topic_       = declare_parameter<std::string>("drive_topic", "ackermann_cmd0");

    // Pubs/Subs
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
        drive_topic_, pub_qos);

    sub_lattice_ = create_subscription<nav_msgs::msg::Path>(
        lattice_path_topic_, map_qos,
        [this](nav_msgs::msg::Path::SharedPtr msg){
          lattice_path_ = *msg;
          has_lattice_path_ = true;
        });

    sub_center_ = create_subscription<nav_msgs::msg::Path>(
        center_path_topic_, map_qos,
        [this](nav_msgs::msg::Path::SharedPtr msg){
          center_path_ = *msg;
          has_center_path_ = true;
        });

    sub_left_ = create_subscription<nav_msgs::msg::Path>(
        left_path_topic_, map_qos,
        [this](nav_msgs::msg::Path::SharedPtr msg){
          left_path_ = *msg;
          has_left_path_ = true;
        });

    sub_right_ = create_subscription<nav_msgs::msg::Path>(
        right_path_topic_, map_qos,
        [this](nav_msgs::msg::Path::SharedPtr msg){
          right_path_ = *msg;
          has_right_path_ = true;
        });

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, sub_qos,
        [this](nav_msgs::msg::Odometry::SharedPtr msg){
          odom_ = *msg; has_odom_ = true;
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(10),std::bind(&PurePursuitNode::onTimer, this));
  }

private:
  void onTimer() {
    const nav_msgs::msg::Path &reference_path = has_lattice_path_ && !lattice_path_.poses.empty() ? lattice_path_ : center_path_;
    if (!has_odom_ || reference_path.poses.empty()) return;

    // Current pose & yaw
    const auto &p = odom_.pose.pose.position;
    const auto &q = odom_.pose.pose.orientation;
    double roll, pitch, yaw;
    tf2::Quaternion tq(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3(tq).getRPY(roll, pitch, yaw);
    const double x = p.x, y = p.y;

    // === 변경점: Path를 원형으로 간주하여 lookahead 타겟 인덱스 선택 ===
    int target_idx = findLookaheadIndexCyclic(reference_path, x, y, lookahead_);
    if (target_idx < 0) return;

    const auto &tp = reference_path.poses[target_idx].pose.position;

    // Target in vehicle frame (x forward, y left)
    const double dx = tp.x - x;
    const double dy = tp.y - y;
    const double xL =  std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double yL = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    if (xL <= 0.01) return;

    // Pure Pursuit geometry
    const double Ld = std::hypot(xL, yL);
    const double curvature = 2.0 * yL / (Ld * Ld);
    const double steer = std::atan(wheelbase_ * curvature);

    // Speed target from curvature
    const double curvature_abs = std::abs(curvature);
    double v_ref = v_max_ - k_speed_ * curvature_abs;
    if (v_ref < v_min_) v_ref = v_min_;
    if (v_ref > v_max_) v_ref = v_max_;

    // Limit speed so that lateral acceleration stays under the configurable cap
    if (a_lat_max_ > 0.0) {
      const double safe_curvature = std::max(curvature_abs, 1e-4);
      const double v_lat_limit = std::sqrt(a_lat_max_ / safe_curvature);
      v_ref = std::min(v_ref, v_lat_limit);
      v_ref = std::max(v_ref, v_min_);
    }

    // Extra caution in hairpins: stronger slowdown only when 곡률이 매우 큰 구간
    const bool hairpin = curvature_abs >= hairpin_curv_thresh_;
    if (hairpin) {
      v_ref = std::max(v_min_, v_ref * hairpin_speed_scale_);
    }

    // Current longitudinal speed
    const double v = odom_.twist.twist.linear.x;

    // Acceleration command (P-control), clamped
    double a_cmd = k_accel_ * (v_ref - v);
    const double a_min_limit = hairpin ? a_min_ * hairpin_decel_gain_ : a_min_;
    if (a_cmd > a_max_) a_cmd = a_max_;
    if (a_cmd < a_min_limit) a_cmd = a_min_limit;

    // Publish acceleration-based command
    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "base_link";
    cmd.drive.steering_angle = steer;
    cmd.drive.acceleration   = a_cmd;
    // Optional: set speed field unused or as reference
    // cmd.drive.speed = 0.0;

    drive_pub_->publish(cmd);
  }

  void latticePathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    lattice_path_ = *msg;
    has_lattice_path_ = true;
  }

  static int findLookaheadIndexCyclic(const nav_msgs::msg::Path &path, double x, double y, double Ld) {
    const size_t N = path.poses.size();
    if (N == 0) return -1;
    if (N == 1) return 0;
    size_t closest = 0;
    double best_d2 = 1e18;
    for (size_t i = 0; i < N; ++i) {
      const auto &pt = path.poses[i].pose.position;
      double d2 = (pt.x - x) * (pt.x - x) + (pt.y - y) * (pt.y - y);
      if (d2 < best_d2) { best_d2 = d2; closest = i; }
    }

    double accum = 0.0;
    for (size_t step = 0; step < N; ++step) {
      size_t i     = (closest + step) % N;
      size_t inext = (i + 1) % N;
      const auto &a = path.poses[i].pose.position;
      const auto &b = path.poses[inext].pose.position;
      accum += std::hypot(b.x - a.x, b.y - a.y);
      if (accum >= Ld) return static_cast<int>(inext);
    }

    return static_cast<int>(closest);
  }

  // Members
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_lattice_, sub_center_, sub_left_, sub_right_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr timer_;

  nav_msgs::msg::Path lattice_path_, center_path_, left_path_, right_path_;
  nav_msgs::msg::Odometry odom_;
  bool has_lattice_path_{false};
  bool has_center_path_{false};
  bool has_left_path_{false};
  bool has_right_path_{false};
  bool has_odom_{false};

  // Params
  double lookahead_, wheelbase_;
  double v_min_, v_max_, k_speed_;
  double k_accel_, a_lat_max_, a_min_, a_max_;
  double hairpin_curv_thresh_, hairpin_speed_scale_, hairpin_decel_gain_;
  std::string lattice_path_topic_, center_path_topic_, left_path_topic_, right_path_topic_, odom_topic_, drive_topic_;
};

int main(int argc, char **argv){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PurePursuitNode>());
  rclcpp::shutdown();
  return 0;
}