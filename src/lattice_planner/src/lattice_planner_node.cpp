#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector> 
#include <limits>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
constexpr std::array<double, 17> kLaneOffsets{
    -0.8, -0.7, -0.6, -0.5, -0.4, -0.3, -0.2, -0.1,
     0.0,
     0.1,  0.2,  0.3,  0.4,  0.5,  0.6,  0.7,  0.8 };

inline double offsetToRatio(double offset)
{
  return std::clamp((offset + 1.0) * 0.5, 0.0, 1.0);
}
}  // namespace

class LatticePlanner : public rclcpp::Node {
public:
  LatticePlanner() : Node("lattice_planner") {
    using std::placeholders::_1;

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/center_path", qos,
        std::bind(&LatticePlanner::pathCallback, this, _1));
    left_boundary_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/left_boundary", qos,
        std::bind(&LatticePlanner::leftBoundaryCallback, this, _1));
    right_boundary_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/right_boundary", qos,
        std::bind(&LatticePlanner::rightBoundaryCallback, this, _1));
    status_sub_ = this->  create_subscription<nav_msgs::msg::Odometry>(
        "/odom0", qos,
        std::bind(&LatticePlanner::statusCallback, this, _1));
    object_sub_ =
        this->create_subscription<vision_msgs::msg::Detection2DArray>(
            "/tracked_detections", qos,
            std::bind(&LatticePlanner::objectCallback, this, _1));

    auto lattice_pub_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    lattice_path_pub_ =
        this->create_publisher<nav_msgs::msg::Path>("/lattice_path",
                                                   lattice_pub_qos);
    lattice_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/lattice_path_markers", 1);

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(40),
        std::bind(&LatticePlanner::onTimer, this));

    lidar_range_ = this->declare_parameter<double>("lidar_range", 10.0);
    min_forward_distance_ = this->declare_parameter<double>("min_forward_distance", 1.0);
    max_forward_distance_ = this->declare_parameter<double>("max_forward_distance", 8.0);
    obstacle_forward_distance_ =
        this->declare_parameter<double>("obstacle_forward_distance", 0.5);
    base_lane_offset_ =
        this->declare_parameter<double>("base_lane_offset", 0.0);
    look_time_horizon_ = this->declare_parameter<double>("look_time_horizon", 1.5);
    fixed_forward_distance_ = this->declare_parameter<double>("fixed_forward_distance", 5.5);
    sample_interval_ = this->declare_parameter<double>("sample_interval", 0.01);
    max_local_goal_distance_ = this->declare_parameter<double>("max_local_goal_distance", 1.5);
    vehicle_length_ = this->declare_parameter<double>("vehicle_length", 0.3302);
    vehicle_width_ = this->declare_parameter<double>("vehicle_width", 0.2032);
    collision_margin_ = this->declare_parameter<double>("collision_margin", 0.1);
    object_trigger_distance_ =
        this->declare_parameter<double>("object_trigger_distance", 3.5);
    obstacle_inflate_margin_ =
        std::max(0.0, this->declare_parameter<double>("obstacle_inflate_margin", 0.2));
    lane_switch_cooldown_sec_ =
        std::max(0.0, this->declare_parameter<double>("lane_switch_cooldown_sec", 0.5));
    const int fallback_lane_index_param =
        this->declare_parameter<int>("fallback_lane_index", 2);
    fallback_lane_index_ = fallback_lane_index_param < 0
                               ? 0
                               : static_cast<std::size_t>(fallback_lane_index_param);
    vehicle_radius_ =
        0.5 * std::hypot(vehicle_length_, vehicle_width_) + collision_margin_;
    if (vehicle_radius_ < collision_margin_) {
      vehicle_radius_ = collision_margin_;
    }
    if (lidar_range_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "lidar_range must be positive. Resetting to 5.0 m");
      lidar_range_ = 5.0;
    }
    if (min_forward_distance_ < 0.1) {
      RCLCPP_WARN(get_logger(), "min_forward_distance too small. Clamping to 0.1 m");
      min_forward_distance_ = 0.1;
    }
    if (max_forward_distance_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "max_forward_distance must be positive. Resetting to 2.0 m");
      max_forward_distance_ = 2.0;
    }
    if (max_forward_distance_ > lidar_range_) {
      RCLCPP_INFO(get_logger(),
        "max_forward_distance (%.2f m) exceeds lidar_range (%.2f m); clamping to lidar_range",
        max_forward_distance_, lidar_range_);
      max_forward_distance_ = lidar_range_;
    }
    if (min_forward_distance_ > lidar_range_) {
      RCLCPP_WARN(get_logger(),
        "min_forward_distance (%.2f m) exceeds lidar_range (%.2f m). Using lidar_range",
        min_forward_distance_, lidar_range_);
      min_forward_distance_ = lidar_range_;
    }
    if (max_forward_distance_ < min_forward_distance_) {
      RCLCPP_WARN(get_logger(),
        "max_forward_distance (%.2f m) smaller than min_forward_distance (%.2f m). Matching min",
        max_forward_distance_, min_forward_distance_);
      max_forward_distance_ = min_forward_distance_;
    }
    if (obstacle_forward_distance_ <= 0.0) {
      RCLCPP_WARN(get_logger(),
        "obstacle_forward_distance (%.2f m) must be positive. Resetting to 1.0 m",
        obstacle_forward_distance_);
      obstacle_forward_distance_ = 1.0;
    }
    if (obstacle_forward_distance_ > lidar_range_) {
      RCLCPP_INFO(get_logger(),
        "obstacle_forward_distance (%.2f m) exceeds lidar_range (%.2f m); clamping to lidar_range",
        obstacle_forward_distance_, lidar_range_);
      obstacle_forward_distance_ = lidar_range_;
    }
    if (look_time_horizon_ < 0.1) {
      RCLCPP_WARN(get_logger(),
        "look_time_horizon (%.2f s) too small. Clamping to 0.1 s", look_time_horizon_);
      look_time_horizon_ = 0.1;
    }
    if (fixed_forward_distance_ < 0.1) {
      RCLCPP_WARN(get_logger(),
        "fixed_forward_distance (%.2f m) too small. Clamping to 0.1 m", fixed_forward_distance_);
      fixed_forward_distance_ = 0.1;
    }
    if (sample_interval_ < 0.05) {
      RCLCPP_WARN(get_logger(),
        "sample_interval (%.2f m) too small. Clamping to 0.05 m", sample_interval_);
        sample_interval_ = 0.05;
    }
    if (max_local_goal_distance_ < 0.5) {
      RCLCPP_WARN(get_logger(),
        "max_local_goal_distance (%.2f m) too small. Clamping to 0.5 m", max_local_goal_distance_);
      max_local_goal_distance_ = 0.5;
    }
    if (fixed_forward_distance_ > max_forward_distance_) {
      RCLCPP_INFO(get_logger(),
        "fixed_forward_distance (%.2f m) exceeds max_forward_distance (%.2f m); clamping to max_forward_distance",
        fixed_forward_distance_, max_forward_distance_);
      fixed_forward_distance_ = max_forward_distance_;
    }
    if (max_local_goal_distance_ > max_forward_distance_) {
      RCLCPP_INFO(get_logger(),
        "max_local_goal_distance (%.2f m) exceeds max_forward_distance (%.2f m); clamping to max_forward_distance",
        max_local_goal_distance_, max_forward_distance_);
      max_local_goal_distance_ = max_forward_distance_;
    }
  }

private:
  void onTimer() {
    const bool boundaries_ready = has_left_boundary_ && has_right_boundary_ &&
                                  !left_boundary_path_.poses.empty() &&
                                  !right_boundary_path_.poses.empty();

    const rclcpp::Time now_time = this->now();

    if (!(has_status_ && boundaries_ready)) {
      publishLatticeMarkers({}, std::nullopt);
      return;
    }

    bool using_fallback_path = false;
    nav_msgs::msg::Path reference_path = current_path_;
    const bool center_ready = has_path_ && current_path_.poses.size() >= 2;
    if (!center_ready) {
      reference_path = buildCenterFromBoundaries(left_boundary_path_,
                                                 right_boundary_path_);
      using_fallback_path = true;
    }

    if (reference_path.poses.size() < 2) {
      publishLatticeMarkers({}, std::nullopt);
      return;
    }

    auto lattice_paths = latticePlanner(
        reference_path, left_boundary_path_, right_boundary_path_,
        current_status_);
    if (!lattice_paths.empty()) {
      publishAllLatticePaths(lattice_paths);
    }

    bool collision_override = false;
    std::optional<std::size_t> selected_index;
    if (!lattice_paths.empty()) {
      if (using_fallback_path) {
        const std::size_t desired_index =
            std::min(fallback_lane_index_, lattice_paths.size() - 1);
        selected_index = desired_index;
      } else {
        selected_index = baseLaneIndex();
      }
    }

    if (!lattice_paths.empty() && has_objects_ &&
        checkObject(reference_path, current_objects_, current_status_)) {
      auto candidate_index = collisionCheck(current_objects_, lattice_paths, current_status_);
      if (candidate_index < lattice_paths.size()) {
        selected_index = candidate_index;
        collision_override = true;
      }
    }

    if (!selected_index.has_value() && using_fallback_path &&
        !lattice_paths.empty()) {
      const std::size_t desired =
          std::min(fallback_lane_index_, lattice_paths.size() - 1);
      if (!lattice_paths[desired].poses.empty()) {
        selected_index = desired;
      }
    }

    if (selected_index.has_value() &&
        lattice_paths[selected_index.value()].poses.empty()) {
      const std::size_t target = selected_index.value();
      std::optional<std::size_t> fallback;
      const std::size_t path_count = lattice_paths.size();
      for (std::size_t offset = 1; offset < path_count; ++offset) {
        const std::size_t left = (target + path_count - offset) % path_count;
        if (!lattice_paths[left].poses.empty()) {
          fallback = left;
          break;
        }
        const std::size_t right = (target + offset) % path_count;
        if (!lattice_paths[right].poses.empty()) {
          fallback = right;
          break;
        }
      }

      if (fallback.has_value()) {
        selected_index = fallback.value();
      } else {
        selected_index.reset();
      }
    }

    if (selected_index.has_value() && !collision_override &&
        last_selected_lane_.has_value()) {
      const std::size_t desired = selected_index.value();
      const std::size_t last = last_selected_lane_.value();
      const bool desired_differs = desired != last;
      const bool last_valid = last < lattice_paths.size() &&
                              !lattice_paths[last].poses.empty();
      const double elapsed = (now_time - last_switch_time_).seconds();
      if (desired_differs && last_valid &&
          elapsed < lane_switch_cooldown_sec_) {
        selected_index = last;
      }
    }

    if (selected_index.has_value()) {
      lattice_path_pub_->publish(lattice_paths[selected_index.value()]);
      if (!last_selected_lane_.has_value() ||
          selected_index.value() != last_selected_lane_.value()) {
        last_switch_time_ = now_time;
      }
      last_selected_lane_ = selected_index;
    } else if (using_fallback_path) {
      // Central path missing: avoid publishing reference and prefer any valid lattice
      for (const auto &path : lattice_paths) {
        if (!path.poses.empty()) {
          lattice_path_pub_->publish(path);
          if (!last_selected_lane_.has_value()) {
            last_switch_time_ = now_time;
          }
          last_selected_lane_ = std::nullopt;
          return;
        }
      }
    } else {
      lattice_path_pub_->publish(reference_path);
    }

    publishLatticeMarkers(lattice_paths, selected_index);
  }

  void pathCallback(const nav_msgs::msg::Path &msg) {
    current_path_ = msg;
    has_path_ = true;
  }

  void leftBoundaryCallback(const nav_msgs::msg::Path &msg) {
    left_boundary_path_ = msg;
    has_left_boundary_ = true;
  }

  void rightBoundaryCallback(const nav_msgs::msg::Path &msg) {
    right_boundary_path_ = msg;
    has_right_boundary_ = true;
  }

  void statusCallback(const nav_msgs::msg::Odometry &msg) {
    current_status_ = msg;
    has_status_ = true;
  }

  void objectCallback(const vision_msgs::msg::Detection2DArray &msg) {
    current_objects_ = msg;
    has_objects_ = true;
  }

  double detectionRadius(const vision_msgs::msg::Detection2D &detection) const {
    const double size_x = std::abs(detection.bbox.size_x);
    const double size_y = std::abs(detection.bbox.size_y);
    double radius = 0.5 * std::hypot(size_x, size_y);
    if (!std::isfinite(radius)) {
      radius = 0.0;
    }
    constexpr double kMinRadius = 0.05;  // avoid zero-radius checks
    return std::max(radius, kMinRadius);
  }

  double collisionDistanceForDetection(
      const vision_msgs::msg::Detection2D &detection) const {
    return vehicle_radius_ + detectionRadius(detection) + obstacle_inflate_margin_;
  }

  bool checkObject(const nav_msgs::msg::Path &ref_path,
                   const vision_msgs::msg::Detection2DArray &object_data,
                   const nav_msgs::msg::Odometry &vehicle_status) const {
    const double vehicle_x = vehicle_status.pose.pose.position.x;
    const double vehicle_y = vehicle_status.pose.pose.position.y;
    const auto vehicle_yaw_opt = vehicleYawFromOdom(vehicle_status);
    const double forward_window = std::max(0.0, obstacle_forward_distance_);

    for (const auto &detection : object_data.detections) {
      const double obstacle_x = detection.bbox.center.position.x;
      const double obstacle_y = detection.bbox.center.position.y;

      // 차량 진행방향 기준 forward_window(기본 2 m) 보다 멀리 있는 장애물만 검사
      const double rel_x = obstacle_x - vehicle_x;
      const double rel_y = obstacle_y - vehicle_y;
      if (vehicle_yaw_opt) {
        const double yaw = *vehicle_yaw_opt;
        const double forward_proj = rel_x * std::cos(yaw) + rel_y * std::sin(yaw);
        if (forward_proj < forward_window) {
          continue;  // 2 m 이내 또는 뒤쪽이면 무시
        }
      } else {
        const double dist_obs = std::hypot(rel_x, rel_y);
        if (dist_obs < forward_window) {
          continue;  // 2 m 이내면 무시
        }
      }

      // Trigger slightly earlier (1.5x) so we begin evasive selection farther out
      const double trigger_distance =
          1.5 * (object_trigger_distance_ + collisionDistanceForDetection(detection));
      for (const auto &pose : ref_path.poses) {
        const double dx = pose.pose.position.x - obstacle_x;
        const double dy = pose.pose.position.y - obstacle_y;
        const double distance = std::hypot(dx, dy);
        if (distance < trigger_distance) {
          return true;
        }
      }
    }

    return false;
  }

  std::size_t collisionCheck(
      const vision_msgs::msg::Detection2DArray &object_data,
      const std::vector<nav_msgs::msg::Path> &paths,
      const nav_msgs::msg::Odometry &vehicle_status) const {
    const std::size_t usable_paths = paths.size();
    if (usable_paths == 0) {
      return 0;
    }
    const double vehicle_x = vehicle_status.pose.pose.position.x;
    const double vehicle_y = vehicle_status.pose.pose.position.y;
    const auto vehicle_yaw_opt = vehicleYawFromOdom(vehicle_status);
    const double forward_window = std::max(0.0, obstacle_forward_distance_);

    const std::size_t center_index = baseLaneIndex();
    std::vector<int> lane_weight(usable_paths, 0);
    std::vector<bool> path_has_points(usable_paths, false);
    for (std::size_t i = 0; i < usable_paths; ++i) {
      path_has_points[i] = !paths[i].poses.empty();
      lane_weight[i] =
          1 + static_cast<int>(std::abs(static_cast<int>(i) -
                                        static_cast<int>(center_index)));
      if (!path_has_points[i]) {
        lane_weight[i] += 1000;  // discourage empty paths
      }
    }

    for (const auto &detection : object_data.detections) {
      const double obstacle_x = detection.bbox.center.position.x;
      const double obstacle_y = detection.bbox.center.position.y;
      // 차량 진행방향 기준 forward_window(기본 2 m) 보다 멀리 있는 장애물만 고려
      const double rel_x_obs = obstacle_x - vehicle_x;
      const double rel_y_obs = obstacle_y - vehicle_y;
      if (vehicle_yaw_opt) {
        const double yaw = *vehicle_yaw_opt;
        const double forward_proj = rel_x_obs * std::cos(yaw) + rel_y_obs * std::sin(yaw);
        if (forward_proj < forward_window) {
          continue;
        }
      } else {
        const double dist_obs = std::hypot(rel_x_obs, rel_y_obs);
        if (dist_obs < forward_window) {
          continue;
        }
      }

      const double collision_distance = collisionDistanceForDetection(detection);
      for (std::size_t i = 0; i < usable_paths; ++i) {
        for (const auto &pose : paths[i].poses) {
          const double dx = obstacle_x - pose.pose.position.x;
          const double dy = obstacle_y - pose.pose.position.y;
          const double distance = std::hypot(dx, dy);
          if (distance < collision_distance) {
            lane_weight[i] += 100;
          }
        }
      }
    }

    std::size_t selected_lane = 0;
    bool found_lane = false;
    int best_cost = std::numeric_limits<int>::max();
    for (std::size_t i = 0; i < usable_paths; ++i) {
      if (!path_has_points[i]) {
        continue;
      }
      if (!found_lane || lane_weight[i] < best_cost) {
        best_cost = lane_weight[i];
        selected_lane = i;
        found_lane = true;
      }
    }

    return found_lane ? selected_lane : 0;
  }

  std::vector<nav_msgs::msg::Path> latticePlanner(
      const nav_msgs::msg::Path &ref_path,
      const nav_msgs::msg::Path &left_boundary,
      const nav_msgs::msg::Path &right_boundary,
      const nav_msgs::msg::Odometry &vehicle_status) {
    std::vector<nav_msgs::msg::Path> out_path;

    if (ref_path.poses.size() < 2 || left_boundary.poses.empty() ||
        right_boundary.poses.empty()) {
      return out_path;
    }
    const double vehicle_pose_x = vehicle_status.pose.pose.position.x;
    const double vehicle_pose_y = vehicle_status.pose.pose.position.y;
    double look_distance =
        std::clamp(fixed_forward_distance_, min_forward_distance_, max_forward_distance_);

    const int closest_index =
        findClosestPathIndex(ref_path, vehicle_pose_x, vehicle_pose_y);
    if (closest_index < 0) {
      return out_path;
    }
    const double lookahead_distance = look_distance;
    const double target_distance = std::min(look_distance, max_local_goal_distance_);
    const int required_index = advancePathIndexByDistance(
        ref_path, closest_index, target_distance);

    double reference_theta = computePathHeading(ref_path, required_index);
    if (auto vehicle_yaw = vehicleYawFromOdom(vehicle_status)) {
      reference_theta = *vehicle_yaw;
    }
    Eigen::Matrix3d trans_matrix;
    trans_matrix << std::cos(reference_theta), -std::sin(reference_theta),
        vehicle_pose_x, std::sin(reference_theta), std::cos(reference_theta),
        vehicle_pose_y, 0.0, 0.0, 1.0;
    Eigen::Matrix3d inv_trans_matrix = trans_matrix.inverse();

    Eigen::Vector3d world_vehicle_position(vehicle_pose_x, vehicle_pose_y,
                                           1.0);
    Eigen::Vector3d local_vehicle_position =
        inv_trans_matrix * world_vehicle_position;

    std::vector<Eigen::Vector3d> local_lane_targets(kLaneOffsets.size());
    std::vector<Eigen::Vector2d> world_lane_targets(kLaneOffsets.size());
    std::vector<bool> lane_target_valid(kLaneOffsets.size(), false);

    for (std::size_t lane = 0; lane < kLaneOffsets.size(); ++lane) {
      Eigen::Vector2d lane_world = lanePointFromBoundaries(
          left_boundary, ref_path, right_boundary, required_index,
          kLaneOffsets[lane]);
      world_lane_targets[lane] = lane_world;
      Eigen::Vector3d world_lane_h(lane_world.x(), lane_world.y(), 1.0);
      local_lane_targets[lane] = inv_trans_matrix * world_lane_h;
      if (local_lane_targets[lane].x() > 0.25) {
        lane_target_valid[lane] = true;
      }
    }

    out_path.resize(kLaneOffsets.size());
    for (auto &path : out_path) {
      path.header.frame_id = "map";
      path.header.stamp = this->now();
    }

    const double start_y = local_vehicle_position.y();

    for (std::size_t lane = 0; lane < kLaneOffsets.size(); ++lane) {
      if (!lane_target_valid[lane]) {
        continue;
      }

      const auto &local_goal = local_lane_targets[lane];
      const double xf = local_goal.x();
      if (xf <= 0.25) {
        continue;
      }

      const double ps = start_y;
      const double pf = local_goal.y();
      const double xf_squared = xf * xf;
      const double xf_cubed = xf_squared * xf;
      const double xf_fourth = xf_cubed * xf;
      const double xf_fifth = xf_fourth * xf;
      if (std::abs(xf_fifth) < 1e-9) {
        continue;
      }

      const double x_interval = sample_interval_;
      const int steps = static_cast<int>(xf / x_interval);
      if (steps <= 0) {
        continue;
      }

      std::vector<double> x_samples;
      x_samples.reserve(steps);
      for (int i = 0; i < steps; ++i) {
        x_samples.emplace_back(static_cast<double>(i) * x_interval);
      }

      auto &lattice_path = out_path[lane];
      // Cubic (3차) with y/y' = [ps,0] -> [pf,vf] at x=0->xf, vf from target heading
      const double delta = pf - ps;
      const auto normalize_angle = [](double a) {
        while (a > M_PI) a -= 2 * M_PI;
        while (a < -M_PI) a += 2 * M_PI;
        return a;
      };
      const double path_heading = computePathHeading(ref_path, required_index);
      const double delta_heading = normalize_angle(path_heading - reference_theta);
      double vf = std::tan(delta_heading); // desired slope at goal in local frame
      const double slope_limit = 5.0;      // prevent blow-up near ±90 deg
      vf = std::clamp(vf, -slope_limit, slope_limit);

      std::array<double, 4> coef{};
      coef[0] = ps;
      coef[1] = 0.0;
      coef[2] = (3.0 * delta / xf_squared) - (vf / xf);
      coef[3] = (vf * xf - 2.0 * delta) / xf_cubed;

      const auto localHeading = [&coef](double x) {
        const double dy_dx = 3.0 * coef[3] * x * x + 2.0 * coef[2] * x + coef[1];
        return std::atan2(dy_dx, 1.0);
      };

      for (double x : x_samples) {
        double y = ((coef[3] * x + coef[2]) * x + coef[1]) * x + coef[0];
        Eigen::Vector3d local_point(x, y, 1.0);
        Eigen::Vector3d global_point = trans_matrix * local_point;
        const double world_yaw = reference_theta + localHeading(x);

        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = global_point.x();
        pose.pose.position.y = global_point.y();
        pose.pose.position.z = 0.0;
        pose.pose.orientation = yawToQuaternion(world_yaw);
        lattice_path.poses.emplace_back(pose);
      }

      geometry_msgs::msg::PoseStamped goal_pose;
      goal_pose.pose.position.x = world_lane_targets[lane].x();
      goal_pose.pose.position.y = world_lane_targets[lane].y();
      goal_pose.pose.position.z = 0.0;
      const double goal_heading = reference_theta + localHeading(xf);
      goal_pose.pose.orientation = yawToQuaternion(goal_heading);
      lattice_path.poses.emplace_back(goal_pose);
    }

    const double remaining_planned_distance =
        std::max(0.0, lookahead_distance - target_distance);
    double remaining_tail_distance = remaining_planned_distance;
    int current_index = required_index;
    const int path_size = static_cast<int>(ref_path.poses.size());
    int tail_steps = 0;
    const int max_tail_steps = path_size; // one full lap max
    while (remaining_tail_distance > 0.0 && tail_steps < max_tail_steps) {
      int next_index = (current_index + 1) % path_size;
      const auto &current_pose = ref_path.poses[current_index].pose.position;
      const auto &next_pose = ref_path.poses[next_index].pose.position;
      const double segment_length =
          std::hypot(next_pose.x - current_pose.x,
                     next_pose.y - current_pose.y);
      if (segment_length < 1e-6) {
        current_index = next_index;
        ++tail_steps;
        continue;
      }
      for (std::size_t lane = 0; lane < kLaneOffsets.size(); ++lane) {
        if (out_path[lane].poses.empty()) {
          continue;
        }
        Eigen::Vector2d lane_point = lanePointFromBoundaries(
            left_boundary, ref_path, right_boundary, next_index,
            kLaneOffsets[lane]);

        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = lane_point.x();
        pose.pose.position.y = lane_point.y();
        pose.pose.position.z = 0.0;
        const double path_heading = computePathHeading(ref_path, next_index);
        pose.pose.orientation = yawToQuaternion(path_heading);
        out_path[lane].poses.emplace_back(pose);
      }

      remaining_tail_distance -= segment_length;
      current_index = next_index;
      ++tail_steps;
    }

    return out_path;
  }

  geometry_msgs::msg::Quaternion yawToQuaternion(double yaw) const {
    geometry_msgs::msg::Quaternion q;
    const double half_yaw = yaw * 0.5;
    q.x = 0.0;
    q.y = 0.0;
    q.z = std::sin(half_yaw);
    q.w = std::cos(half_yaw);
    return q;
  }

  std::optional<double> vehicleYawFromOdom(
      const nav_msgs::msg::Odometry &odom) const {
    const auto &q = odom.pose.pose.orientation;
    const double norm_sq =
        q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (norm_sq < 1e-12) {
      return std::nullopt;
    }
    const double yaw =
        std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                   1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return yaw;
  }

  void publishAllLatticePaths(const std::vector<nav_msgs::msg::Path> &paths) {
    auto lattice_pub_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    while (lattice_path_publishers_.size() < paths.size()) {
      const auto idx = lattice_path_publishers_.size() + 1;
      const auto topic_name = "/lattice_path_" + std::to_string(idx);
      lattice_path_publishers_.push_back(
          this->create_publisher<nav_msgs::msg::Path>(topic_name,
                                                      lattice_pub_qos));
    }

    for (std::size_t i = 0; i < paths.size(); ++i) {
      lattice_path_publishers_[i]->publish(paths[i]);
    }
  }

  void publishLatticeMarkers(
      const std::vector<nav_msgs::msg::Path> &paths,
      std::optional<std::size_t> selected_index) {
    if (!lattice_marker_pub_) {
      return;
    }

    visualization_msgs::msg::MarkerArray markers;
    if (paths.empty()) {
      visualization_msgs::msg::Marker clear_marker;
      clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
      markers.markers.push_back(clear_marker);
      lattice_marker_pub_->publish(markers);
      return;
    }

    const auto stamp = this->now();
    for (std::size_t i = 0; i < paths.size(); ++i) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id =
          paths[i].header.frame_id.empty() ? "map" : paths[i].header.frame_id;
      marker.header.stamp = stamp;
      marker.ns = "lattice_paths";
      marker.id = static_cast<int>(i);
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.x = 0.1;
      marker.color.a = 1.0f;
      const bool highlight =
          selected_index.has_value() && selected_index.value() == i;
      if (highlight) {
        marker.color.r = 0.95f;
        marker.color.g = 0.25f;
        marker.color.b = 0.25f;
      } else {
        marker.color.r = 0.2f;
        marker.color.g = 0.8f;
        marker.color.b = 0.2f;
      }
      marker.pose.orientation.w = 1.0;
      marker.points.reserve(paths[i].poses.size());
      for (const auto &pose : paths[i].poses) {
        geometry_msgs::msg::Point point;
        point.x = pose.pose.position.x;
        point.y = pose.pose.position.y;
        point.z = pose.pose.position.z;
        marker.points.push_back(point);
      }
      markers.markers.push_back(marker);
    }

    lattice_marker_pub_->publish(markers);
  }

  double computePathHeading(const nav_msgs::msg::Path &ref_path,
                            int index) const {
    if (ref_path.poses.size() < 2) {
      return 0.0;
    }
    const int size = static_cast<int>(ref_path.poses.size());
    if (size == 1) {
      return 0.0;
    }
    int normalized_index = index % size;
    if (normalized_index < 0) {
      normalized_index += size;
    }
    int prev_index = (normalized_index - 1 + size) % size;
    int next_index = (normalized_index + 1) % size;
    const auto &prev_pose = ref_path.poses[prev_index].pose.position;
    const auto &next_pose = ref_path.poses[next_index].pose.position;
    double dx = next_pose.x - prev_pose.x;
    double dy = next_pose.y - prev_pose.y;
    if (std::abs(dx) < 1e-6 && std::abs(dy) < 1e-6) {
      const auto &current_pose =
          ref_path.poses[normalized_index].pose.position;
      dx = next_pose.x - current_pose.x;
      dy = next_pose.y - current_pose.y;
    }
    if (std::abs(dx) < 1e-6 && std::abs(dy) < 1e-6) {
      return 0.0;
    }
    return std::atan2(dy, dx);
  }

  int findClosestPathIndex(const nav_msgs::msg::Path &ref_path, double x,
                           double y) const {
    if (ref_path.poses.empty()) {
      return -1;
    }
    double best_distance = std::numeric_limits<double>::infinity();
    int best_index = -1;
    for (std::size_t i = 0; i < ref_path.poses.size(); ++i) {
      const auto &pose = ref_path.poses[i].pose.position;
      const double dx = pose.x - x;
      const double dy = pose.y - y;
      const double distance = std::hypot(dx, dy);
      if (distance < best_distance) {
        best_distance = distance;
        best_index = static_cast<int>(i);
      }
    }
    return best_index;
  }

  int advancePathIndexByDistance(const nav_msgs::msg::Path &ref_path,
                                 int start_index,
                                 double distance_threshold) const {
    const int path_size = static_cast<int>(ref_path.poses.size());
    if (path_size == 0 || distance_threshold <= 0.0) {
      return std::clamp(start_index, 0, std::max(0, path_size - 1));
    }
    int normalized_start = start_index % path_size;
    if (normalized_start < 0) {
      normalized_start += path_size;
    }

    int current_index = normalized_start;
    double remaining_distance = distance_threshold;
    const int max_steps = path_size; // guard: only walk one lap max
    for (int steps = 0; steps < max_steps && remaining_distance > 0.0; ++steps) {
      int next_index = (current_index + 1) % path_size;
      const auto &current_pose = ref_path.poses[current_index].pose.position;
      const auto &next_pose = ref_path.poses[next_index].pose.position;
      const double segment_length =
          std::hypot(next_pose.x - current_pose.x,
                     next_pose.y - current_pose.y);
      if (segment_length >= remaining_distance) {
        return next_index;
      }
      remaining_distance -= segment_length;
      current_index = next_index;
    }
    return current_index;
  }

  Eigen::Vector2d pointFromPath(const nav_msgs::msg::Path &path,
                                int index) const {
    if (path.poses.empty()) {
      return Eigen::Vector2d::Zero();
    }
    const int size = static_cast<int>(path.poses.size());
    // Wrap indices so closed-loop tracks do not stall at the seam
    int wrapped_index = index % size;
    if (wrapped_index < 0) {
      wrapped_index += size;
    }
    const auto &pos = path.poses[wrapped_index].pose.position;
    return Eigen::Vector2d(pos.x, pos.y);
  }

  Eigen::Vector2d lanePointFromBoundaries(
      const nav_msgs::msg::Path &left_path,
      const nav_msgs::msg::Path &center_path,
      const nav_msgs::msg::Path &right_path,
      int index, double offset) const {
    const bool has_left = !left_path.poses.empty();
    const bool has_right = !right_path.poses.empty();
    const bool has_center = !center_path.poses.empty();

    if (!has_left || !has_right) {
      if (has_center) {
        return pointFromPath(center_path, index);
      }
      if (has_left) {
        return pointFromPath(left_path, index);
      }
      if (has_right) {
        return pointFromPath(right_path, index);
      }
      return Eigen::Vector2d::Zero();
    }

    if (std::abs(offset) < 1e-6 && has_center) {
      return pointFromPath(center_path, index);
    }

    const Eigen::Vector2d left = pointFromPath(left_path, index);
    const Eigen::Vector2d right = pointFromPath(right_path, index);
    const Eigen::Vector2d delta = right - left;
    if (delta.norm() < 1e-5) {
      if (has_center) {
        return pointFromPath(center_path, index);
      }
      return left;
    }

    const double ratio = offsetToRatio(offset);
    return left + ratio * delta;
  }

  std::size_t closestLaneIndex(double desired_offset) const {
    double best = std::numeric_limits<double>::max();
    std::size_t best_idx = 0;
    for (std::size_t i = 0; i < kLaneOffsets.size(); ++i) {
      double d = std::abs(kLaneOffsets[i] - desired_offset);
      if (d < best) {
        best = d;
        best_idx = i;
      }
    }
    return best_idx;
  }

  std::size_t baseLaneIndex() const {
    return closestLaneIndex(base_lane_offset_);
  }

  nav_msgs::msg::Path buildCenterFromBoundaries(
      const nav_msgs::msg::Path &left_path,
      const nav_msgs::msg::Path &right_path) {
    nav_msgs::msg::Path center;
    if (left_path.poses.size() < 2 || right_path.poses.size() < 2) {
      return center;
    }

    const auto clampIndex = [](std::size_t idx, std::size_t size) {
      if (size == 0) {
        return static_cast<std::size_t>(0);
      }
      return std::min(idx, size - 1);
    };

    const std::size_t point_count =
        std::max(left_path.poses.size(), right_path.poses.size());
    center.header.frame_id =
        left_path.header.frame_id.empty() ? right_path.header.frame_id
                                          : left_path.header.frame_id;
    if (center.header.frame_id.empty()) {
      center.header.frame_id = "map";
    }
    center.header.stamp = this->now();
    center.poses.reserve(point_count);

    for (std::size_t i = 0; i < point_count; ++i) {
      const std::size_t left_idx = clampIndex(i, left_path.poses.size());
      const std::size_t right_idx = clampIndex(i, right_path.poses.size());
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x =
          0.5 * (left_path.poses[left_idx].pose.position.x +
                 right_path.poses[right_idx].pose.position.x);
      pose.pose.position.y =
          0.5 * (left_path.poses[left_idx].pose.position.y +
                 right_path.poses[right_idx].pose.position.y);
      pose.pose.position.z = 0.0;
      pose.pose.orientation.w = 1.0;
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = 0.0;
      center.poses.emplace_back(pose);
    }

    return center;
  }

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr left_boundary_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr right_boundary_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr status_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr
      object_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr lattice_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      lattice_marker_pub_;
  std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr>
      lattice_path_publishers_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool has_path_{false};
  bool has_left_boundary_{false};
  bool has_right_boundary_{false};
  bool has_status_{false};
  bool has_objects_{false};

  nav_msgs::msg::Path current_path_;
  nav_msgs::msg::Path left_boundary_path_;
  nav_msgs::msg::Path right_boundary_path_;
  nav_msgs::msg::Odometry current_status_;
  vision_msgs::msg::Detection2DArray current_objects_;

  double lidar_range_{10.0};
  double min_forward_distance_{1.0};
  double max_forward_distance_{8.0};
  double look_time_horizon_{1.5};
  double fixed_forward_distance_{6.5};
  double sample_interval_{0.01};
  double max_local_goal_distance_{1.5};
  double vehicle_length_{0.3302};
  double vehicle_width_{0.2032};
  double collision_margin_{0.1};
  double object_trigger_distance_{3.5};
  double obstacle_inflate_margin_{0.2};
  double obstacle_forward_distance_{0.5};
  double base_lane_offset_{0.0};
  double vehicle_radius_{0.25};
  double lane_switch_cooldown_sec_{0.5};
  std::optional<std::size_t> last_selected_lane_;
  rclcpp::Time last_switch_time_{};
  std::size_t fallback_lane_index_{2};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LatticePlanner>());
  rclcpp::shutdown();
  return 0;
}
