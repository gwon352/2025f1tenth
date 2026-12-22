#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "lidar_object_tracker/lidar_object_tracker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d.hpp"
#include "vision_msgs/msg/object_hypothesis_with_pose.hpp"

namespace lidar_object_tracker
{

LidarObjectTracker::LidarObjectTracker(const rclcpp::NodeOptions & options)
: rclcpp::Node("lidar_object_tracker", options)
{
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  cluster_tolerance_ = this->declare_parameter<double>("cluster_tolerance", cluster_tolerance_);
  min_cluster_size_ = this->declare_parameter<int>("min_cluster_size", min_cluster_size_);
  max_cluster_size_ = this->declare_parameter<int>("max_cluster_size", max_cluster_size_);
  max_association_distance_ = this->declare_parameter<double>(
    "max_association_distance", max_association_distance_);
  const double track_timeout = this->declare_parameter<double>("track_timeout", 0.8);
  track_timeout_ = rclcpp::Duration::from_seconds(track_timeout);
  marker_scale_ = this->declare_parameter<double>("marker_scale", marker_scale_);
  frame_id_ = this->declare_parameter<std::string>("frame_id", frame_id_);
  target_frame_ = this->declare_parameter<std::string>("target_frame", target_frame_);
  const double tf_timeout = this->declare_parameter<double>("tf_timeout", tf_timeout_.seconds());
  tf_timeout_ = rclcpp::Duration::from_seconds(tf_timeout);
  path_topic_ = this->declare_parameter<std::string>("path_topic", path_topic_);
  left_boundary_topic_ = this->declare_parameter<std::string>("left_boundary_topic", left_boundary_topic_);
  right_boundary_topic_ = this->declare_parameter<std::string>("right_boundary_topic", right_boundary_topic_);
  lateral_tolerance_ = this->declare_parameter<double>("lateral_tolerance", lateral_tolerance_);
  enable_path_filter_ = this->declare_parameter<bool>("enable_path_filter", enable_path_filter_);
  enable_boundary_filter_ = this->declare_parameter<bool>(
    "enable_boundary_filter", enable_boundary_filter_);
  boundary_inset_margin_ = this->declare_parameter<double>(
    "boundary_inset_margin", boundary_inset_margin_);
  min_forward_x_ = this->declare_parameter<double>("min_forward_x", min_forward_x_);
  assume_static_obstacles_ = this->declare_parameter<bool>(
    "assume_static_obstacles", assume_static_obstacles_);
  scan_topic_ = this->declare_parameter<std::string>("scan_topic", scan_topic_);

  detections_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("tracked_detections", 10);
  markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("tracked_markers", 10);

  RCLCPP_INFO(get_logger(),
    "Listening to scan topic '%s' (sensor frame: %s) -> publishing in '%s'",
    scan_topic_.c_str(), frame_id_.c_str(), target_frame_.c_str());

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&LidarObjectTracker::scanCallback, this, std::placeholders::_1));

  if (enable_path_filter_) {
    auto path_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      path_topic_, path_qos,
      std::bind(&LidarObjectTracker::pathCallback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(),
      "Path ROI enabled. Subscribing to '%s' with lateral tolerance %.2f m",
      path_topic_.c_str(), lateral_tolerance_);
  } else {
    RCLCPP_WARN(get_logger(), "Path ROI disabled. All detections will be used.");
  }

  if (enable_boundary_filter_) {
    auto boundary_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();
    left_boundary_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      left_boundary_topic_, boundary_qos,
      std::bind(&LidarObjectTracker::leftBoundaryCallback, this, std::placeholders::_1));
    right_boundary_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      right_boundary_topic_, boundary_qos,
      std::bind(&LidarObjectTracker::rightBoundaryCallback, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(),
      "Boundary ROI enabled. Using '%s' (left) and '%s' (right) to suppress static walls.",
      left_boundary_topic_.c_str(), right_boundary_topic_.c_str());
  } else {
    RCLCPP_INFO(
      get_logger(),
      "Boundary ROI disabled. Only center-path filtering will be applied to detections.");
  }
}

void LidarObjectTracker::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  const std::string source_frame =
    msg->header.frame_id.empty() ? frame_id_ : msg->header.frame_id;
  if (!frame_id_.empty() && source_frame != frame_id_) {
    RCLCPP_WARN_ONCE(
      get_logger(), "Incoming scan frame '%s' does not match expected '%s'",
      source_frame.c_str(), frame_id_.c_str());
  }

  const rclcpp::Time stamp = msg->header.stamp;
  auto points = laserScanToPoints(*msg);
  auto raw_detections = clusterDetections(points);

  auto detections = transformDetections(raw_detections, source_frame, target_frame_, stamp);
  if (!raw_detections.empty() && detections.empty() && source_frame != target_frame_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Skipping update. Transform from %s to %s unavailable",
      source_frame.c_str(), target_frame_.c_str());
    return;
  }

  if (enable_path_filter_) {
    detections = filterDetectionsByPath(detections);
  }
  if (enable_boundary_filter_) {
    detections = filterDetectionsByBoundary(detections);
  }

  updateTracks(detections, stamp);
  publishDetections(stamp);
  publishMarkers(stamp);
}

std::vector<Point2D> LidarObjectTracker::laserScanToPoints(
  const sensor_msgs::msg::LaserScan & scan) const
{
  std::vector<Point2D> points;
  points.reserve(scan.ranges.size());

  double angle = scan.angle_min;
  for (const float range : scan.ranges) {
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      angle += scan.angle_increment;
      continue;
    }

    const double x = range * std::cos(angle);
    const double y = range * std::sin(angle);
    if (x < min_forward_x_) {
      angle += scan.angle_increment;
      continue;
    }

    points.push_back(Point2D{x, y});
    angle += scan.angle_increment;
  }
  return points;
}

std::vector<Detection> LidarObjectTracker::clusterDetections(const std::vector<Point2D> & points) const
{
  std::vector<Detection> detections;
  if (points.empty()) {
    return detections;
  }

  std::vector<Point2D> cluster;
  cluster.reserve(static_cast<std::size_t>(std::max(1, min_cluster_size_)));
  const bool limit_cluster = max_cluster_size_ > 0;

  auto finalize_cluster = [&](std::vector<Point2D> & cluster_points) {
    if (cluster_points.empty()) {
      return;
    }
    if (static_cast<int>(cluster_points.size()) < min_cluster_size_) {
      cluster_points.clear();
      return;
    }
    if (limit_cluster && static_cast<int>(cluster_points.size()) > max_cluster_size_) {
      cluster_points.clear();
      return;
    }

    Detection detection;
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const auto & p : cluster_points) {
      sum_x += p.x;
      sum_y += p.y;
    }

    detection.size = cluster_points.size();
    detection.centroid.x = sum_x / static_cast<double>(detection.size);
    detection.centroid.y = sum_y / static_cast<double>(detection.size);

    double radius = 0.0;
    for (const auto & p : cluster_points) {
      const double dist = std::hypot(p.x - detection.centroid.x, p.y - detection.centroid.y);
      radius = std::max(radius, dist);
    }
    detection.radius = radius;
    detections.push_back(detection);
    cluster_points.clear();
  };

  cluster.push_back(points.front());
  for (std::size_t i = 1; i < points.size(); ++i) {
    const auto & prev = cluster.back();
    const auto & current = points[i];
    const double distance = std::hypot(current.x - prev.x, current.y - prev.y);
    if (distance <= cluster_tolerance_) {
      cluster.push_back(current);
    } else {
      finalize_cluster(cluster);
      cluster.push_back(current);
    }
  }

  finalize_cluster(cluster);
  return detections;
}

std::vector<Detection> LidarObjectTracker::transformDetections(
  const std::vector<Detection> & detections, const std::string & source_frame,
  const std::string & target_frame, const rclcpp::Time & stamp)
{
  if (detections.empty()) {
    return detections;
  }

  if (source_frame.empty() || target_frame.empty() || source_frame == target_frame) {
    return detections;
  }

  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(
      target_frame, source_frame, stamp, tf_timeout_);
  } catch (const tf2::TransformException & ex) {
    // Fallback to latest available transform (no timeout overload) to avoid dropping detections
    try {
      transform = tf_buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Transform at stamp unavailable (%s -> %s). Using latest TF instead.",
        source_frame.c_str(), target_frame.c_str());
    } catch (const tf2::TransformException & ex2) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Transform lookup failed (%s -> %s): %s",
        source_frame.c_str(), target_frame.c_str(), ex2.what());
      return {};
    }
  }

  std::vector<Detection> result = detections;
  for (auto & detection : result) {
    geometry_msgs::msg::PointStamped in;
    geometry_msgs::msg::PointStamped out;
    in.header.frame_id = source_frame;
    in.header.stamp = stamp;
    in.point.x = detection.centroid.x;
    in.point.y = detection.centroid.y;
    in.point.z = 0.0;
    tf2::doTransform(in, out, transform);
    detection.centroid.x = out.point.x;
    detection.centroid.y = out.point.y;
  }
  return result;
}

std::vector<Detection> LidarObjectTracker::filterDetectionsByPath(
  const std::vector<Detection> & detections) const
{
  if (detections.empty()) {
    return detections;
  }

  std::lock_guard<std::mutex> lock(path_mutex_);
  if (path_points_.size() < 2) {
    RCLCPP_WARN_ONCE(
      get_logger(), "Path data not available yet; skipping ROI filtering");
    return detections;
  }

  std::vector<Detection> filtered;
  filtered.reserve(detections.size());
  for (const auto & detection : detections) {
    const double distance = distanceToPath(detection.centroid);
    if (distance <= lateral_tolerance_) {
      filtered.push_back(detection);
    }
  }

  return filtered;
}

std::vector<Detection> LidarObjectTracker::filterDetectionsByBoundary(
  const std::vector<Detection> & detections) const
{
  if (detections.empty()) {
    return detections;
  }

  std::vector<Point2D> polygon_copy;
  {
    std::lock_guard<std::mutex> lock(path_mutex_);
    if (boundary_polygon_.size() < 3) {
      RCLCPP_WARN_ONCE(
        get_logger(), "Boundary data not available yet; skipping boundary ROI filtering");
      return detections;
    }
    polygon_copy = boundary_polygon_;
  }

  auto pointInPolygon = [](const std::vector<Point2D> & polygon, const Point2D & point) {
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
      const auto &pi = polygon[i];
      const auto &pj = polygon[j];
      const bool y_check = (pi.y > point.y) != (pj.y > point.y);
      if (!y_check) {
        continue;
      }
      const double denom = (pj.y - pi.y);
      const double x_intersect =
        denom == 0.0 ? pi.x : (pj.x - pi.x) * (point.y - pi.y) / denom + pi.x;
      if (point.x < x_intersect) {
        inside = !inside;
      }
    }
    return inside;
  };

  std::vector<Detection> filtered;
  filtered.reserve(detections.size());
  for (const auto & detection : detections) {
    if (pointInPolygon(polygon_copy, detection.centroid)) {
      filtered.push_back(detection);
    }
  }
  return filtered;
}

void LidarObjectTracker::pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  std::vector<Point2D> updated_points;
  if (!convertPathMessage(msg, updated_points, path_topic_)) {
    return;
  }

  std::lock_guard<std::mutex> lock(path_mutex_);
  path_points_ = std::move(updated_points);
  path_stamp_ = msg->header.stamp;
  path_frame_ = target_frame_;
}

void LidarObjectTracker::leftBoundaryCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  std::vector<Point2D> updated_points;
  if (!convertPathMessage(msg, updated_points, left_boundary_topic_)) {
    return;
  }

  std::lock_guard<std::mutex> lock(path_mutex_);
  left_boundary_points_ = std::move(updated_points);
  rebuildBoundaryPolygonLocked();
}

void LidarObjectTracker::rightBoundaryCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  std::vector<Point2D> updated_points;
  if (!convertPathMessage(msg, updated_points, right_boundary_topic_)) {
    return;
  }

  std::lock_guard<std::mutex> lock(path_mutex_);
  right_boundary_points_ = std::move(updated_points);
  rebuildBoundaryPolygonLocked();
}

bool LidarObjectTracker::convertPathMessage(
  const nav_msgs::msg::Path::SharedPtr & msg, std::vector<Point2D> & points,
  const std::string & topic_name)
{
  if (!msg || msg->poses.size() < 2) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Received empty or too-short Path message on '%s'", topic_name.c_str());
    return false;
  }

  points.clear();
  points.reserve(msg->poses.size());

  const std::string source_frame =
    msg->header.frame_id.empty() ? target_frame_ : msg->header.frame_id;
  const tf2::Duration transform_timeout = tf2::durationFromSec(tf_timeout_.seconds());

  if (source_frame != target_frame_) {
    geometry_msgs::msg::PoseStamped transformed;
    for (const auto & pose : msg->poses) {
      try {
        transformed = tf_buffer_->transform(pose, target_frame_, transform_timeout);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Failed to transform Path pose from %s to %s for '%s': %s",
          source_frame.c_str(), target_frame_.c_str(), topic_name.c_str(), ex.what());
        return false;
      }
      points.push_back(Point2D{transformed.pose.position.x, transformed.pose.position.y});
    }
  } else {
    for (const auto & pose : msg->poses) {
      points.push_back(Point2D{pose.pose.position.x, pose.pose.position.y});
    }
  }

  return true;
}

void LidarObjectTracker::rebuildBoundaryPolygonLocked()
{
  boundary_polygon_.clear();
  if (!enable_boundary_filter_) {
    return;
  }
  if (left_boundary_points_.size() < 3 || right_boundary_points_.size() < 3) {
    return;
  }

  const std::size_t pair_count = std::min(left_boundary_points_.size(), right_boundary_points_.size());
  if (pair_count < 3) {
    return;
  }

  std::vector<Point2D> right_shrunk(pair_count);
  boundary_polygon_.reserve(pair_count * 2);

  for (std::size_t i = 0; i < pair_count; ++i) {
    const auto &left = left_boundary_points_[i];
    const auto &right = right_boundary_points_[i];
    Point2D span{right.x - left.x, right.y - left.y};
    const double length = std::hypot(span.x, span.y);
    Point2D shrink{0.0, 0.0};
    if (length > 1e-3 && boundary_inset_margin_ > 1e-4) {
      const double margin = std::min(boundary_inset_margin_, length * 0.45);
      const double scale = margin / length;
      shrink.x = span.x * scale;
      shrink.y = span.y * scale;
    }
    boundary_polygon_.push_back(Point2D{left.x + shrink.x, left.y + shrink.y});
    right_shrunk[i] = Point2D{right.x - shrink.x, right.y - shrink.y};
  }

  for (auto it = right_shrunk.rbegin(); it != right_shrunk.rend(); ++it) {
    boundary_polygon_.push_back(*it);
  }
}

double LidarObjectTracker::distanceToPath(const Point2D & point) const
{
  if (path_points_.size() < 2) {
    return std::numeric_limits<double>::infinity();
  }

  double min_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < path_points_.size(); ++i) {
    const double distance = distancePointToSegment(point, path_points_[i - 1], path_points_[i]);
    min_distance = std::min(min_distance, distance);
  }
  return min_distance;
}

double LidarObjectTracker::distancePointToSegment(
  const Point2D & p, const Point2D & a, const Point2D & b) const
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double length_sq = dx * dx + dy * dy;
  if (length_sq < 1e-9) {
    return std::hypot(p.x - a.x, p.y - a.y);
  }

  double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / length_sq;
  t = std::clamp(t, 0.0, 1.0);
  const double proj_x = a.x + t * dx;
  const double proj_y = a.y + t * dy;
  return std::hypot(p.x - proj_x, p.y - proj_y);
}

std::array<Point2D, 4> LidarObjectTracker::makeBoundingBox(
  const Point2D & center, double width, double height, double yaw) const
{
  const double half_w = width * 0.5;
  const double half_h = height * 0.5;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  const std::array<Point2D, 4> local{{{half_w, half_h}, {half_w, -half_h}, {-half_w, -half_h}, {-half_w, half_h}}};
  std::array<Point2D, 4> corners{};

  for (std::size_t i = 0; i < local.size(); ++i) {
    corners[i].x = center.x + local[i].x * cos_yaw - local[i].y * sin_yaw;
    corners[i].y = center.y + local[i].x * sin_yaw + local[i].y * cos_yaw;
  }

  return corners;
}

void LidarObjectTracker::updateTracks(
  const std::vector<Detection> & detections, const rclcpp::Time & stamp)
{
  if (tracks_.empty() && detections.empty()) {
    return;
  }

  std::vector<bool> track_claimed(tracks_.size(), false);
  std::vector<int> detection_assignment(detections.size(), -1);

  for (std::size_t i = 0; i < detections.size(); ++i) {
    double best_distance = max_association_distance_;
    int best_track = -1;
    for (std::size_t t = 0; t < tracks_.size(); ++t) {
      if (track_claimed[t]) {
        continue;
      }
      const double distance = std::hypot(
        detections[i].centroid.x - tracks_[t].position.x,
        detections[i].centroid.y - tracks_[t].position.y);
      if (distance < best_distance) {
        best_distance = distance;
        best_track = static_cast<int>(t);
      }
    }

    if (best_track >= 0) {
      Track & track = tracks_[best_track];
      const double dt = (stamp - track.last_update).seconds();
      if (dt > 1e-6) {
        track.velocity.x = (detections[i].centroid.x - track.position.x) / dt;
        track.velocity.y = (detections[i].centroid.y - track.position.y) / dt;
      } else {
        track.velocity.x = 0.0;
        track.velocity.y = 0.0;
      }
      track.position = detections[i].centroid;
      track.radius = std::max(detections[i].radius, 0.15);
      track.last_update = stamp;
      track.age++;
      detection_assignment[i] = best_track;
      track_claimed[best_track] = true;
    }
  }

  for (std::size_t i = 0; i < detections.size(); ++i) {
    if (detection_assignment[i] != -1) {
      continue;
    }
    Track track;
    track.id = next_track_id_++;
    track.position = detections[i].centroid;
    track.velocity = {0.0, 0.0};
    track.radius = std::max(detections[i].radius, 0.15);
    track.last_update = stamp;
    track.age = 1;
    tracks_.push_back(track);
  }

  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [&](const Track & track) {
        return (stamp - track.last_update) > track_timeout_;
      }),
    tracks_.end());
}

void LidarObjectTracker::publishDetections(const rclcpp::Time & stamp)
{
  vision_msgs::msg::Detection2DArray detection_array;
  detection_array.header.stamp = stamp;
  detection_array.header.frame_id = target_frame_;
  detection_array.detections.reserve(tracks_.size());

  for (const auto & track : tracks_) {
    vision_msgs::msg::Detection2D detection;
    detection.header = detection_array.header;

    const double speed = std::hypot(track.velocity.x, track.velocity.y);
    double yaw = 0.0;
    if (!assume_static_obstacles_) {
      yaw = speed > 1e-3 ? std::atan2(track.velocity.y, track.velocity.x) : 0.0;
    }
    const double diameter = std::max(track.radius * 2.0, 0.2);

    detection.bbox.center.position.x = track.position.x;
    detection.bbox.center.position.y = track.position.y;
    detection.bbox.center.theta = yaw;
    detection.bbox.size_x = diameter;
    detection.bbox.size_y = diameter;

    vision_msgs::msg::ObjectHypothesisWithPose track_hypothesis;
    track_hypothesis.hypothesis.class_id = "track_" + std::to_string(track.id);
    track_hypothesis.hypothesis.score = 1.0;
    track_hypothesis.pose.pose.position.x = track.position.x;
    track_hypothesis.pose.pose.position.y = track.position.y;
    track_hypothesis.pose.pose.orientation = headingToQuaternion(yaw);
    detection.results.push_back(track_hypothesis);

    const auto corners = makeBoundingBox(track.position, diameter, diameter, yaw);
    for (std::size_t i = 0; i < corners.size(); ++i) {
      vision_msgs::msg::ObjectHypothesisWithPose corner;
      corner.hypothesis.class_id = "corner_" + std::to_string(i);
      corner.hypothesis.score = 0.0;
      corner.pose.pose.position.x = corners[i].x;
      corner.pose.pose.position.y = corners[i].y;
      detection.results.push_back(corner);
    }

    detection_array.detections.push_back(detection);
  }

  detections_pub_->publish(detection_array);
}

void LidarObjectTracker::publishMarkers(const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray markers;
  markers.markers.reserve(tracks_.size());

  for (const auto & track : tracks_) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = target_frame_;
    marker.header.stamp = stamp;
    marker.ns = "tracked_objects";
    marker.id = track.id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.02;
    marker.scale.y = 0.02;
    marker.scale.z = 0.02;
    marker.color.a = 0.85f;
    marker.color.r = 0.1f;
    marker.color.g = 0.8f;
    marker.color.b = 0.3f;
    marker.lifetime.sec = 0;
    marker.lifetime.nanosec = 400000000;  // fade quickly when track disappears

    const double speed = std::hypot(track.velocity.x, track.velocity.y);
    double yaw = 0.0;
    if (!assume_static_obstacles_) {
      yaw = speed > 1e-3 ? std::atan2(track.velocity.y, track.velocity.x) : 0.0;
    }
    const double diameter = std::max(track.radius * 2.0, 0.2);
    const auto corners = makeBoundingBox(track.position, diameter, diameter, yaw);

    marker.points.reserve(5);
    for (const auto & corner : corners) {
      geometry_msgs::msg::Point point;
      point.x = corner.x;
      point.y = corner.y;
      point.z = 0.0;
      marker.points.push_back(point);
    }
    // Close loop
    if (!marker.points.empty()) {
      marker.points.push_back(marker.points.front());
    }

    markers.markers.push_back(marker);
  }

  markers_pub_->publish(markers);
}

geometry_msgs::msg::Quaternion LidarObjectTracker::headingToQuaternion(double yaw) const
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

}  // namespace lidar_object_tracker

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<lidar_object_tracker::LidarObjectTracker>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
