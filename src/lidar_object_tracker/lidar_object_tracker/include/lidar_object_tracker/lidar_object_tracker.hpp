#ifndef LIDAR_OBJECT_TRACKER__LIDAR_OBJECT_TRACKER_HPP_
#define LIDAR_OBJECT_TRACKER__LIDAR_OBJECT_TRACKER_HPP_

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/path.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace tf2_ros
{
class Buffer;
class TransformListener;
}  // namespace tf2_ros

namespace lidar_object_tracker
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct Detection
{
  Point2D centroid{};
  double radius{0.0};
  std::size_t size{0};
};

struct Track
{
  int id{0};
  Point2D position{};
  Point2D velocity{};
  rclcpp::Time last_update{};
  std::size_t age{0};
  double radius{0.25};
};

class LidarObjectTracker : public rclcpp::Node
{
public:
  explicit LidarObjectTracker(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  std::vector<Point2D> laserScanToPoints(const sensor_msgs::msg::LaserScan & scan) const;
  std::vector<Detection> clusterDetections(const std::vector<Point2D> & points) const;
  void updateTracks(const std::vector<Detection> & detections, const rclcpp::Time & stamp);
  void publishDetections(const rclcpp::Time & stamp);
  void publishMarkers(const rclcpp::Time & stamp);
  geometry_msgs::msg::Quaternion headingToQuaternion(double yaw) const;
  std::vector<Detection> transformDetections(
    const std::vector<Detection> & detections, const std::string & source_frame,
    const std::string & target_frame, const rclcpp::Time & stamp);
  std::vector<Detection> filterDetectionsByPath(const std::vector<Detection> & detections) const;
  std::vector<Detection> filterDetectionsByBoundary(
    const std::vector<Detection> & detections) const;
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void leftBoundaryCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void rightBoundaryCallback(const nav_msgs::msg::Path::SharedPtr msg);
  bool convertPathMessage(
    const nav_msgs::msg::Path::SharedPtr & msg, std::vector<Point2D> & points,
    const std::string & topic_name);
  double distanceToPath(const Point2D & point) const;
  double distancePointToSegment(const Point2D & p, const Point2D & a, const Point2D & b) const;
  std::array<Point2D, 4> makeBoundingBox(
    const Point2D & center, double width, double height, double yaw) const;
  void rebuildBoundaryPolygonLocked();

  double cluster_tolerance_{0.3};  // m between consecutive scan points to belong to same object (0.2~0.5 권장)
  int min_cluster_size_{3};        // 최소 포인트 개수; 노이즈가 많으면 4~6까지 올리기
  int max_cluster_size_{120};      // 벽처럼 긴 클러스터 제거용 상한; 좁은 장애물만 추적하려면 60~90
  double max_association_distance_{0.8};  // m; 트랙-클러스터 매칭 최대 거리 (속도 높을수록 0.8~1.2)
  rclcpp::Duration track_timeout_{rclcpp::Duration(1, 0)};  // s; 업데이트 없을 때 트랙 제거 대기 시간
  double marker_scale_{0.25};  // RViz 구체 지름(m); 실제 장애물 크기에 맞춰 0.2~0.4 추천
  std::string frame_id_{"laser_model0"};  // 입력 LaserScan Frame ID (센서 프레임)
  std::string target_frame_{"map"};       // 추적 결과를 내보낼 고정 프레임
  std::string scan_topic_{"/scan0"};      // 구독할 LaserScan 토픽
  rclcpp::Duration tf_timeout_{rclcpp::Duration::from_seconds(0.3)};  // TF lookup 대기 시간(초)
  std::string path_topic_{"/center_path"};  // nav_msgs/Path 입력 토픽
  std::string left_boundary_topic_{"/left_boundary"};
  std::string right_boundary_topic_{"/right_boundary"};
  double boundary_inset_margin_{0.25};  // 좌우 경계를 안쪽으로 당겨 벽 여유 확보
  double lateral_tolerance_{1.0};  // 경로 좌우 허용 폭 (m)
  bool enable_path_filter_{true};  // true면 경로 기반 ROI 필터 적용
  bool enable_boundary_filter_{true};  // true면 좌/우 경계 기반 ROI 필터 적용
  double min_forward_x_{0.0};  // 라이다 기준 x>=값만 사용 (0이면 후방 제외)
  bool assume_static_obstacles_{true};  // true면 yaw를 0으로 고정해 흔들림 방지

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr left_boundary_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr right_boundary_sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  mutable std::mutex path_mutex_;
  std::vector<Point2D> path_points_;
  std::vector<Point2D> left_boundary_points_;
  std::vector<Point2D> right_boundary_points_;
  std::vector<Point2D> boundary_polygon_;
  rclcpp::Time path_stamp_;
  std::string path_frame_;

  std::vector<Track> tracks_;
  int next_track_id_{0};
};

}  // namespace lidar_object_tracker

#endif  // LIDAR_OBJECT_TRACKER__LIDAR_OBJECT_TRACKER_HPP_
