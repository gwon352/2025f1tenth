from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    scan_topic = LaunchConfiguration('scan_topic')
    frame_id = LaunchConfiguration('frame_id')
    target_frame = LaunchConfiguration('target_frame')
    cluster_tolerance = LaunchConfiguration('cluster_tolerance')
    min_cluster_size = LaunchConfiguration('min_cluster_size')
    max_cluster_size = LaunchConfiguration('max_cluster_size')
    max_association_distance = LaunchConfiguration('max_association_distance')
    track_timeout = LaunchConfiguration('track_timeout')
    marker_scale = LaunchConfiguration('marker_scale')
    tf_timeout = LaunchConfiguration('tf_timeout')
    path_topic = LaunchConfiguration('path_topic')
    lateral_tolerance = LaunchConfiguration('lateral_tolerance')
    enable_path_filter = LaunchConfiguration('enable_path_filter')
    min_forward_x = LaunchConfiguration('min_forward_x')
    assume_static_obstacles = LaunchConfiguration('assume_static_obstacles')

    return LaunchDescription([
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan0',
            description='LaserScan topic name.'),
        DeclareLaunchArgument(
            'frame_id',
            default_value='laser_model0',
            description='Expected LaserScan frame identifier (sensor frame).'),
        DeclareLaunchArgument(
            'target_frame',
            default_value='map',
            description='Fixed frame for published poses/markers.'),
        DeclareLaunchArgument(
            'cluster_tolerance',
            default_value='0.35',
            description='Maximum distance between two consecutive scan points to belong to the same cluster.'),
        DeclareLaunchArgument(
            'min_cluster_size',
            default_value='3',
            description='Minimum number of points for a valid detection.'),
        DeclareLaunchArgument(
            'max_cluster_size',
            default_value='150',
            description='Maximum number of points allowed per detection.'),
        DeclareLaunchArgument(
            'max_association_distance',
            default_value='0.8',
            description='Distance threshold used when matching detections to existing tracks.'),
        DeclareLaunchArgument(
            'track_timeout',
            default_value='0.8',
            description='Seconds before a track is removed when not updated.'),
        DeclareLaunchArgument(
            'marker_scale',
            default_value='0.3',
            description='Diameter in meters of visualization markers.'),
        DeclareLaunchArgument(
            'tf_timeout',
            default_value='0.1',
            description='Seconds to wait for TF transform between laser and target frame.'),
        DeclareLaunchArgument(
            'path_topic',
            default_value='/center_path',
            description='nav_msgs/Path topic used as centerline.'),
        DeclareLaunchArgument(
            'lateral_tolerance',
            default_value='1.0',
            description='Allowed lateral distance (m) from center path.'),
        DeclareLaunchArgument(
            'enable_path_filter',
            default_value='true',
            description='Enable/disable path-based ROI filtering.'),
        DeclareLaunchArgument(
            'min_forward_x',
            default_value='0.0',
            description='Ignore LiDAR points with sensor-frame x lower than this value (m).'),
        DeclareLaunchArgument(
            'assume_static_obstacles',
            default_value='true',
            description='If true, fix yaw to zero to avoid jitter for static objects.'),
        Node(
            package='lidar_object_tracker',
            executable='lidar_object_tracker_node',
            name='lidar_object_tracker',
            output='screen',
            parameters=[{
                'scan_topic': scan_topic,
                'frame_id': frame_id,
                'target_frame': target_frame,
                'cluster_tolerance': cluster_tolerance,
                'min_cluster_size': min_cluster_size,
                'max_cluster_size': max_cluster_size,
                'max_association_distance': max_association_distance,
                'track_timeout': track_timeout,
                'marker_scale': marker_scale,
                'tf_timeout': tf_timeout,
                'path_topic': path_topic,
                'lateral_tolerance': lateral_tolerance,
                'enable_path_filter': enable_path_filter,
                'min_forward_x': min_forward_x,
                'assume_static_obstacles': assume_static_obstacles,
            }]
        )
    ])
