from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='lattice_planner',
                executable='lattice_planner_node',
                name='lattice_planner',
                output='screen',
                parameters=[]
            )
        ]
    )
