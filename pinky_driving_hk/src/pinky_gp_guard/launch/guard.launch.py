"""guard 실행 (각 로봇에서). 사용: ros2 launch pinky_gp_guard guard.launch.py robot_id:=robot_b
params 생략 시 config/guard_<robot_id>.yaml. 매핑: params:=.../guard_robot_a_mapping.yaml"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')
    default = PathJoinSubstitution([FindPackageShare('pinky_gp_guard'), 'config', ['guard_', robot_id, '.yaml']])
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', description='robot_a | robot_b'),
        DeclareLaunchArgument('params', default_value=default),
        Node(package='pinky_gp_guard', executable='guard_node', name='gp_guard',
             parameters=[LaunchConfiguration('params')], output='screen'),
    ])
