"""S04 위치 추정 + 경로 추종 (각 로봇에서 자기 ROS_DOMAIN_ID로 실행). bringup·guard는 별도로 먼저 실행.

ros2 launch pinky_gp_navigation race_nav.launch.py robot_id:=robot_b map_dir:=$HOME/team5_ws/data/maps/track_a_20261125_v1
  run_follower:=false 로 위치 추정만 먼저 확인할 수 있다 (로봇 정지 상태).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('pinky_gp_navigation')
    params = LaunchConfiguration('params')
    map_dir = LaunchConfiguration('map_dir')
    robot_id = LaunchConfiguration('robot_id')
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', description='robot_a | robot_b (guard 입력 토픽 이름)'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'nav2_race.yaml')),
        DeclareLaunchArgument('map_dir'),
        DeclareLaunchArgument('run_follower', default_value='false'),
        DeclareLaunchArgument('laps', default_value='1'),
        DeclareLaunchArgument('publish_initial_pose', default_value='true'),
        DeclareLaunchArgument('finish_index', default_value='-1', description='공통 결승선 path idx (0=출발선, -1=각자 출발점)'),
        DeclareLaunchArgument('runoff_m', default_value='0.0'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, {'yaml_filename': PathJoinSubstitution([map_dir, 'map.yaml'])}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[params]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server', output='screen',
             parameters=[params], remappings=[('cmd_vel', ['/', robot_id, '/gp/cmd_vel/nav'])]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_race',
             output='screen', parameters=[params]),
        Node(package='pinky_gp_navigation', executable='lap_follower_node', name='gp_lap_follower', output='screen',
             condition=IfCondition(LaunchConfiguration('run_follower')),
             parameters=[{'path_file': PathJoinSubstitution([map_dir, 'path.json']),
                          'robot_id': robot_id,
                          'laps': LaunchConfiguration('laps'),
                          'publish_initial_pose': LaunchConfiguration('publish_initial_pose'),
                          'finish_index': LaunchConfiguration('finish_index'),
                          'runoff_m': LaunchConfiguration('runoff_m')}]),
    ])
