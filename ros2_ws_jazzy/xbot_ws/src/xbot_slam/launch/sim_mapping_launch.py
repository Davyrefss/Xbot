"""
slam bringup--

usage:
    ros2 launch xbot_slam sim_mapping_launch.py use_slam_toolbox:=true
    ros2 launch xbot_slam sim_mapping_launch.py use_slam_toolbox:=false

save map:
    ros2 run nav2_map_server map_saver_cli -f src/xbot_nav/maps/xbot_rooms
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_share = get_package_share_directory('xbot_sim')
    slam_share = get_package_share_directory('xbot_slam')
    use_slam_toolbox = LaunchConfiguration('use_slam_toolbox')

    simworld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'simworld_bringup_launch.py')),
        launch_arguments={'rviz_config': LaunchConfiguration('rviz_config')}.items(),
    )

    # bringup slam_toolbox or cartographer
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'slam_toolbox_launch.py')),
        condition=IfCondition(use_slam_toolbox),
    )

    cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'cartographer_launch.py')),
        condition=UnlessCondition(use_slam_toolbox),
    )

    return LaunchDescription([
        # 声明参数
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(slam_share, 'rviz', 'slam.rviz')),
        DeclareLaunchArgument(
            'use_slam_toolbox',
            default_value='true',
            choices=['true', 'false'],
            description='true ->bringup SLAM Toolbox,false ->bringup Cartographer'),
        # 启动仿真世界和建图     
        simworld,
        slam_toolbox,
        cartographer,
    ])
