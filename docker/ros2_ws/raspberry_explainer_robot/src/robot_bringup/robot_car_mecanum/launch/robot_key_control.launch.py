# minimal_velocity_smoother.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_car_mecanum',
            executable='key_control',
            name='key_control',
            output='screen',
            parameters=[{
                # 输入输出话题配置
                'use_stamped': False,      # 原始速度输入
                'cmd_vel': 'cmd_vel_raw',        # 平滑后输出
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(
                    get_package_share_directory("robot_car_mecanum"),
                    'launch',
                    'robot_volecity_smoother.launch.py'
                ),
            ])
        )
    ])