# minimal_velocity_smoother.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[{
                # 输入输出话题配置
                'velocity_topic': 'cmd_vel_raw',      # 原始速度输入
                'smoothed_cmd_vel': 'mecanum_drive_controller/reference',        # 平滑后输出
                
                # 不需要odom反馈的开环模式
                'odometry_topic': '',                 # 置空，不使用里程计反馈
                
                # 运动限制参数
                'max_velocity': [1.0, 0.0, 2.0],     # [vx, vy, vθ]
                'max_accel': [3.0, 0.0, 3.0],        # 加速度限制
                'max_decel': [3.0, 0.0, 3.0],        # 减速度限制
                
                # 控制频率
                'frequency': 20.0,
                
                # 开环模式
                'feedback': False,                   # 关闭反馈
            }]
        )
    ])