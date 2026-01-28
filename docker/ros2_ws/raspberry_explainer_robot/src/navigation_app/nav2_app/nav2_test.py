#!/usr/bin/env python3
# Copyright 2021 Samsung Research America
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration
import math
import sys
import threading
import time
import signal

"""
实时导航控制程序
支持持续接收目标位姿输入，实时显示导航进度
每次导航任务后自动回到初始位置
"""

def signal_handler(sig, frame):
    """处理Ctrl+C信号"""
    print("\n\n收到退出信号，正在清理资源...")
    sys.exit(0)

signal.signal(signal.SIGINT, signal_handler)

def euler_to_quaternion(yaw_rad):
    """将偏航角转换为四元数"""
    cy = math.cos(yaw_rad * 0.5)
    sy = math.sin(yaw_rad * 0.5)
    return cy, 0.0, 0.0, sy  # 返回 w, x, y, z


def get_user_goal_async(input_prompt):
    """异步获取用户输入的目标位姿"""
    print(input_prompt)
    print("输入格式: x y yaw_degrees")
    print("示例: 1.0 0.5 45.0")
    print("输入 'q' 退出程序")
    print("输入 'r' 重新输入")
    print("-" * 50)
    
    while True:
        try:
            user_input = input("请输入目标位姿: ").strip()
            
            if user_input.lower() == 'q':
                return None, "quit"
            elif user_input.lower() == 'r':
                return None, "retry"
            
            parts = user_input.split()
            if len(parts) != 3:
                print("错误: 请输入3个数值 (x, y, yaw_degrees)")
                print("示例: 1.0 0.5 45.0")
                continue
                
            x = float(parts[0])
            y = float(parts[1])
            yaw_degrees = float(parts[2])
            
            # 将角度转换为弧度
            yaw_rad = math.radians(yaw_degrees)
            
            return (x, y, yaw_rad), "success"
            
        except ValueError:
            print("错误: 请输入有效的数字")
        except KeyboardInterrupt:
            return None, "quit"


def create_pose(x, y, yaw_rad, frame_id='map', navigator=None):
    """创建位姿消息"""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    if navigator:
        pose.header.stamp = navigator.get_clock().now().to_msg()
    else:
        pose.header.stamp = rclpy.clock.Clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    
    # 计算四元数
    cy = math.cos(yaw_rad * 0.5)
    sy = math.sin(yaw_rad * 0.5)
    pose.pose.orientation.w = cy
    pose.pose.orientation.z = sy
    
    return pose


def navigate_with_feedback(navigator, target_pose, target_name="目标点", update_interval=1.0):
    """
    导航到目标点并实时显示进度
    
    Args:
        navigator: 导航器对象
        target_pose: 目标位姿
        target_name: 目标点名称
        update_interval: 进度更新间隔(秒)
    
    Returns:
        bool: 导航是否成功
    """
    print(f"\n 开始导航到: {target_name}")
    print(f"目标位置: x={target_pose.pose.position.x:.2f}, y={target_pose.pose.position.y:.2f}")
    print(f"目标朝向: {math.degrees(2*math.asin(target_pose.pose.orientation.z)):.1f}°")
    print("-" * 50)
    
    # 开始导航
    navigator.goToPose(target_pose)
    
    feedback_count = 0
    start_time = time.time()
    last_feedback_time = start_time
    
    while not navigator.isTaskComplete():
        current_time = time.time()
        
        # 定期获取和显示反馈
        if current_time - last_feedback_time >= update_interval:
            feedback = navigator.getFeedback()
            if feedback:
                # 计算已用时间和剩余时间
                elapsed_time = current_time - start_time
                remaining_time = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
                
                # 获取当前位置
                current_pose = None
                try:
                    # 注意：BasicNavigator可能不直接提供当前位置
                    # 这里我们使用反馈中的信息
                    if hasattr(feedback, 'current_pose'):
                        current_pose = feedback.current_pose
                except:
                    pass
                
                # 显示进度信息
                feedback_count += 1
                print(f"[{feedback_count}] 进度反馈:")
                print(f"  已用时: {elapsed_time:.1f}s")
                print(f"  预计剩余: {remaining_time:.1f}s")
                print(f"  总距离: {feedback.distance_remaining:.2f}m" if hasattr(feedback, 'distance_remaining') else "")
                
                # 检查是否超时
                if elapsed_time > 300:  # 5分钟超时
                    print(" 导航超时，取消任务")
                    navigator.cancelTask()
                    return False
                
                last_feedback_time = current_time
        
        # 短暂休眠以减少CPU占用
        time.sleep(0.1)
    
    # 获取导航结果
    result = navigator.getResult()
    elapsed_time = time.time() - start_time
    
    if result == TaskResult.SUCCEEDED:
        print(f"\n 导航成功到达: {target_name}")
        print(f"总计用时: {elapsed_time:.1f}秒")
        return True
    elif result == TaskResult.CANCELED:
        print(f"\n 导航被取消: {target_name}")
        return False
    elif result == TaskResult.FAILED:
        error_code, error_msg = navigator.getTaskError()
        print(f"\n 导航失败: {target_name}")
        print(f"错误代码: {error_code}")
        print(f"错误信息: {error_msg}")
        return False
    else:
        print(f"\n 未知导航结果: {target_name}")
        return False


def main() -> None:
    rclpy.init()
    
    # 创建导航器
    navigator = BasicNavigator()
    
    # 定义初始位置
    initial_position = (0.0, 0.0, 0.0)  # x, y, yaw_rad
    initial_pose = create_pose(*initial_position, navigator=navigator)
    
    print("="*60)
    print(" 实时机器人导航控制系统")
    print("="*60)
    print("\n正在初始化导航系统...")
    
    # 设置初始位姿
    navigator.setInitialPose(initial_pose)
    print(" 已设置初始位姿: x=0.0, y=0.0, yaw=0.0°")
    
    # 等待导航系统激活
    print("等待导航系统激活...")
    navigator.waitUntilNav2Active()
    print(" 导航系统已激活并准备就绪!")
    
    task_count = 0
    
    # 主循环
    while True:
        print("\n" + "="*60)
        print(f" 导航任务 #{task_count + 1}")
        print("="*60)
        
        # 获取用户输入的目标
        user_input, status = get_user_goal_async(
            f"\n当前位置: 初始点 (x=0.0, y=0.0, 朝向=0.0°)"
        )
        
        if status == "quit":
            print("\n 退出程序...")
            break
        elif status == "retry":
            print("重新输入目标位姿...")
            continue
        
        target_x, target_y, target_yaw = user_input
        task_count += 1
        
        # 创建目标位姿
        target_pose = create_pose(target_x, target_y, target_yaw, navigator=navigator)
        target_degrees = math.degrees(target_yaw)
        target_description = f"目标点 (x={target_x:.2f}, y={target_y:.2f}, 朝向={target_degrees:.1f}°)"
        
        # 第一步：导航到目标点
        print(f"\n 任务步骤 1/2: 前往目标点")
        success_to_target = navigate_with_feedback(navigator, target_pose, target_description)
        
        if success_to_target:
            # 在目标点短暂停留
            print(f" 在目标点停留 2 秒...")
            time.sleep(2.0)
            
            # 第二步：返回初始位置
            print(f"\n 任务步骤 2/2: 返回初始位置")
            initial_pose = create_pose(*initial_position, navigator=navigator)
            navigator.setInitialPose(initial_pose)
        else:
            print(" 前往目标点失败，尝试返回初始位置...")
            # 尝试返回初始位置
            initial_pose = create_pose(*initial_position, navigator=navigator)
            navigate_with_feedback(navigator, initial_pose, "安全返回初始位置")
            navigator.setInitialPose(initial_pose)
        
        print(f" 任务 #{task_count} 完成，等待下一个目标...")
    
    # 清理资源
    print("\n 清理资源...")
    navigator.destroy_node()
    rclpy.shutdown()
    print(" 程序已安全退出")


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n 程序被用户终止")
    except Exception as e:
        print(f"\n 程序发生错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        if rclpy.ok():
            rclpy.shutdown()