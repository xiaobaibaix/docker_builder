#!/usr/bin/env python3
from geometry_msgs.msg import Pose,PoseStamped,PoseWithCovarianceStamped
from robot_msgs.msg import VoiceState, AppRouteUnit, AppSetRoute, AppVoicePlay,ArmState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from enum import Enum
import math
from std_msgs.msg import Int32, Int8
from typing import List, Dict, Tuple, Optional, Deque
import time
from collections import defaultdict, deque
from abc import ABC, abstractmethod
from typing import Callable, Any

class Trigger(ABC):
    """触发器基类 - 抽象基类"""
    type: str
    play_id: int
    play_percent: float
    
    def __init__(self, play_id: int, play_percent: float):
        self.play_id = play_id
        self.play_percent = play_percent
    
    @abstractmethod
    def pub_func(self, publisher_func: Callable[..., Any]) -> None:
        """发布方法 - 子类必须实现"""
        pass
    def __str__(self) -> str:
        return f"{self.type} Trigger(id={self.play_id}, percent={self.play_percent:.1%})"

    def __lt__(self, other: 'Trigger') -> bool:
        """支持排序（按百分比）"""
        return self.play_percent < other.play_percent

class VoiceTrigger(Trigger):
    """语音触发器"""
    def __init__(self, voice_id: int, play_percent: float, durition: float = 0.0):
        super().__init__(voice_id, play_percent)
        self.type = 'voice'
        self.durition = durition  # 可选属性，表示语音持续时间
    
    def pub_func(self, publisher_func: Callable[[int, int], None]) -> None:
        """发布语音命令"""
        publisher_func(self.play_id, 1)
    
class ArmTrigger(Trigger):
    """机械臂触发器"""
    def __init__(self, arm_id: int, action_id: int, play_percent: float):
        super().__init__(action_id, play_percent)
        self.type = 'arm'
        self.arm_id = arm_id
    
    def pub_func(self, publisher_func: Callable[[int, int, int], None]) -> None:
        """发布机械臂命令"""
        publisher_func(self.arm_id, self.play_id, 1)
    

class NavigatorRetStateEnum(Enum):
    NAV2_SUCCESS = 0x00000000
    NAV2_FAILURE = 0x80000000

    # 去掉第一位表示成功或是失败的其他数值
    NAV2_CONTROL = 0x00000001 # 发布可以控制信号
    NAV2_CHATTING = 0x00000002 # 交流状态
    NAV2_RESET = 0x00000003 # 重置状态

class NavigatorStateEnum(Enum):
    Run = 0
    Stop = 1
    Pause = 2
    Chat =3

class NavigationStep(Enum):
    IDLE = 0
    WAITING_FOR_START = 1
    NAVIGATING = 2
    COMPLETE = 3
    FAILED = 4

class NavigatorApp(Node):
    def __init__(self):
        super().__init__('nav2_through_pose_navigator_app')
        self.navigator = BasicNavigator()

        # 设置初始位置
        initial_pose = PoseStamped()
        initial_pose.header.frame_id = 'map'
        initial_pose.header.stamp = self.navigator.get_clock().now().to_msg()
        initial_pose.pose.position.x = 0.0
        initial_pose.pose.position.y = 0.0
        initial_pose.pose.orientation.z = 0.0
        initial_pose.pose.orientation.w = 1.0
        self.navigator.setInitialPose(initial_pose)

        # 等待nav2激活
        self.get_logger().info('Waiting for Nav2 to activate...')
        self.navigator.waitUntilNav2Active()
        self.get_logger().info('Nav2 is active!')
        # 发布可以导航

        # 订阅器
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_pose_callback, 10
        )
        self.create_subscription(
            AppSetRoute,
            '~/set_through_poses',
            self.goal_poses_callback, 10
        )
        self.create_subscription(
            Int8,
            '~/set_navigation_state',
            self.set_navigation_state_callback, 10
        )

        self.create_subscription(
            VoiceState,
            'chassis_node/voice_end',
            self.voice_end_callback, 10
        )

        self.create_subscription(
            ArmState,
            'chassis_node/arm_end',
            self.arm_end_callback, 10
        )

        # 发布器
        self.voice_pub = self.create_publisher(
            VoiceState,
            'chassis_node/set_voice_state',
            10
        )

        self.arm_pub = self.create_publisher(
            ArmState,
            'chassis_node/set_arm_state',
            10
        )

        self.state_pub = self.create_publisher(
            Int32,
            '~/ret_nav2_state',
            10
        )

        # 状态变量
        self.nav2_state = NavigatorStateEnum.Stop
        self.old_nav2_state = NavigatorStateEnum.Stop
        self.navigation_step = NavigationStep.IDLE
        self.current_from_pose_index = -2     # 当前导航目标点索引
        self.current_segment_total_distance =0.0  # 当前段落总距离

        self.current_segment_voices: Deque[VoiceTrigger] = deque()  # 当前段落的语音触发队列
        self.current_segment_arms: Deque[ArmTrigger] = deque()  # 当前段落的机械臂触发队列

        self.task_start_time= None  # 任务开始时间
        self.last_log_time= None  # 上次日志记录时间
        self.start_chatting_time= None #进入交流模式时间
        # 调试使用
        self.last_time_navigation_timer_callback= None  # 上次navigation_timer_callback时间
        self.init_pose: PoseStamped = initial_pose # 导航最开始的位置
        
        # 当前播放的语音ID及状态
        self.cur_play_voice_id = 0
        self.cur_play_voice_id_is_end = True

        # 收到机械臂动作结束标志 不会重复正在play的手臂id-->键是手臂id，值是动作id
        self.cur_play_arms: Dict[int, int] = {}

        # 数据存储
        # 语音映射字典: 起点索引 -> 语音列表[(百分比, 语音ID, 语音持续时间)]
        self.voices_map: Dict[int, List[Tuple[float, int, float]]] = defaultdict(list)
        # 手臂映射字典: 起点索引 -> 语音列表[(百分比, 手臂ID, 动作ID)]
        self.arms_map: Dict[int, List[Tuple[float, int, int]]] = defaultdict(list)
        # 导航目标点列表
        self.goal_poses: List[AppRouteUnit] = []

        # 定时器
        self.timer = self.create_timer(0.2, self.navigation_timer_callback)  # 200ms定时器
        # 发布上位机可以控制信号
        msg=Int32()
        msg.data=NavigatorRetStateEnum.NAV2_CONTROL.value
        self.state_pub.publish(msg)  # 发布可以控制信号

        self.get_logger().info('Navigator app has been started.')

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        """AMCL位置回调"""
        self.init_pose = PoseStamped()
        self.init_pose.header = msg.header
        self.init_pose.pose = msg.pose.pose

    def arm_end_callback(self, msg: ArmState) -> None:
        """机械臂动作结束回调"""
        if msg.state:
            self.get_logger().info(f'Arm action completed for arm ID {msg.id}')
        else:
            self.get_logger().info(f'Arm action failed for arm ID {msg.id}')
        if msg.id in self.cur_play_arms:
            del self.cur_play_arms[msg.id]

    def voice_end_callback(self, msg: VoiceState) -> None:
        """语音播放结束回调"""
        if msg.state == 0: # 没有在交流模式下，只返回id,进入交流模式以后，返回交流以后需要执行的语音和交流状态置state=1
            self.get_logger().info(f'Voice playback completed for voice ID {msg.id}')
            self.cur_play_voice_id = 0
            self.cur_play_voice_id_is_end = True
        else:
            # 没有在交流模式下，才保存之前的状态
            if self.nav2_state != NavigatorStateEnum.Chat:
                self.old_nav2_state=self.nav2_state
            # 如果在导航，则停止导航，并且取消正在播放的语音
            if self.nav2_state == NavigatorStateEnum.Run:
                # 取消任务，但是任务运行的步骤保持不变，恢复导航的时候继续当前步骤
                if self.navigation_step == NavigationStep.NAVIGATING:
                    self.navigator.cancelTask()
                    self.get_logger().info('Navigation task cancelled due to voice playback end.')
                else:
                    self.get_logger().info('Voice playback ended while not navigating.')
                if not self.cur_play_voice_id_is_end:
                    self.publish_voice_command(self.cur_play_voice_id, 0)
                self.cur_play_voice_id_is_end = True
                self.cur_play_voice_id = 0
            elif self.nav2_state == NavigatorStateEnum.Chat:
                self.get_logger().info(f'Navigator is already in CHAT mode!')
            else: # 没有在导航，暂停或者停止状态，直接进入交流模式
                self.get_logger().info(f'Navigator is stopped!')
            # 记录交流开始时间
            self.get_logger().info('Entering CHAT mode.')
            self.start_chatting_time=self.get_clock().now()
            self.nav2_state = NavigatorStateEnum.Chat # 切换到交流状态
            self.cur_play_voice_id = msg.id
            self.cur_play_voice_id_is_end = False
            # 发布交流状态
            msg=Int32()
            msg.data=NavigatorRetStateEnum.NAV2_CHATTING.value
            self.state_pub.publish(msg)  # 发布交流状态

    def set_navigation_state_callback(self, msg: Int8) -> None:
        """设置导航状态回调"""
        try:
            new_state = NavigatorStateEnum(msg.data)
        except ValueError:
            self.get_logger().warn(f'Invalid navigation state: {msg.data}')
            return
        # 状态在交流模式下，不能设置状态
        if self.nav2_state == NavigatorStateEnum.Chat:
            self.get_logger().info('Navigator is in CHAT mode, cannot pause directly.')
            return

        self.old_nav2_state = self.nav2_state
        self.nav2_state = new_state
        self.get_logger().info(f'Navigation state changed from {self.old_nav2_state.name} to {new_state.name}')
        if new_state == NavigatorStateEnum.Stop:
            # 停止导航
            if self.navigation_step == NavigationStep.NAVIGATING:
                self.navigator.cancelTask()
                self.get_logger().info('Navigation task cancelled.')
            
            # 重置状态
            self.navigation_step = NavigationStep.IDLE
            self.current_from_pose_index = -2  # 重置为无效索引
            self.current_segment_total_distance=0.0
            self.current_segment_voices.clear()
            self.current_segment_arms.clear()
            self.task_start_time = None
            self.cur_play_voice_id = 0
            self.cur_play_voice_id_is_end = True

            if self.cur_play_voice_id_is_end == False:
                # 停止当前语音播放
                self.publish_voice_command(self.cur_play_voice_id, 0)
                self.cur_play_voice_id = 0
                self.cur_play_voice_id_is_end = True
                self.get_logger().info(f'Current voice playback cancelled id {self.cur_play_voice_id}.')
            
            self.get_logger().info('Navigator is stopped.')
        elif new_state == NavigatorStateEnum.Pause:

            if self.navigation_step == NavigationStep.NAVIGATING:
                self.navigator.cancelTask()
                self.get_logger().info('Navigator is NAVIGATING paused.')
            elif self.navigation_step == NavigationStep.WAITING_FOR_START:
                self.get_logger().info('Navigator is WAITING_FOR_START while waiting to start.')
            
            if self.cur_play_voice_id_is_end == False:
                # 停止当前语音播放
                self.publish_voice_command(self.cur_play_voice_id, 0)
                self.cur_play_voice_id = 0
                self.cur_play_voice_id_is_end = True
                self.get_logger().info(f'Current voice playback cancelled id {self.cur_play_voice_id}.')

        elif new_state == NavigatorStateEnum.Run:
            if self.old_nav2_state == NavigatorStateEnum.Stop:
                # 从停止状态开始
                if self.goal_poses:
                    self.task_start_time = self.get_clock().now()
                    self.current_from_pose_index = -1  # 从第一个点开始导航
                    self.navigation_step = NavigationStep.WAITING_FOR_START
                    self.get_logger().info('Starting navigation from stop state.')
                else:
                    self.get_logger().warn('Cannot start navigation: no goal poses set.')
                    self.nav2_state = NavigatorStateEnum.Stop
                    
            elif self.old_nav2_state == NavigatorStateEnum.Pause:
                if self.navigation_step == NavigationStep.NAVIGATING:
                    self.get_logger().info('Navigator is resumed.')
                    # 上一次已经进入导航状态，直接开始导航
                    current_goal = self.goal_poses[self.current_from_pose_index+1]
                    # 可能需要触发起点语音
                    self.get_logger().info(f'Resuming navigation to pose {self.current_from_pose_index+1}')
                    if self.navigator.goToPose(current_goal.pose):
                        self.get_logger().info(f'Navigation to pose {self.current_from_pose_index+1} resumed successfully.')
                    else:
                        self.get_logger().error(f'Failed to resume navigation to pose {self.current_from_pose_index+1}')
                        self.navigation_step = NavigationStep.FAILED

                elif self.navigation_step == NavigationStep.WAITING_FOR_START:
                    self.get_logger().warn('Cannot resume: not currently navigating.')
                    # 重新开始延迟，延迟到需求以后再开始导航
                    self.task_start_time = self.get_clock().now()

    def goal_poses_callback(self, msg: AppSetRoute) -> None:
        """目标点回调"""
        # 停止当前导航
        if self.nav2_state == NavigatorStateEnum.Run:
            if self.navigation_step == NavigationStep.NAVIGATING:
                self.navigator.cancelTask()
                self.get_logger().info('Current navigation cancelled due to new goal poses.')
            elif self.navigation_step == NavigationStep.WAITING_FOR_START:
                self.get_logger().info('Waiting navigation cancelled due to new goal poses.')
        elif self.nav2_state == NavigatorStateEnum.Pause:
            self.get_logger().info('Navigator is paused, resetting due to new goal poses.')
        elif self.nav2_state == NavigatorStateEnum.Stop:
            self.get_logger().info('Navigator is stopped, setting new goal poses.')
        elif self.nav2_state == NavigatorStateEnum.Chat:
            self.get_logger().info('Navigator is in CHAT mode.')
            return None
        
        self.nav2_state = NavigatorStateEnum.Stop
        self.navigation_step = NavigationStep.IDLE
        # 清空旧的语音映射
        self.voices_map.clear()
        self.arms_map.clear()
        self.cur_play_arms.clear()
        self.current_segment_voices.clear()
        self.current_segment_arms.clear()
        # 清空旧的目标点
        self.goal_poses.clear()
        self.cur_play_voice_id = 0
        self.cur_play_voice_id_is_end = True
        
        # 更新目标点
        self.goal_poses = msg.poses
        
        # 更新语音映射
        for v in msg.map.voices:
            # 语音映射: (百分比, 语音ID, 持续时间， 目标点索引)
            self.voices_map[v.from_idx].append((v.play_percent, v.voice.id, v.voice.durition))
        for a in msg.map.arms:
            # 机械臂映射: (百分比, 机械臂ID, 动作ID, 目标点索引)
            self.arms_map[a.from_idx].append((a.play_percent, a.arm.armid, a.arm.id))
        # 重置状态
        self.current_from_pose_index = -2  # 重置为无效索引
        self.current_segment_total_distance=0.0
        self.navigation_step = NavigationStep.IDLE
        self.current_segment_voices.clear()
        self.task_start_time = None
        self.cur_play_voice_id = 0
        self.cur_play_voice_id_is_end = True
        
        # 打印接收了多少个目标点以及对应的详细信息
        self.get_logger().info(f'Received {len(self.goal_poses)} goal poses.')
        for i, pose_unit in enumerate(self.goal_poses):
            self.get_logger().info(
                f'Pose {i}: Start time {pose_unit.start_time}s, '
                f'Position ({pose_unit.pose.pose.position.x}, {pose_unit.pose.pose.position.y})'
            )
        
        # 打印语音映射信息
        total_voice_triggers = sum(len(triggers) for triggers in self.voices_map.values())
        self.get_logger().info(f'Received {total_voice_triggers} voice triggers.')
        
        for from_idx, triggers in self.voices_map.items():
            for percent, voice_id, durition in triggers:
                play_type = "start" if percent == 0.0 else "end" if percent >= 0.999 else f"{percent*100:.1f}%"
                self.get_logger().info(
                    f'Voice trigger: from {from_idx}, '
                    f'play ID {voice_id} at {play_type} of duration {durition}s'
                )
        # 打印机械臂映射信息
        total_arm_triggers = sum(len(triggers) for triggers in self.arms_map.values())
        self.get_logger().info(f'Received {total_arm_triggers} arm triggers.')
        for from_idx, triggers in self.arms_map.items():
            for percent, arm_id, action_id in triggers:
                play_type = "start" if percent == 0.0 else "end" if percent >= 0.999 else f"{percent*100:.1f}%"
                self.get_logger().info(
                    f'Arm trigger: from {from_idx}, '
                    f'arm ID {arm_id} action ID {action_id} at {play_type}'
                )

    def calculate_distance(self, pose1: Pose, pose2: Pose) -> float:
        """计算两个点之间的欧氏距离"""
        dx = pose1.position.x - pose2.position.x
        dy = pose1.position.y - pose2.position.y
        return math.sqrt(dx*dx + dy*dy)

    def publish_voice_command(self, voice_id: int, state: int) -> None:
        """发布语音命令"""
        voice_msg = VoiceState()
        voice_msg.id = voice_id
        voice_msg.state = state
        self.voice_pub.publish(voice_msg)
        self.get_logger().info(f'Published voice command {voice_id} with state {state}')

    def publish_arm_command(self, arm_id: int, action_id: int, state: int) -> None:
        """发布机械臂命令"""
        arm_msg = ArmState()
        arm_msg.armid = arm_id
        arm_msg.id = action_id
        arm_msg.state = state  # 开始动作
        self.arm_pub.publish(arm_msg)
        self.get_logger().info(f'Published arm command {arm_id} with action {action_id} with state {state}')

    def check_and_trigger(self, distance_remaining, cur_seg:Deque[Trigger], pub_func:Callable) -> None:
        """检查并触发多个语音播放"""
        #队列为空或者总距离为0，直接返回
        if not cur_seg or math.isclose(self.current_segment_total_distance, 0.0):
            return
            
        # 计算当前完成百分比
        current_percent = 1.0 - (distance_remaining / self.current_segment_total_distance)
        
        # 检查队列中的触发点
        idx=0
        while cur_seg:
            if idx>=len(cur_seg):
                break
            trigger = cur_seg[idx]  # 查看队列第一个
            
            # 如果当前百分比大于触发百分比
            if current_percent > trigger.play_percent or math.isclose(current_percent, trigger.play_percent):
                # 触发播放
                trigger.pub_func(pub_func)

                if trigger.type == 'voice':
                    self.cur_play_voice_id = trigger.play_id
                    self.cur_play_voice_id_is_end = False
                elif trigger.type == 'arm':
                    self.cur_play_arms[trigger.arm_id] = trigger.play_id

                self.get_logger().info(f'{trigger.type.capitalize()} Triggered {trigger.play_id} at {current_percent*100:.1f}% (trigger at {trigger.play_percent*100}%)')
                # 从队列中移除
                cur_seg.popleft()
            else:
                break  # 队列第一个未到触发点，退出循环
            idx+=1
    
    def get_triggers_for_segment(self, trigertype:str, segment_index: list[Tuple]) -> List[Trigger]:
        """获取指定段落的所有触发器（语音和机械臂）"""
        if trigertype == 'voice':
            return [VoiceTrigger(voice_id=voice_id, play_percent=percent, durition=durition) for percent, voice_id, durition in segment_index]
        elif trigertype == 'arm':
            return [ArmTrigger(arm_id=arm_id, action_id=action_id, play_percent=percent) for percent, arm_id, action_id in segment_index]
        else:
            return []

    def setup_segment(self, to_index: int, trigertype:str, map: dict[int, List[Tuple]], current_segment: deque[Trigger]) -> None:
        """设置当前段落的触发队列"""
        current_segment.clear()
        
        # 获取当前段落的语音触发点
        if to_index in map:
            triggers = self.get_triggers_for_segment(trigertype, map[to_index])
            triggers.sort()
            # 添加到队列
            for trigger in triggers:
                current_segment.append(trigger)
            
            self.get_logger().info(f'Added {len(triggers)} {trigertype} triggers for segment {to_index}')

    def setup_segment_distance(self, from_index: int, to_index: int) -> None:
        """设置当前段落的总距离"""
        if to_index<0 or to_index >= len(self.goal_poses):
            self.current_segment_total_distance = 0.0
            self.get_logger().warn(f'Invalid segment indices: {to_index}')
            return
        current_segment_start_pose= None
        current_segment_end_pose= None
        # 计算段落总距离 
        if from_index<0:
            current_segment_start_pose = self.init_pose.pose
            current_segment_end_pose = self.goal_poses[to_index].pose.pose
        else:
            current_segment_start_pose = self.goal_poses[from_index].pose.pose
            current_segment_end_pose = self.goal_poses[to_index].pose.pose

        self.current_segment_total_distance = self.calculate_distance(
            current_segment_start_pose,
            current_segment_end_pose
        )
        self.get_logger().info(f'Segment {from_index}->{to_index}: total distance = {self.current_segment_total_distance:.2f}m')

    def navigation_timer_callback(self) -> None:
        """定时器回调，处理导航状态机"""
        # 处理运行模式            
        if self.nav2_state == NavigatorStateEnum.Run:
            # 如果没有目标点，不处理
            if not self.goal_poses:
                return
            # 根据当前状态处理
            if self.navigation_step == NavigationStep.IDLE:
                return
            elif self.navigation_step == NavigationStep.WAITING_FOR_START:
                    
                current_goal = self.goal_poses[self.current_from_pose_index+1]
                elapsed_time = (self.get_clock().now() - self.task_start_time).nanoseconds / 1e9
                self.get_logger().info('Waiting... Elapsed time: {:.1f}s, Goal start time: {:.1f}s'.format(elapsed_time, current_goal.start_time))
                # 超过等待时间才开始导航
                if elapsed_time >= current_goal.start_time:
                    # 开始导航到当前目标点
                    self.get_logger().info(f'Starting navigation to pose {self.current_from_pose_index+1}')
                    self.get_logger().info(
                        f'Pose details: Position ({current_goal.pose.pose.position.x}, '
                        f'{current_goal.pose.pose.position.y})'
                    )
                    # 设置当前段落的语音触发队列
                    self.setup_segment(self.current_from_pose_index+1,'voice', self.voices_map, self.current_segment_voices)
                    self.setup_segment(self.current_from_pose_index+1,'arm', self.arms_map, self.current_segment_arms)
                    self.setup_segment_distance(self.current_from_pose_index, self.current_from_pose_index+1)
                    
                    # 触发起点语音
                    self.check_and_trigger(self.current_segment_total_distance, 
                                           self.current_segment_voices, 
                                           self.publish_voice_command)
                    self.check_and_trigger(self.current_segment_total_distance, 
                                           self.current_segment_arms, 
                                           self.publish_arm_command)
                    
                    # 开始导航
                    if self.navigator.goToPose(current_goal.pose):
                        self.navigation_step = NavigationStep.NAVIGATING
                        self.get_logger().info(f'Navigation to pose {self.current_from_pose_index+1} started successfully.')
                    else:
                        self.get_logger().error(f'Failed to start navigation to pose {self.current_from_pose_index+1}')
                        self.navigation_step = NavigationStep.FAILED
                        
            elif self.navigation_step == NavigationStep.NAVIGATING:
                # 检查导航状态
                if self.navigator.isTaskComplete():
                    result = self.navigator.getResult()
                    
                    if result == TaskResult.SUCCEEDED:
                        # 触发终点语音（百分比为1.0）
                        self.check_and_trigger(0, self.current_segment_voices, self.publish_voice_command)
                        self.check_and_trigger(0, self.current_segment_arms, self.publish_arm_command)

                        self.get_logger().info(f'Pose {self.current_from_pose_index+1} succeeded!')
                        self.current_from_pose_index += 1
                        # 没有目标点了，完成导航
                        if (self.current_from_pose_index+1) >= len(self.goal_poses):
                            self.navigation_step = NavigationStep.COMPLETE
                            self.get_logger().info('All poses completed!')
                        else:
                            self.navigation_step = NavigationStep.WAITING_FOR_START
                            self.task_start_time = self.get_clock().now()
                            self.get_logger().info(f'Moving to next pose {self.current_from_pose_index+1}')
                            
                    elif result == TaskResult.CANCELED:
                        self.get_logger().info(f'Pose {self.current_from_pose_index+1} was canceled!')
                        self.navigation_step = NavigationStep.IDLE
                        
                    elif result == TaskResult.FAILED:
                        self.get_logger().error(f'Pose {self.current_from_pose_index+1} failed!')
                        self.navigation_step = NavigationStep.FAILED

                    else:
                        self.get_logger().error('Navigation has an invalid return status!')
                        self.navigation_step = NavigationStep.FAILED
                else:
                    # 导航进行中，获取反馈
                    try:
                        feedback = self.navigator.getFeedback()
                        if feedback:
                            # 检查并触发语音
                            self.check_and_trigger(feedback.distance_remaining, 
                                                   self.current_segment_voices, 
                                                   self.publish_voice_command)
                            self.check_and_trigger(feedback.distance_remaining, 
                                                   self.current_segment_arms, 
                                                   self.publish_arm_command)
                            
                            # 定期记录状态（每5秒）
                            current_time = self.get_clock().now()
                            if self.last_log_time is None or (current_time - self.last_log_time).nanoseconds / 1e9 >= 5.0:
                                self.last_log_time = current_time
                                self.get_logger().info(
                                    f'ETA: {feedback.estimated_time_remaining.sec:.0f} seconds, '
                                    f'Remaining distance: {feedback.distance_remaining:.2f}m'
                                )
                            
                            # 检查超时
                            if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                                self.get_logger().warn('Navigation timed out after 10 minutes')
                                self.navigator.cancelTask()
                                self.navigation_step = NavigationStep.FAILED
                                
                    except Exception as e:
                        # 获取反馈可能会失败，这通常是正常的
                        pass
                        
            elif self.navigation_step == NavigationStep.COMPLETE:
                # 所有目标点完成
                self.get_logger().info('Navigation complete!')
                self.navigation_step = NavigationStep.IDLE
                self.nav2_state = NavigatorStateEnum.Stop
                msg=Int32()
                msg.data=NavigatorRetStateEnum.NAV2_SUCCESS.value
                self.state_pub.publish(msg)  # 发布完成状态
                
            elif self.navigation_step == NavigationStep.FAILED:
                # 导航失败
                self.get_logger().error('Navigation failed!')
                self.navigation_step = NavigationStep.IDLE
                self.nav2_state = NavigatorStateEnum.Stop
                msg=Int32()
                msg.data=NavigatorRetStateEnum.NAV2_FAILURE.value
                self.state_pub.publish(msg)  # 发布失败状态
        # 交流模式
        elif self.nav2_state == NavigatorStateEnum.Chat: #计算超过一定时间，恢复运行状态
             if self.start_chatting_time:
                elapsed_chatting_time = (self.get_clock().now() - self.start_chatting_time).nanoseconds / 1e9
                # 5秒打印一次交流时间
                self.get_logger().info(f'In CHAT mode for {elapsed_chatting_time:.1f}s')
                # 最低20秒没有新的交流，恢复运行状态，或者最长40秒强制恢复运行状态
                if (elapsed_chatting_time >= 10.0 and self.cur_play_voice_id_is_end == True) or elapsed_chatting_time >= 30.0:  # 超过20秒没有新的交流，恢复运行状态
                    self.get_logger().info('Exiting CHAT mode, resuming navigation.')
                    self.nav2_state = self.old_nav2_state
                    # 重置交流时间
                    self.start_chatting_time = None
                    # 需要重新等待开始导航
                    if self.old_nav2_state == NavigatorStateEnum.Run:
                        if self.navigation_step == NavigationStep.WAITING_FOR_START:
                            # 重置开始时间
                            self.task_start_time = self.get_clock().now()
                            self.get_logger().info('Resuming wait for start.')
                        elif self.navigation_step == NavigationStep.NAVIGATING:
                            # 重新开始已经开始的导航
                            if self.current_from_pose_index+1 < len(self.goal_poses):
                                current_goal = self.goal_poses[self.current_from_pose_index+1]
                                if self.navigator.goToPose(current_goal.pose):
                                    self.get_logger().info(f'Resumed navigation to pose {self.current_from_pose_index+1}')
                                else:
                                    self.get_logger().error(f'Failed to resume navigation to pose {self.current_from_pose_index+1}')
                                    self.navigation_step = NavigationStep.FAILED
                            else:
                                self.get_logger().error('No valid goal to resume navigation.')
                                self.navigation_step = NavigationStep.FAILED
                    else:
                        self.get_logger().info('Navigator remains in non-running state after CHAT mode.')
    def destroy_node(self) -> None:
        """节点销毁时的清理工作"""
        # 停止所有任务
        if self.navigation_step == NavigationStep.NAVIGATING:
            self.navigator.cancelTask()
            
        # 关闭导航器
        self.navigator.lifecycleShutdown()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    
    try:
        navigator_app = NavigatorApp()
        rclpy.spin(navigator_app)
        
    except KeyboardInterrupt:
        navigator_app.get_logger().info('Shutdown by keyboard interrupt')
    except Exception as e:
        navigator_app.get_logger().error(f'Program error: {type(e).__name__}: {e}')
    finally:
        if 'navigator_app' in locals():
            navigator_app.destroy_node()
        
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()