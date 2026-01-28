## 导航讲解小车的主项目目录

# ros2 编译
MAKEFLAGS="-j1" colcon build --symlink-install --allow-overriding mecanum_drive_controller --packages-select 
MAKEFLAGS="-j2" colcon build --symlink-install --packages-select mecanum_wheel_chassis_hw

# ros2 创建包
ros2 pkg create --build-type ament_python --license MIT  <package_name> [options]
ros2 pkg create --build-type ament_cmake --license MIT  <package_name> [options]

# 命令行参数：输入话题  输出话题  [-f frame_id] 
自制导航辅助节点：为控制话题添加时间头
ros2 run navigation twist_stamper /nav2_controller_raw_cmd /mecanum_drive_controller/reference -f base_link

# 共享文件夹<虚拟机ubuntu>
sudo vim /etc/fstab
.host:/ /mnt/hgfs fuse.vmhgfs-fuse allow_other,uid=1000,gid=1000,umask=022 0 0

# py虚拟环境设置部分
失活
deactivate
激活
source ~/mpu6050_env/bin/activate

# ros2_control
| 查看所有已加载控制器              `ros2 control list_controllers`
| 查看硬件接口列表                  `ros2 control list_hardware_interfaces`
| 实时显示控制器状态                `ros2 control list_controllers --watch`
| 启动/停止/重启控制器              `ros2 control switch_controllers --start joint_state_broadcaster --stop forward_position_controller`
| 加载新控制器（不重启节点）         `ros2 control load_controller <name>`
| 卸载控制器                        `ros2 control unload_controller <name>`
| 把控制器参数写到 YAML 并保存       `ros2 control list_controllers -v`
| 可视化控制链                      `ros2 control view_controller_chains`    生成pdf默认在/tmp目录

# 串口调试的工具
cutecom  

# plot tool topic data
/rr_speed_pid/controller_state/dof_states[0]/feedback

# action 
ros2 action send_goal /position_tracking_controller/to_pose \
  robot_msgs/action/ToPose \
  "target_pose:
    header:
      stamp: {sec: 0, nanosec: 0}
      frame_id: odom
    pose:
      position: {x: 1.0, y: 0.5, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"

# 启动导航加位置pid控制（未使用）
ros2 launch robot_car_mecanum robot_ros2_control.launch.py  start_position_ctrl:=true

# slam_toobox
启动仿真
ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py
启动建图
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True

# save map
ros2 run nav2_map_server map_saver_cli -f ~/maps/

# topic
ros2 topic pub --rate 5 velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0,]}" 

ros2 topic pub /diff_drive_controller/cmd_vel geometry_msgs/msg/Twist "linear:
  x: 0.5
  y: 0.0
  z: 0.0
angular:
  x: 0.0
  y: 0.0
  z: 0.0"

# 创建一个复杂的JSON结构
ros2 topic pub /nav2_through_pose_navigator_app/set_through_poses robot_msgs/msg/AppSetRoute '
{
  poses: [
    {
      start_time: 0,
      pose: {
        header: {
          stamp: {sec: 0, nanosec: 0},
          frame_id: "map"
        },
        pose: {
          position: {x: 1.0, y: 2.0, z: 0.0},
          orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
        }
      }
    },
    {
      start_time: 10,
      pose: {
        header: {
          stamp: {sec: 10, nanosec: 0},
          frame_id: "map"
        },
        pose: {
          position: {x: 3.0, y: 4.0, z: 0.0},
          orientation: {x: 0.0, y: 0.0, z: 1.0, w: 0.0}
        }
      }
    }
  ],
  map: [
    {from_idex: 0, to_idex: 1, play_id: 1, play_percent: 0.5},
    {from_idex: 1, to_idex: 2, play_id: 2, play_percent: 0.8}
  ]
}'

# 发布一次
ros2 topic pub /nav2_through_pose_navigator_app/set_through_poses robot_msgs/msg/AppSetRoute --once < /home/ubuntu/workspace/raspberrypi_robot/src/navigation_app/config/set_route.yaml

# vnc

vncserver -kill :3	//删掉vncserver5903端口监听
sudo systemctl status vncserver@:1.service //查看状态

sudo rm /etc/systemd/system/vncserver@:3.service    //删除服务

sudo systemctl daemon-reload    //重新加载服务

vncserver -geometry 1280x720 -depth 16 :1 -localhost no //启动vnc服务器

minicom -D /dev/ttyAMA0 -b 115200

# 启动web服务器（必须在对应html的文件夹下面启动）
python3 -m http.server 9999

# 启动桥接
ros2 launch rosbridge_server rosbridge_websocket_launch.xml delay_between_messages 0.0
ros2 run rosbridge_server rosbridge_websocket

# 设置右后轮的比例增益
ros2 param set rr_speed_pid gains.right_rear_wheel_joint.p 0.8

# 设置右后轮的积分增益
ros2 param set rr_speed_pid gains.right_rear_wheel_joint.i 0.2

# 设置右后轮的微分增益
ros2 param set rr_speed_pid gains.right_rear_wheel_joint.d 0.05

# 设置积分限制
ros2 param set rr_speed_pid gains.right_rear_wheel_joint.i_clamp_max 1.0
ros2 param set rr_speed_pid gains.right_rear_wheel_joint.i_clamp_min -1.0