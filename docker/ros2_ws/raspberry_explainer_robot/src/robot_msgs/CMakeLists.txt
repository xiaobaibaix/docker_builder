cmake_minimum_required(VERSION 3.8)
project(robot_msgs)

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorState.msg"
  "msg/MotorsState.msg"
  "msg/GetPWMServoCmd.msg"
  "msg/PWMServoState.msg"
  "msg/VoiceState.msg"
  "msg/VoicesState.msg"
  "msg/AppVoicePlay.msg"
  "msg/AppSetRoute.msg"
  "msg/AppRouteUnit.msg"
  "msg/AppArmPlay.msg"
  "msg/ArmState.msg"
  "msg/ArmsState.msg"
  "msg/AppRouteActionUnit.msg"
  "srv/GetPWMServoState.srv"
  "action/ToPose.action"

  DEPENDENCIES 
  std_msgs 
  geometry_msgs 
  action_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
