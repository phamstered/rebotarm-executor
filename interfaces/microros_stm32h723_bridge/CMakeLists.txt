cmake_minimum_required(VERSION 3.8)
project(microros_stm32h723_bridge)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointCommand.msg"
  "msg/JointCommandMasked.msg"
  "msg/JointCommandV2.msg"
  "msg/MotorControlStatus.msg"
  "srv/MotorControl.srv"
  "srv/ReadMotorParameters.srv"
  "msg/HardwareStatus.msg"
  "msg/CompactJointState.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
