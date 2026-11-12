cmake_minimum_required(VERSION 3.8)
project(fms_msgs)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Task.msg msg/BidNotice.msg msg/BidProposal.msg msg/TaskAssignment.msg msg/TaskState.msg msg/RobotState.msg
  msg/TrafficReservation.msg msg/TrafficCheckpoint.msg msg/TrafficAssignment.msg
  msg/JackEvent.msg msg/PalletState.msg msg/PalletStates.msg
  srv/SubmitTask.srv srv/MovePallet.srv
  DEPENDENCIES builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
