cmake_minimum_required(VERSION 3.8)
project(fms_common)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(fms_traffic REQUIRED)
find_package(fms_battery REQUIRED)
find_package(nlohmann_json REQUIRED)   # used by fms_task's exported target
find_package(fms_task REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(fms_common SHARED src/tag_graph.cpp src/robot_model.cpp)
target_include_directories(fms_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(fms_common PUBLIC fms_task::fms_task fms_battery::fms_battery fms_traffic::fms_traffic yaml-cpp)
ament_target_dependencies(fms_common PUBLIC rclcpp)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS fms_common EXPORT export_fms_common LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_fms_common HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp fms_traffic fms_battery nlohmann_json fms_task yaml-cpp)
ament_package()
