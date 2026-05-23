cmake_minimum_required(VERSION 3.8)
project(arm_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)

find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PlanMove.srv"
)


add_executable(target_to_moveit src/arm_controller.cpp)
ament_target_dependencies(
  target_to_moveit
  rclcpp
  std_msgs
  geometry_msgs
  tf2
  moveit_ros_planning_interface
  moveit_msgs
)

add_executable(moveit_plan_service src/moveit_plan_service.cpp)
ament_target_dependencies(
  moveit_plan_service
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  tf2
  moveit_ros_planning_interface
  moveit_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(target_to_moveit "${cpp_typesupport_target}")
target_link_libraries(moveit_plan_service "${cpp_typesupport_target}")

install(TARGETS
  target_to_moveit
  moveit_plan_service
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
