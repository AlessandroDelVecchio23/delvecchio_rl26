cmake_minimum_required(VERSION 3.5)
project(kdl_arm_dynamixel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(kdl_arm_dynamixel_custom_interfaces REQUIRED)

set(dependencies
  rclcpp
  std_msgs
  sensor_msgs
  orocos_kdl_vendor
  kdl_parser
  dynamixel_sdk
  kdl_arm_dynamixel_custom_interfaces
)

#########
# build #
#########
add_executable(ros2_armando
  src/ros2_armando.cpp
)
add_executable(initialize_sim_position
  src/initialize_sim_position.cpp
)
add_executable(plan_trajectory
  src/plan_trajectory.cpp
)

target_include_directories(ros2_armando PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ros2_armando ${dependencies}
  dynamixel_sdk
  kdl_arm_dynamixel_custom_interfaces
  )
target_include_directories(initialize_sim_position PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(initialize_sim_position ${dependencies}
  )
target_include_directories(plan_trajectory PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(plan_trajectory ${dependencies}
  )

###########
# install #
###########
install(TARGETS
  ros2_armando
  initialize_sim_position
  plan_trajectory
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
 

ament_package()
