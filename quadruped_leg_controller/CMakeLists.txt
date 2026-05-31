cmake_minimum_required(VERSION 3.8)
project(quadruped_leg_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(quadruped_interfaces)

file(GLOB_RECURSE src src/*.cpp)
add_library(leg_controller SHARED ${src})

# Eigen Include
if(TARGET Eigen3::Eigen)
  target_link_libraries(leg_controller Eigen3::Eigen)
else()
  target_include_directories(leg_controller PRIVATE ${EIGEN3_INCLUDE_DIRS})
endif()

target_include_directories(leg_controller PRIVATE 
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(leg_controller
  rclcpp
  rclcpp_lifecycle
  controller_interface
  hardware_interface
  realtime_tools
  geometry_msgs
  std_msgs
  trajectory_msgs
  pluginlib
  quadruped_interfaces
)

if(NOT TARGET Eigen3::Eigen)
  target_include_directories(leg_controller SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIRS})
endif()

install(TARGETS leg_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}
)

install(FILES leg_controller_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(leg_controller)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  controller_interface
  hardware_interface
  realtime_tools
  geometry_msgs
  std_msgs
  trajectory_msgs
  pluginlib
  quadruped_interfaces
)

pluginlib_export_plugin_description_file(controller_interface leg_controller_plugins.xml)

ament_package()