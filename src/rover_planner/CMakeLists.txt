cmake_minimum_required(VERSION 3.8)
project(rover_planner)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
set(deps rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util nav_msgs geometry_msgs
  tf2_ros pluginlib)
foreach(d ${deps})
  find_package(${d} REQUIRED)
endforeach()

add_library(rover_planner SHARED src/straight_line_planner.cpp)
target_compile_features(rover_planner PUBLIC cxx_std_17)
ament_target_dependencies(rover_planner ${deps})
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS rover_planner
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})

ament_export_libraries(rover_planner)
ament_export_dependencies(${deps})
ament_package()
