cmake_minimum_required(VERSION 3.8)
project(jgb_rover_costmap LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
endif()
set(CMAKE_CXX_STANDARD 17)

set(DEPS geometry_msgs nav2_costmap_2d pluginlib rclcpp tf2_geometry_msgs vision_msgs)
find_package(ament_cmake REQUIRED)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

add_library(objects_layer SHARED src/objects_layer.cpp)
target_include_directories(objects_layer PUBLIC include)
ament_target_dependencies(objects_layer ${DEPS})
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

install(TARGETS objects_layer DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_objects_layer test/test_objects_layer.cpp)
  target_link_libraries(test_objects_layer objects_layer)
endif()

ament_package()
