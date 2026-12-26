cmake_minimum_required(VERSION 3.8)
project(jgb_rover_tidy LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

set(DEPS behaviortree_cpp_v3 geometry_msgs jgb_rover_interfaces nav2_msgs nav_msgs rclcpp rclcpp_action std_msgs
  tf2_ros vision_msgs)
find_package(ament_cmake REQUIRED)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

# decisions without ROS: where to stand, which object next
add_library(tidy_core STATIC src/standoff.cpp src/task_list.cpp)
target_include_directories(tidy_core PUBLIC include)

add_library(tidy_nodes STATIC src/tidy_nodes.cpp)
target_link_libraries(tidy_nodes tidy_core)
ament_target_dependencies(tidy_nodes ${DEPS})

add_executable(tidy_up src/tidy_up.cpp)
target_link_libraries(tidy_up tidy_nodes)

install(TARGETS tidy_up RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tidy test/test_tidy.cpp)
  target_link_libraries(test_tidy tidy_nodes)
  target_compile_definitions(test_tidy PRIVATE TREE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/trees/tidy.xml")
endif()

ament_package()
