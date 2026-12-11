cmake_minimum_required(VERSION 3.8)
project(jgb_rover_moveit_config)
find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gen_disabled_collisions.py scripts/moveit_cycle_test.py DESTINATION lib/${PROJECT_NAME})

ament_package()
