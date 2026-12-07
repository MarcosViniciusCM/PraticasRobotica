cmake_minimum_required(VERSION 3.8)
project(my_robot_nav)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/go_to_station.py scripts/benchmark_routes.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
