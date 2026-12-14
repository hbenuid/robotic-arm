# arm_bringup: the launches (launch/) and the RViz view (rviz/) that put the arm's ROS pieces together.
cmake_minimum_required(VERSION 3.22)
project(arm_bringup NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})   # symlinked under --symlink-install

ament_package()
