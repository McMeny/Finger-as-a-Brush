cmake_minimum_required(VERSION 3.8)
project(my_robot_description)

find_package(ament_cmake REQUIRED)

# Copy the robot model, launch files and RViz config into install/share
# so that $(find-pkg-share my_robot_description) can find them.
install(
  DIRECTORY urdf launch rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
