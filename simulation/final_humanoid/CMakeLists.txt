cmake_minimum_required(VERSION 3.8)
project(final_humanoid)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch meshes urdf rviz worlds
  DESTINATION share/${PROJECT_NAME})
ament_package()
