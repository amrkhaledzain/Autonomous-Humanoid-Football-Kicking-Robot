cmake_minimum_required(VERSION 3.8)
project(final_humanoid)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch meshes urdf rviz worlds
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/servo_to_sim.py DESTINATION lib/${PROJECT_NAME})
ament_package()
