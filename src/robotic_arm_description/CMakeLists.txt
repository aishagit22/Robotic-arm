cmake_minimum_required(VERSION 3.8)
project(robotic_arm_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch config DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  robotic_arm_description/trajectory_publisher.py
  robotic_arm_description/arm_gui.py
  robotic_arm_description/hardware_bridge.py
  robotic_arm_description/pick_and_place_server.py
  robotic_arm_description/kinematics.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
