cmake_minimum_required(VERSION 3.8)
project(mkem1883_wheeled)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes launch config worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/generate_task_world.py
  scripts/sensor_check.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
