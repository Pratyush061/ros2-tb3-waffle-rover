cmake_minimum_required(VERSION 3.8)
project(tb3_waffle_vacuum_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config docs launch maps meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
