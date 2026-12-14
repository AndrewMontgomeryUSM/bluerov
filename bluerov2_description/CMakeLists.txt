cmake_minimum_required(VERSION 3.5)
project(bluerov2_description)

find_package(ament_cmake REQUIRED)
# Copilot-assisted change: build and install the Gazebo collision plugin.
find_package(ignition-gazebo6 REQUIRED)

add_library(bluerov_collision_status SHARED src/collision_status.cpp)
target_link_libraries(bluerov_collision_status ignition-gazebo6::ignition-gazebo6)
install(TARGETS bluerov_collision_status LIBRARY DESTINATION lib)

ament_environment_hooks("hooks/resource_paths.dsv.in")
install(DIRECTORY launch meshes urdf DESTINATION share/${PROJECT_NAME})

ament_package()
