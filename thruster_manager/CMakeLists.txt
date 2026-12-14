# Upstream source: https://github.com/CentraleNantesROV/thruster_manager
cmake_minimum_required(VERSION 3.15)
project(thruster_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(Eigen3 REQUIRED)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# get ROSDISTRO to adapt fors header extension
if("$ENV{ROS_DISTRO}" STRGREATER_EQUAL "lyrical")
  add_compile_definitions(ROS_HEADERS_HPP_EXT)
endif()

# thruster manager as a library / composition node
ament_auto_add_library(thruster_manager SHARED src/thruster_manager.cpp src/thruster_manager_node.cpp)
target_include_directories(thruster_manager PUBLIC include ${EIGEN3_INCLUDE_DIRS})

# rviz_bridge to display thruster wrenches
ament_auto_add_executable(publish_wrenches src/publish_wrenches.cpp)
target_include_directories(publish_wrenches PUBLIC include ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(publish_wrenches thruster_manager)

#if(NOT WIN32)
  #ament_environment_hooks(
    #"${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}"
    #)
#endif()

# auto-executable from node
rclcpp_components_register_node(thruster_manager
  PLUGIN "thruster_manager::ThrusterManagerNode"
  EXECUTABLE thruster_manager_node)

# allow using the class in another package
# legacy include dir + nested since Humble
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_libraries(thruster_manager)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp_lifecycle rclcpp_components)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
