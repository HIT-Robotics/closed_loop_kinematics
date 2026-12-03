cmake_minimum_required(VERSION 3.16)
project(closed_loop_kinematics)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdfdom REQUIRED)
if(NOT TARGET urdfdom::urdfdom_model_state)
  # Workspace urdfdom fork (3.x) omits urdfdom_model_state required by Jazzy's moveit_core.
  find_library(SYSTEM_URDFDOM_MODEL_STATE urdfdom_model_state)
  if(SYSTEM_URDFDOM_MODEL_STATE)
    add_library(urdfdom::urdfdom_model_state SHARED IMPORTED)
    set_target_properties(urdfdom::urdfdom_model_state PROPERTIES
      IMPORTED_LOCATION "${SYSTEM_URDFDOM_MODEL_STATE}")
  else()
    add_library(urdfdom::urdfdom_model_state INTERFACE IMPORTED)
  endif()
endif()
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_model REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/closed_loop_kinematics_plugin.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  Eigen3
  geometry_msgs
  moveit_core
  pluginlib
  rclcpp
  robot_model
  std_msgs
  tf2_eigen
)

pluginlib_export_plugin_description_file(moveit_core closed_loop_kinematics_plugin_description.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Export
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

ament_export_targets(${PROJECT_NAME}Export HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  Eigen3
  geometry_msgs
  moveit_core
  pluginlib
  rclcpp
  robot_model
  tf2_eigen
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
