cmake_minimum_required(VERSION 3.8)
project(robot_arm_gazebo)

# ============================================================
# COMPILER OPTIONS
# ============================================================
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ============================================================
# FIND DEPENDENCIES
# Only packages with CMake config files go here
# Runtime/Python packages stay in package.xml as exec_depend
# ============================================================
find_package(ament_cmake REQUIRED)

# ============================================================
# NOTE: The following are runtime-only — do NOT find_package():
#   ros_gz_sim, ros_gz_bridge, ros_gz_msgs, gz_ros2_control,
#   ros2_control, ros2_controllers, controller_manager,
#   joint_trajectory_controller, joint_state_broadcaster,
#   robot_state_publisher, joint_state_publisher,
#   rviz2, launch, launch_ros,
#   robot_arm_description, robot_arm_control
# ============================================================

# ============================================================
# INSTALL — WORLDS
# ============================================================
install(
  DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

# ============================================================
# INSTALL — LAUNCH FILES
# ============================================================
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# ============================================================
# INSTALL — CONFIG
# (ros2_controllers.yaml)
# ============================================================
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# ============================================================
# INSTALL — MODELS
# (custom Gazebo models if any)
# ============================================================
install(
  DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
)

# ============================================================
# INSTALL — RVIZ
# ============================================================
install(
  DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

# ============================================================
# TESTING
# ============================================================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# ============================================================
# AMENT PACKAGE
# ============================================================
ament_package()