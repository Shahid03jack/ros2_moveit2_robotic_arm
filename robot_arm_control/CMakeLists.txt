cmake_minimum_required(VERSION 3.8)
project(robot_arm_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ============================================================
# DEPENDENCIES
# pick_place.cpp includes moveit_msgs and shape_msgs directly,
# so they are declared explicitly instead of relying on transitive deps.
# ============================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(COMMON_DEPS
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
  std_msgs
)

# ============================================================
# EXECUTABLES
# ============================================================
add_executable(move_group_interface src/move_group_interface.cpp)
ament_target_dependencies(move_group_interface ${COMMON_DEPS})

add_executable(planner src/planner.cpp)
ament_target_dependencies(planner ${COMMON_DEPS})

add_executable(waypoint src/waypoint.cpp)
ament_target_dependencies(waypoint ${COMMON_DEPS})

add_executable(pick_place src/pick_place.cpp)
ament_target_dependencies(pick_place ${COMMON_DEPS})

# ============================================================
# INSTALL
# ============================================================
install(
  TARGETS
    move_group_interface
    planner
    waypoint
    pick_place
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

# ============================================================
# TESTING
# ============================================================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()