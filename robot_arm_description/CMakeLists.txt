cmake_minimum_required(VERSION 3.8)
project(robot_arm_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ============================================================
# FIND DEPENDENCIES
# ============================================================
find_package(ament_cmake REQUIRED)
# NOTE: All other deps go in package.xml as <exec_depend>
#       Description packages have no C++ to compile.

# ============================================================
# INSTALL DIRECTORIES
# ============================================================
install(DIRECTORY urdf/    DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY launch/  DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY rviz/    DESTINATION share/${PROJECT_NAME}/rviz)
install(DIRECTORY meshes/  DESTINATION share/${PROJECT_NAME}/meshes)
install(DIRECTORY config/  DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY worlds/  DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY scripts/ DESTINATION share/${PROJECT_NAME}/scripts)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()