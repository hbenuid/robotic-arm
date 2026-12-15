# arm_description: the arm's robot description for ROS, from the repo's cad/robot (the one source) and the arm's
# saved settings - found from this package's place in the checkout (software/ros/src/arm_description).
cmake_minimum_required(VERSION 3.22)
project(arm_description NONE)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)   # the pixi environment's, which has robotic_arm

get_filename_component(REPO "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(CAD_ROBOT "${REPO}/cad/robot")
set(ARM_SETTINGS "${REPO}/software/control/src/robotic_arm/arm_settings.json")
set(MAKE_URDF "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_urdf.py")
set(MAKE_SRDF "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_srdf.py")
set(MAKE_STARTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_initial_positions.py")
set(URDF_OUT "${CMAKE_CURRENT_BINARY_DIR}/urdf/arm.urdf")
set(SRDF_OUT "${CMAKE_CURRENT_BINARY_DIR}/srdf/arm.srdf")
set(STARTS_OUT "${CMAKE_CURRENT_BINARY_DIR}/config/initial_positions.yaml")

# arm.urdf for ROS (scripts/make_urdf.py): package:// mesh paths, the saved limits; arm.srdf for ROS
# (scripts/make_srdf.py): the CAD's "home" out, a "homed" pose in. Each written again whenever its CAD file, the saved
# settings or its script changed: `pixi run mirror` / `sliders` / `moveit-fake` build first.
add_custom_command(
  OUTPUT "${URDF_OUT}"
  COMMAND "${Python3_EXECUTABLE}" "${MAKE_URDF}" "${CAD_ROBOT}/arm.urdf" "${ARM_SETTINGS}" "${URDF_OUT}"
  DEPENDS "${CAD_ROBOT}/arm.urdf" "${ARM_SETTINGS}" "${MAKE_URDF}"
  COMMENT "arm.urdf for ROS: package:// mesh paths, the saved limits"
  VERBATIM)
add_custom_command(
  OUTPUT "${SRDF_OUT}"
  COMMAND "${Python3_EXECUTABLE}" "${MAKE_SRDF}" "${CAD_ROBOT}/arm.srdf" "${ARM_SETTINGS}" "${SRDF_OUT}"
  DEPENDS "${CAD_ROBOT}/arm.srdf" "${ARM_SETTINGS}" "${MAKE_SRDF}"
  COMMENT "arm.srdf for ROS: the homed pose"
  VERBATIM)
# initial_positions.yaml (scripts/make_initial_positions.py): where ros2_control's hardware starts each joint - the
# SRDF's "homed" pose, the jaws "open" - for urdf/arm.ros2_control.xacro
add_custom_command(
  OUTPUT "${STARTS_OUT}"
  COMMAND "${Python3_EXECUTABLE}" "${MAKE_STARTS}" "${SRDF_OUT}" "${STARTS_OUT}"
  DEPENDS "${SRDF_OUT}" "${MAKE_STARTS}"
  COMMENT "the joints' start pose for ros2_control: homed, the jaws open"
  VERBATIM)
add_custom_target(arm_description_files ALL DEPENDS "${URDF_OUT}" "${SRDF_OUT}" "${STARTS_OUT}")

install(FILES "${URDF_OUT}" DESTINATION share/${PROJECT_NAME}/urdf)
install(FILES "${SRDF_OUT}" DESTINATION share/${PROJECT_NAME}/srdf)
install(FILES "${STARTS_OUT}" DESTINATION share/${PROJECT_NAME}/config)
# arm.urdf.xacro (the URDF with the ros2_control block for the chosen hardware) and its block, beside arm.urdf
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})   # symlinked under --symlink-install
install(DIRECTORY "${CAD_ROBOT}/meshes" "${CAD_ROBOT}/collision" DESTINATION share/${PROJECT_NAME})   # linked
# MuJoCo's model as committed (its revolute joints unlimited: nothing to rewrite), beside the meshes it names
install(FILES "${CAD_ROBOT}/arm.xml" DESTINATION share/${PROJECT_NAME})

ament_package()
