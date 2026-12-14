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
set(URDF_OUT "${CMAKE_CURRENT_BINARY_DIR}/urdf/arm.urdf")

# arm.urdf for ROS (scripts/make_urdf.py): package:// mesh paths, the saved limits. Written again whenever the CAD's
# URDF, the saved settings or the script changed: `pixi run mirror` / `sliders` build first.
add_custom_command(
  OUTPUT "${URDF_OUT}"
  COMMAND "${Python3_EXECUTABLE}" "${MAKE_URDF}" "${CAD_ROBOT}/arm.urdf" "${ARM_SETTINGS}" "${URDF_OUT}"
  DEPENDS "${CAD_ROBOT}/arm.urdf" "${ARM_SETTINGS}" "${MAKE_URDF}"
  COMMENT "arm.urdf for ROS: package:// mesh paths, the saved limits"
  VERBATIM)
add_custom_target(arm_urdf ALL DEPENDS "${URDF_OUT}")

install(FILES "${URDF_OUT}" DESTINATION share/${PROJECT_NAME}/urdf)
install(FILES "${CAD_ROBOT}/arm.srdf" DESTINATION share/${PROJECT_NAME}/srdf)
install(DIRECTORY "${CAD_ROBOT}/meshes" DESTINATION share/${PROJECT_NAME})   # symlinked under --symlink-install

ament_package()
