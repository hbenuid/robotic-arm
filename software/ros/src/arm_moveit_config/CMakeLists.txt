# arm_moveit_config: MoveIt for the arm - its config (config/), the files written at build from arm_description and
# the arm's saved settings (scripts/make_moveit_files.py), the fake arm's launch (launch/).
cmake_minimum_required(VERSION 3.22)
project(arm_moveit_config NONE)

find_package(ament_cmake REQUIRED)
find_package(arm_description REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)   # the pixi environment's, which has robotic_arm

get_filename_component(REPO "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(ARM_SETTINGS "${REPO}/software/control/src/robotic_arm/arm_settings.json")
get_filename_component(DESCRIPTION "${arm_description_DIR}/.." ABSOLUTE)   # arm_description's share folder
set(MAKE_FILES "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_moveit_files.py")
set(OUT "${CMAKE_CURRENT_BINARY_DIR}/generated")

# joint_limits.yaml (the saved speeds and ramps) and arm_fake.urdf (the URDF + mock hardware from the homed pose).
# Written again whenever arm_description's files, the saved settings or the script changed.
add_custom_command(
  OUTPUT "${OUT}/joint_limits.yaml" "${OUT}/arm_fake.urdf"
  COMMAND "${Python3_EXECUTABLE}" "${MAKE_FILES}" "${DESCRIPTION}/urdf/arm.urdf" "${DESCRIPTION}/srdf/arm.srdf"
          "${ARM_SETTINGS}" "${OUT}"
  DEPENDS "${DESCRIPTION}/urdf/arm.urdf" "${DESCRIPTION}/srdf/arm.srdf" "${ARM_SETTINGS}" "${MAKE_FILES}"
  COMMENT "MoveIt's joint limits and the fake arm's URDF from the saved settings"
  VERBATIM)
add_custom_target(arm_moveit_files ALL DEPENDS "${OUT}/joint_limits.yaml" "${OUT}/arm_fake.urdf")

install(FILES "${OUT}/joint_limits.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(FILES "${OUT}/arm_fake.urdf" DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})   # symlinked under --symlink-install
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
