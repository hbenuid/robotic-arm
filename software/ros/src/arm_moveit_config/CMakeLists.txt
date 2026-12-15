# arm_moveit_config: MoveIt's settings for the arm - its config (config/) and the joint limits written at build from
# the arm's saved settings (scripts/make_moveit_files.py). arm_bringup's moveit.launch.py starts MoveIt with them.
cmake_minimum_required(VERSION 3.22)
project(arm_moveit_config NONE)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)   # the pixi environment's, which has robotic_arm

get_filename_component(REPO "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(ARM_SETTINGS "${REPO}/software/control/src/robotic_arm/arm_settings.json")
set(MAKE_FILES "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_moveit_files.py")
set(OUT "${CMAKE_CURRENT_BINARY_DIR}/generated")

# joint_limits.yaml (the saved speeds and ramps), written again whenever the saved settings or the script changed
add_custom_command(
  OUTPUT "${OUT}/joint_limits.yaml"
  COMMAND "${Python3_EXECUTABLE}" "${MAKE_FILES}" "${ARM_SETTINGS}" "${OUT}"
  DEPENDS "${ARM_SETTINGS}" "${MAKE_FILES}"
  COMMENT "MoveIt's joint limits from the saved settings"
  VERBATIM)
add_custom_target(arm_moveit_files ALL DEPENDS "${OUT}/joint_limits.yaml")

install(FILES "${OUT}/joint_limits.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})   # symlinked under --symlink-install
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
