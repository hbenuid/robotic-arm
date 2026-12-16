# arm_mujoco: the arm simulated in MuJoCo, as a C++ ros2_control hardware plugin (software/ros/plan.md step 4.3) -
# kept apart from the arm's own plugins (arm_hardware), as robot makers keep simulation apart. One shared library,
# arm_mujoco, its plugin listed in arm_mujoco.xml for pluginlib, on conda-forge's libmujoco (MuJoCo's C library).
# Its C++ tests (test/, gtest) run with `colcon test`, which `pixi run check-all` runs after the build.
cmake_minimum_required(VERSION 3.22)
project(arm_mujoco LANGUAGES CXX)

# the C++ rules of software/ros/AGENTS.md: C++23 strictly, warnings as errors, compile commands for clang-tidy and
# clangd, and the sanitizers' build (ARM_SANITIZE, `pixi run sanitize`)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)
set(ARM_SANITIZE "" CACHE STRING "sanitizers to build with, as -fsanitize= takes them (address,undefined)")
if(ARM_SANITIZE)
  add_compile_options(-fsanitize=${ARM_SANITIZE} -fno-sanitize-recover=all -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=${ARM_SANITIZE})
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(mujoco REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(arm_mujoco SHARED src/mujoco_system.cpp)
target_include_directories(arm_mujoco PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(arm_mujoco PUBLIC
  hardware_interface::hardware_interface
  mujoco::mujoco
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)

# tells pluginlib, through the ament index, that this library holds a hardware_interface plugin
pluginlib_export_plugin_description_file(hardware_interface arm_mujoco.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS arm_mujoco EXPORT export_arm_mujoco
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(arm_description REQUIRED)
  # the robot description the launch makes for hardware:=sim, made at build by xacro: the tests load the plugin from
  # the arm's real description and block
  get_filename_component(DESCRIPTION "${arm_description_DIR}/.." ABSOLUTE)   # arm_description's share folder
  get_filename_component(DESCRIPTION_PREFIX "${arm_description_DIR}/../../.." ABSOLUTE)   # ... and install prefix
  set(SIM_URDF "${CMAKE_CURRENT_BINARY_DIR}/arm_sim.urdf")
  # xacro finds arm_description ($(find arm_description)) through AMENT_PREFIX_PATH, given here: colcon's build
  # environment on Linux does not hold this workspace's packages (CI's xacro found none)
  add_custom_command(
    OUTPUT "${SIM_URDF}"
    COMMAND ${CMAKE_COMMAND} -E env "AMENT_PREFIX_PATH=${DESCRIPTION_PREFIX}:$ENV{AMENT_PREFIX_PATH}"
            xacro "${DESCRIPTION}/urdf/arm.urdf.xacro" hardware:=sim -o "${SIM_URDF}"
    DEPENDS "${DESCRIPTION}/urdf/arm.urdf.xacro" "${DESCRIPTION}/urdf/arm.ros2_control.xacro"
            "${DESCRIPTION}/urdf/arm.urdf" "${DESCRIPTION}/config/initial_positions.yaml"
    COMMENT "the arm's robot description for hardware:=sim, for the tests"
    VERBATIM)
  add_custom_target(arm_sim_urdf ALL DEPENDS "${SIM_URDF}")
  # a ROS domain of its own, discovery on this machine only (software/ros/AGENTS.md); this package's install on
  # AMENT_PREFIX_PATH, so pluginlib finds the plugin however the test is run
  ament_add_gtest(test_mujoco_system test/test_mujoco_system.cpp
    SKIP_LINKING_MAIN_LIBRARIES   # its own main(): rclcpp::init around the tests
    ENV ROS_DOMAIN_ID=62 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST UBSAN_OPTIONS=print_stacktrace=1
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  add_dependencies(test_mujoco_system arm_sim_urdf)
  target_compile_definitions(test_mujoco_system PRIVATE ARM_SIM_URDF="${SIM_URDF}")
  target_link_libraries(test_mujoco_system hardware_interface::hardware_interface rclcpp::rclcpp)
endif()

ament_export_targets(export_arm_mujoco HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface mujoco pluginlib rclcpp rclcpp_lifecycle)
ament_package()
