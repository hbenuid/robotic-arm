# arm_hardware: the arm's own ros2_control hardware plugins, in C++ (software/ros/plan.md step 4): one shared library,
# arm_hardware, its plugins listed in arm_hardware.xml for pluginlib: the echo hardware (step 4.2) and the real arm's,
# MksServoSystem (step 4.5), on the C++ driver library mks_servo (step 4.4).
# Its C++ tests (test/, gtest) run with `colcon test`, which `pixi run check-all` runs after the build.
cmake_minimum_required(VERSION 3.22)
project(arm_hardware LANGUAGES CXX)

# C++23, the newest standard both compilers fully support (clang 21, gcc 15), strictly: no GNU extensions
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # build/<package>/compile_commands.json: clang-tidy's and clangd's input
# the installed library keeps the paths of the libraries it links (mks_servo's, in its own install folder): it finds
# them itself, and CMake's install never strips a path colcon's symlinked install already stripped (macOS's
# install_name_tool then fails: "no LC_RPATH load command")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)   # a warning fails the build, on both machines and CI

# `pixi run sanitize` (scripts/cpp_tools.py) builds the package again, in build-sanitize/, with the sanitizers
# ARM_SANITIZE lists - address (AddressSanitizer: memory errors) and undefined (UndefinedBehaviorSanitizer) - in
# every object and test, and runs its tests there: the first error stops the test with its stack. The normal build
# never has them.
set(ARM_SANITIZE "" CACHE STRING "sanitizers to build with, as -fsanitize= takes them (address,undefined)")
if(ARM_SANITIZE)
  add_compile_options(-fsanitize=${ARM_SANITIZE} -fno-sanitize-recover=all -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=${ARM_SANITIZE})
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(mks_servo REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(arm_hardware SHARED src/echo_system.cpp src/mks_servo_system.cpp)
target_include_directories(arm_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(arm_hardware PUBLIC
  hardware_interface::hardware_interface
  mks_servo::mks_servo
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)

# tells pluginlib, through the ament index, that this library holds hardware_interface plugins
pluginlib_export_plugin_description_file(hardware_interface arm_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS arm_hardware EXPORT export_arm_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  # the plugin loaded as the controller manager loads it - by name, through pluginlib - from a robot description; a
  # ROS domain of its own and discovery on this machine only (software/ros/AGENTS.md), though it starts no node.
  # pluginlib finds the plugin through the ament index of AMENT_PREFIX_PATH: the test adds this package's own install
  # to it, so it finds it however it is run (CI's colcon test on Linux did not add it, and no plugin loaded)
  ament_add_gtest(test_echo_system test/test_echo_system.cpp
    SKIP_LINKING_MAIN_LIBRARIES   # its own main(): rclcpp::init around the tests
    ENV ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST UBSAN_OPTIONS=print_stacktrace=1
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  target_link_libraries(test_echo_system
    hardware_interface::hardware_interface
    rclcpp::rclcpp
    ros2_control_test_assets::ros2_control_test_assets)
  # the real arm's plugin on stand-in boards behind a pseudo-terminal (its CANable)
  ament_add_gtest(test_mks_servo_system test/test_mks_servo_system.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_DOMAIN_ID=63 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST UBSAN_OPTIONS=print_stacktrace=1
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  target_link_libraries(test_mks_servo_system
    hardware_interface::hardware_interface
    mks_servo::mks_servo
    rclcpp::rclcpp
    ros2_control_test_assets::ros2_control_test_assets)
endif()

ament_export_targets(export_arm_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface mks_servo pluginlib rclcpp rclcpp_lifecycle)
ament_package()
