# mks_servo: a C++ driver for MKS SERVO42D/57D boards over CAN, with no ROS in it (software/ros/plan.md step 4.4) -
# the way robot makers keep their drivers (UR's ur_client_library, Franka's libfranka): the protocol's frames, a
# CANable on slcan, a board's requests. The real arm's ros2_control plugin (step 4.5) stands on it. Its C++ tests
# (test/, gtest) run with `colcon test`; one matches every frame byte for byte against robotic_arm's own, made at build.
cmake_minimum_required(VERSION 3.22)
project(mks_servo LANGUAGES CXX)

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

add_library(mks_servo SHARED src/protocol.cpp src/slcan_bus.cpp src/board.cpp)
target_include_directories(mks_servo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS mks_servo EXPORT export_mks_servo
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)   # the pixi environment's, which has robotic_arm
  # robotic_arm's frames for every command and reply mks_servo handles, made again whenever the script or
  # robotic_arm's protocol layer changed
  get_filename_component(REPO "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
  set(MOTOR_DRIVER "${REPO}/software/control/src/robotic_arm/motor_driver.py")
  set(GOLDEN "${CMAKE_CURRENT_BINARY_DIR}/golden_frames.txt")
  add_custom_command(
    OUTPUT "${GOLDEN}"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_golden_frames.py" "${GOLDEN}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_golden_frames.py" "${MOTOR_DRIVER}"
    COMMENT "robotic_arm's frames, for mks_servo's test"
    VERBATIM)
  add_custom_target(golden_frames ALL DEPENDS "${GOLDEN}")

  ament_add_gtest(test_protocol test/test_protocol.cpp ENV UBSAN_OPTIONS=print_stacktrace=1)
  add_dependencies(test_protocol golden_frames)
  target_compile_definitions(test_protocol PRIVATE GOLDEN_FRAMES="${GOLDEN}")
  target_link_libraries(test_protocol mks_servo)
  ament_add_gtest(test_board test/test_board.cpp ENV UBSAN_OPTIONS=print_stacktrace=1)
  target_link_libraries(test_board mks_servo)
  ament_add_gtest(test_slcan_bus test/test_slcan_bus.cpp ENV UBSAN_OPTIONS=print_stacktrace=1)
  target_link_libraries(test_slcan_bus mks_servo)
endif()

ament_export_targets(export_mks_servo HAS_LIBRARY_TARGET)
ament_package()
