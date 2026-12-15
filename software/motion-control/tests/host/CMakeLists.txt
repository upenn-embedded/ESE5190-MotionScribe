cmake_minimum_required(VERSION 3.25)
project(motionscribe_host_tests LANGUAGES C)

include(CTest)
include("../../cmake/v4-surface.cmake")
set(MOTIONSCRIBE_PHASE2_MODE "3" CACHE STRING
    "0: baseline, 1: transition audit, 2: mechanical Home fixed, 3: mechanical Home with Roll")
if(NOT MOTIONSCRIBE_PHASE2_MODE MATCHES "^[0123]$")
    message(FATAL_ERROR "MOTIONSCRIBE_PHASE2_MODE must be 0, 1, 2 or 3")
endif()
include("../../cmake/ray-core.cmake")
include("../../motion/sources.cmake")

add_library(v4_model STATIC ${MOTIONSCRIBE_MODEL_SOURCES} ${MOTIONSCRIBE_RAY_MODEL})
target_include_directories(v4_model PUBLIC ../../app "${RAY_CORE}/Inc")
target_compile_features(v4_model PUBLIC c_std_11)
target_compile_definitions(v4_model
    PRIVATE MOTIONSCRIBE_V4_1472_GEOMETRY
    PUBLIC MOTIONSCRIBE_PHASE2_MODE=${MOTIONSCRIBE_PHASE2_MODE}
        ${v4_surface_definitions})
option(MOTIONSCRIBE_TEST_PRODUCTION_LIMITS "Use the formal PWM-on model checks in Host tests" ON)
if(NOT MOTIONSCRIBE_TEST_PRODUCTION_LIMITS)
    target_compile_definitions(v4_model PRIVATE MOTIONSCRIBE_DISABLE_SERVO_PWM)
endif()

option(MOTIONSCRIBE_COMPAT_ROLL "Verify coordinated Roll with legacy Home" OFF)
if(MOTIONSCRIBE_COMPAT_ROLL)
    if(NOT MOTIONSCRIBE_PHASE2_MODE EQUAL 0)
        message(FATAL_ERROR "Compatibility Roll requires mode 0")
    endif()
    target_compile_definitions(v4_model PUBLIC MOTIONSCRIBE_COMPAT_ROLL MOTIONSCRIBE_DISABLE_SERVO_PWM)
endif()
if(NOT MSVC)
    target_link_libraries(v4_model PUBLIC m)
endif()

add_library(v4_planner STATIC ${MOTIONSCRIBE_PLANNER_SOURCE}
    ${MOTIONSCRIBE_RAY_PLANNER} ${MOTIONSCRIBE_RAY_PRESETS})
target_link_libraries(v4_planner PUBLIC v4_model)
target_compile_definitions(v4_planner PUBLIC MOTIONSCRIBE_PREIK_CAPTURE MOTIONSCRIBE_HOST_PHASE_TRACE)

add_executable(kinematics_test kinematics_test.c)
target_link_libraries(kinematics_test PRIVATE v4_model)

add_executable(trajectory_test trajectory_test.c)
target_link_libraries(trajectory_test PRIVATE v4_planner)

add_executable(protocol_test protocol_test.c ../../app/motion_task.c ../../protocol/wire_task_data.c)
target_include_directories(protocol_test PRIVATE mocks "${RAY_CORE}/Src")
target_link_libraries(protocol_test PRIVATE v4_planner)

add_executable(replay_test replay_test.c ../../app/replay.c)
target_include_directories(replay_test PRIVATE mocks ../../app "${RAY_CORE}/Inc")
target_compile_features(replay_test PRIVATE c_std_11)

add_test(NAME v4_kinematics COMMAND kinematics_test)
add_test(NAME v4_trajectory COMMAND trajectory_test)
add_test(NAME wire_protocol COMMAND protocol_test)
add_test(NAME replay_state_machine COMMAND replay_test)
add_test(NAME replay_state_machine_prequeued COMMAND replay_test prequeued)
add_test(NAME replay_state_machine_home_again COMMAND replay_test home-again)
add_test(NAME replay_state_machine_return_failure COMMAND replay_test return-failure)

# Opt in so native-only builds still work without a Python installation.
option(MOTIONSCRIBE_TEST_PI "Exercise the Pi client against the C application" OFF)
if(MOTIONSCRIBE_TEST_PI)
    find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
    add_executable(wire_loopback wire_loopback.c ../../app/replay.c
        ../../app/motion_task.c ../../protocol/wire_task_data.c)
    target_include_directories(wire_loopback PRIVATE mocks "${RAY_CORE}/Src")
    target_link_libraries(wire_loopback PRIVATE v4_planner)
    add_test(NAME pi_to_replay COMMAND "${Python3_EXECUTABLE}" -B
        "${CMAKE_CURRENT_SOURCE_DIR}/test_loopback.py" "$<TARGET_FILE:wire_loopback>")
    set_tests_properties(pi_to_replay PROPERTIES TIMEOUT 30)
endif()
