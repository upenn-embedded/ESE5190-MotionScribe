cmake_minimum_required(VERSION 3.25)
project(motionscribe_host_tests LANGUAGES C)

include(CTest)
include("../../cmake/ray-core.cmake")

add_executable(trajectory_test
    trajectory_test.c
    ../../app/hover_plan.c
    ../../app/v4_kinematics.c
    "${RAY_CORE}/Src/kinematics.c"
    "${RAY_CORE}/Src/path_planner.c"
    "${RAY_CORE}/Src/preset_library.c")
target_include_directories(trajectory_test PRIVATE ../../app "${RAY_CORE}/Inc")
target_compile_features(trajectory_test PRIVATE c_std_11)
target_compile_definitions(trajectory_test PRIVATE
    MOTIONSCRIBE_PREIK_CAPTURE MOTIONSCRIBE_V4_1472_GEOMETRY)
if(NOT MSVC)
    target_link_libraries(trajectory_test PRIVATE m)
endif()

add_executable(replay_test replay_test.c ../../app/replay.c)
target_include_directories(replay_test PRIVATE mocks ../../app "${RAY_CORE}/Inc")
target_compile_features(replay_test PRIVATE c_std_11)

add_test(NAME v4_trajectory COMMAND trajectory_test)
add_test(NAME replay_state_machine COMMAND replay_test)
