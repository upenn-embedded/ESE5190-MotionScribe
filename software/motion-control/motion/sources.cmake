# Shared production translation units. Ray is selected by cmake/ray-core.cmake.
set(MOTIONSCRIBE_MODEL_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/../app/v4_kinematics.c"
    "${CMAKE_CURRENT_LIST_DIR}/../app/v4_coordination.c")
set(MOTIONSCRIBE_PLANNER_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../app/hover_plan.c")
set(MOTIONSCRIBE_RAY_PLANNER "${RAY_CORE}/Src/path_planner.c")
set(MOTIONSCRIBE_RAY_MODEL "${RAY_CORE}/Src/kinematics.c")
set(MOTIONSCRIBE_RAY_PRESETS "${RAY_CORE}/Src/preset_library.c")
