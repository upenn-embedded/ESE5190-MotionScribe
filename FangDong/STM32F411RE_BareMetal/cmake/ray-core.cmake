find_package(Git REQUIRED)
set(RAY_COMMIT d9d30e6c3b3fac70a84262879bf2aee89cf09831)
set(RAY_SUBDIR "Ray/Adaptive_Resampling/Core")
set(RAY_BUILD_DIR "${CMAKE_CURRENT_BINARY_DIR}/ray-${RAY_COMMIT}")
set(RAY_CORE "${RAY_BUILD_DIR}/${RAY_SUBDIR}")

# Extract the reviewed Ray implementation and typography data from the main history.
if(NOT EXISTS "${RAY_BUILD_DIR}/.extracted")
    execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse --show-toplevel
                    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
                    OUTPUT_VARIABLE repo_root OUTPUT_STRIP_TRAILING_WHITESPACE
                    COMMAND_ERROR_IS_FATAL ANY)
    file(MAKE_DIRECTORY "${RAY_BUILD_DIR}")
    set(archive "${RAY_BUILD_DIR}/core.tar")
    execute_process(COMMAND "${GIT_EXECUTABLE}" archive "--output=${archive}"
                            "${RAY_COMMIT}" "${RAY_SUBDIR}"
                    WORKING_DIRECTORY "${repo_root}"
                    RESULT_VARIABLE result)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "Ray commit ${RAY_COMMIT} is required. Use a Git clone containing this main history.")
    endif()
    file(ARCHIVE_EXTRACT INPUT "${archive}" DESTINATION "${RAY_BUILD_DIR}")
    file(REMOVE "${archive}")
    file(TOUCH "${RAY_BUILD_DIR}/.extracted")
endif()
