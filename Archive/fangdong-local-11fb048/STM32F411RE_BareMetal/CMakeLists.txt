cmake_minimum_required(VERSION 3.25)

project(nucleo_f411re_baremetal LANGUAGES C ASM)

option(BUILD_SERVO_PWM_TEST "Build the SG92R servo PWM bench test" OFF)
option(BUILD_FIVE_SERVO_PWM_TEST "Build the five-servo PWM bench test" OFF)
set(FANGDONG_WRITING_HEADER "" CACHE FILEPATH "Optional generated pen-path header for the five-servo bench")
option(FANGDONG_WRITING_UPLOAD "Receive a bounded hover path over the bench UART" OFF)
set(FANGDONG_RAY_CORE "" CACHE PATH "Ray Core sources for the I2C handwriting bench")
option(BUILD_S2_HOME_BENCH_TEST "Build the isolated S2 Home bench test" OFF)
option(BUILD_CIRCLE_DRY_RUN_BENCH "Build the no-motion UART circle replay bench" OFF)
option(BUILD_CIRCLE_S1_MOTION_BENCH "Build the circle replay with B1-gated S1 jog" OFF)
option(BUILD_COORDINATE_IK_TEST "Build the coordinate IK servo bench test" OFF)

set(STM32_DFP_ROOT "$ENV{CMSIS_PACK_ROOT}")
if(NOT STM32_DFP_ROOT)
    set(STM32_DFP_ROOT "$ENV{LOCALAPPDATA}/stm32cube/packs")
endif()

file(GLOB STM32_DFP_CANDIDATES LIST_DIRECTORIES TRUE
    "${STM32_DFP_ROOT}/STMicroelectronics/stm32f4xx_dfp/*")
list(SORT STM32_DFP_CANDIDATES)
list(REVERSE STM32_DFP_CANDIDATES)

set(STM32F4_DFP_DIR "")
foreach(candidate IN LISTS STM32_DFP_CANDIDATES)
    if(EXISTS "${candidate}/Source/startup_stm32f411xx.S")
        set(STM32F4_DFP_DIR "${candidate}")
        break()
    endif()
endforeach()

if(NOT STM32F4_DFP_DIR)
    message(FATAL_ERROR
        "STM32F4 DFP not found. Install STMicroelectronics.stm32f4xx_dfp with the STM32Cube pack manager.")
endif()

set(STM32F411_LINKER_SCRIPT
    "${STM32F4_DFP_DIR}/Source/Templates/gcc/linker/stm32f411xe_flash.ld")

function(add_nucleo_executable target entry_point)
    add_executable(${target}
        "${entry_point}"
        src/system_stm32f4xx.c
        "${STM32F4_DFP_DIR}/Source/startup_stm32f411xx.S")

    set_target_properties(${target} PROPERTIES SUFFIX ".elf")

    target_compile_options(${target} PRIVATE
        -mcpu=cortex-m4
        -mthumb
        -mfloat-abi=soft
        -ffunction-sections
        -fdata-sections
        -Wall
        -Wextra
        "$<$<COMPILE_LANGUAGE:C>:-std=c11>")

    target_link_options(${target} PRIVATE
        -mcpu=cortex-m4
        -mthumb
        -mfloat-abi=soft
        "-T${STM32F411_LINKER_SCRIPT}"
        -Wl,--gc-sections
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${target}.map"
        --specs=nosys.specs
        -nostartfiles)

    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND "${CMAKE_OBJCOPY}" -O ihex
            "$<TARGET_FILE:${target}>"
            "$<TARGET_FILE_DIR:${target}>/${target}.hex"
        BYPRODUCTS "${CMAKE_CURRENT_BINARY_DIR}/${target}.hex"
        VERBATIM)
endfunction()

add_nucleo_executable(nucleo_f411re src/main.c)

if(BUILD_SERVO_PWM_TEST OR BUILD_COORDINATE_IK_TEST OR BUILD_FIVE_SERVO_PWM_TEST OR
   BUILD_S2_HOME_BENCH_TEST OR BUILD_CIRCLE_DRY_RUN_BENCH OR BUILD_CIRCLE_S1_MOTION_BENCH)
    include(FetchContent)

    # Populate only the header dependencies. The selected subdirectories have
    # no CMake project, so no vendor targets are added to this build.
    FetchContent_Declare(st_cmsis_device_f4
        URL https://codeload.github.com/STMicroelectronics/cmsis-device-f4/tar.gz/refs/tags/v2.6.11
        DOWNLOAD_NAME st-cmsis-device-f4-v2.6.11.tar.gz
        URL_HASH SHA256=c0dce054b1cd53135a3763c97b6cdef02a96d2495c78d8677cdbf37114d47a0c
        DOWNLOAD_EXTRACT_TIMESTAMP FALSE
        SOURCE_SUBDIR Include)
    FetchContent_Declare(arm_cmsis_core
        URL https://codeload.github.com/ARM-software/CMSIS_5/tar.gz/refs/tags/5.9.0
        DOWNLOAD_NAME arm-cmsis-5.9.0.tar.gz
        URL_HASH SHA256=9ce693dd15c41f02506adda79323c077912b3211303ca0d9b28b8ebe735a7031
        DOWNLOAD_EXTRACT_TIMESTAMP FALSE
        SOURCE_SUBDIR CMSIS/Core/Include)
    FetchContent_MakeAvailable(st_cmsis_device_f4 arm_cmsis_core)

    function(add_nucleo_bench target entry_point)
        add_nucleo_executable(${target} "${entry_point}")
        target_include_directories(${target} SYSTEM PRIVATE
            "${st_cmsis_device_f4_SOURCE_DIR}/Include"
            "${arm_cmsis_core_SOURCE_DIR}/CMSIS/Core/Include")
    endfunction()
endif()

if(BUILD_SERVO_PWM_TEST)
    add_nucleo_bench(nucleo_f411re_servo_pwm tests/servo_bench.c)
endif()

if(BUILD_COORDINATE_IK_TEST)
    add_nucleo_bench(nucleo_f411re_coordinate_ik tests/coordinate_ik_bench.c)
    target_link_libraries(nucleo_f411re_coordinate_ik PRIVATE m)
endif()

if(BUILD_FIVE_SERVO_PWM_TEST)
    add_nucleo_bench(nucleo_f411re_five_servo_pwm tests/five_servo_bench.c)
    if(FANGDONG_RAY_CORE)
        if(FANGDONG_WRITING_HEADER OR FANGDONG_WRITING_UPLOAD)
            message(FATAL_ERROR "Select one handwriting input")
        endif()
        target_sources(nucleo_f411re_five_servo_pwm PRIVATE tests/writing_i2c_bench.c
            "${FANGDONG_RAY_CORE}/Src/i2c_protocol.c"
            "${FANGDONG_RAY_CORE}/Src/path_planner.c"
            "${FANGDONG_RAY_CORE}/Src/kinematics.c"
            "${FANGDONG_RAY_CORE}/Src/preset_library.c")
        target_include_directories(nucleo_f411re_five_servo_pwm PRIVATE "${FANGDONG_RAY_CORE}/Inc")
        target_compile_definitions(nucleo_f411re_five_servo_pwm PRIVATE
            FANGDONG_WRITING_UPLOAD FANGDONG_WRITING_I2C MOTIONSCRIBE_PREIK_CAPTURE)
        target_link_libraries(nucleo_f411re_five_servo_pwm PRIVATE m)
    elseif(FANGDONG_WRITING_UPLOAD)
        if(FANGDONG_WRITING_HEADER)
            message(FATAL_ERROR "Choose either UART writing upload or a built-in writing path")
        endif()
        target_compile_definitions(nucleo_f411re_five_servo_pwm PRIVATE FANGDONG_WRITING_UPLOAD)
    elseif(FANGDONG_WRITING_HEADER)
        get_filename_component(writing_header "${FANGDONG_WRITING_HEADER}" ABSOLUTE
                               BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
        if(NOT EXISTS "${writing_header}")
            message(FATAL_ERROR "FANGDONG_WRITING_HEADER does not exist: ${writing_header}")
        endif()
        target_compile_definitions(nucleo_f411re_five_servo_pwm PRIVATE
                                   FANGDONG_WRITING_HEADER="${writing_header}")
    endif()
endif()

if(BUILD_CIRCLE_DRY_RUN_BENCH)
    add_nucleo_bench(nucleo_f411re_circle_dry_run tests/circle_dry_run_bench.c)
endif()

if(BUILD_CIRCLE_S1_MOTION_BENCH)
    add_nucleo_bench(nucleo_f411re_circle_s1_motion tests/circle_dry_run_bench.c)
    target_compile_definitions(nucleo_f411re_circle_s1_motion PRIVATE CIRCLE_S1_MOTION_BENCH)
endif()

if(BUILD_S2_HOME_BENCH_TEST)
    set(S2_HOME_US "0" CACHE STRING "Measured S2 Home pulse in microseconds (0 disables output)")
    if(NOT S2_HOME_US MATCHES "^(0|[1-9][0-9]*)$" OR S2_HOME_US GREATER_EQUAL 20000)
        message(FATAL_ERROR "S2_HOME_US must be 0 or a calibrated integer below 20000 us.")
    endif()

    add_nucleo_bench(nucleo_f411re_s2_home_bench tests/five_servo_bench.c)
    target_compile_definitions(nucleo_f411re_s2_home_bench PRIVATE
        "S2_HOME_BENCH_US=${S2_HOME_US}")
endif()
