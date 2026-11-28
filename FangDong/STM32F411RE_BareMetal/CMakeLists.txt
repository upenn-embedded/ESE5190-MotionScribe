cmake_minimum_required(VERSION 3.25)

# Purpose: Build the MotionScribe application and independent register-level test firmware.
# Core Logic: Select the application or a standalone test target and its matching CMake preset.
# Hardware Interface: STM32F411RE with ST CMSIS startup/device support; no HAL.
# Run/Verify: Configure and build the named preset, then use its matching VS Code ST-LINK launch target.
project(nucleo_f411re_baremetal LANGUAGES C ASM)

option(BUILD_MOTIONSCRIBE_APP "Build the MotionScribe V4 application firmware" OFF)
option(MOTIONSCRIBE_V4_1472_PLAN_ONLY "Legacy default for the nominal V4 dry run" OFF)
option(MOTIONSCRIBE_V4_1472_GEOMETRY
    "Use measured V4 link lengths with S4 fixed at 1472 us"
    "${MOTIONSCRIBE_V4_1472_PLAN_ONLY}")
set(default_servo_pwm ON)
if(MOTIONSCRIBE_V4_1472_PLAN_ONLY)
    set(default_servo_pwm OFF)
endif()
option(MOTIONSCRIBE_ENABLE_SERVO_PWM
    "Route timer PWM to the four servo output pins"
    "${default_servo_pwm}")

option(BUILD_SERVO_PWM_TEST "构建 SG92R 舵机 PWM 台架测试" OFF)
option(BUILD_FIVE_SERVO_PWM_TEST "构建五舵机 PWM 台架测试" OFF)
option(BUILD_S2_HOME_BENCH_TEST "构建独立的 S2 Home 台架测试" OFF)
option(BUILD_CIRCLE_DRY_RUN_BENCH "构建无舵机动作的 UART 圆轨迹回放测试" OFF)
option(BUILD_CIRCLE_S1_MOTION_BENCH "构建由 B1 按键控制 S1 点动的圆轨迹回放测试" OFF)
option(BUILD_COORDINATE_IK_TEST "构建坐标逆运动学舵机台架测试" OFF)
option(BUILD_WRITING_I2C_BENCH "构建独立的 I2C 书写轨迹联调台架" OFF)
set(FANGDONG_WRITING_HEADER "" CACHE FILEPATH "可选的五舵机测试轨迹头文件")
option(FANGDONG_WRITING_UPLOAD "允许五舵机测试通过 UART 接收悬停轨迹" OFF)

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
        platform/system_stm32f4xx.c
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

add_nucleo_executable(nucleo_f411re_led_smoke
    tests/firmware/board/led_smoke.c)

if(BUILD_MOTIONSCRIBE_APP OR BUILD_WRITING_I2C_BENCH OR BUILD_SERVO_PWM_TEST OR
   BUILD_COORDINATE_IK_TEST OR BUILD_FIVE_SERVO_PWM_TEST OR
   BUILD_S2_HOME_BENCH_TEST OR BUILD_CIRCLE_DRY_RUN_BENCH OR BUILD_CIRCLE_S1_MOTION_BENCH)
    include(FetchContent)

    # 仅获取头文件依赖；所选子目录不含 CMake 项目，因此不会引入厂商构建目标。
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

    function(add_nucleo_firmware target entry_point)
        add_nucleo_executable(${target} "${entry_point}")
        target_include_directories(${target} SYSTEM PRIVATE
            "${st_cmsis_device_f4_SOURCE_DIR}/Include"
            "${arm_cmsis_core_SOURCE_DIR}/CMSIS/Core/Include")
    endfunction()
endif()

if(BUILD_MOTIONSCRIBE_APP OR BUILD_WRITING_I2C_BENCH)
    include(cmake/ray-core.cmake)

    function(add_ray_core_sources target)
        target_sources(${target} PRIVATE
            "${RAY_CORE}/Src/i2c_protocol.c"
            "${RAY_CORE}/Src/path_planner.c"
            "${RAY_CORE}/Src/kinematics.c"
            "${RAY_CORE}/Src/preset_library.c")
        target_include_directories(${target} PRIVATE "${RAY_CORE}/Inc")
        target_link_libraries(${target} PRIVATE m)
    endfunction()
endif()

if(BUILD_SERVO_PWM_TEST)
    add_nucleo_firmware(nucleo_f411re_servo_pwm_bench
        tests/firmware/drivers/servo_pwm_bench.c)
endif()

if(BUILD_COORDINATE_IK_TEST)
    add_nucleo_firmware(nucleo_f411re_coordinate_ik_bench
        tests/firmware/kinematics/coordinate_ik_bench.c)
    target_link_libraries(nucleo_f411re_coordinate_ik_bench PRIVATE m)
endif()

if(BUILD_FIVE_SERVO_PWM_TEST)
    add_nucleo_firmware(nucleo_f411re_five_servo_bench
        tests/firmware/motion_control/five_servo_bench.c)
    if(FANGDONG_WRITING_UPLOAD AND FANGDONG_WRITING_HEADER)
        message(FATAL_ERROR "Select either UART upload or a built-in writing path")
    elseif(FANGDONG_WRITING_UPLOAD)
        target_compile_definitions(nucleo_f411re_five_servo_bench PRIVATE FANGDONG_WRITING_UPLOAD)
    elseif(FANGDONG_WRITING_HEADER)
        get_filename_component(writing_header "${FANGDONG_WRITING_HEADER}" ABSOLUTE
                               BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
        if(NOT EXISTS "${writing_header}")
            message(FATAL_ERROR "FANGDONG_WRITING_HEADER does not exist: ${writing_header}")
        endif()
        target_compile_definitions(nucleo_f411re_five_servo_bench PRIVATE
                                   FANGDONG_WRITING_HEADER="${writing_header}")
    endif()
endif()

if(BUILD_WRITING_I2C_BENCH)
    add_nucleo_firmware(nucleo_f411re_writing_i2c_bench
        tests/firmware/motion_control/five_servo_bench.c)
    target_sources(nucleo_f411re_writing_i2c_bench PRIVATE
        tests/firmware/communication/writing_i2c_bench.c)
    target_include_directories(nucleo_f411re_writing_i2c_bench PRIVATE
        tests/firmware/communication)
    target_compile_definitions(nucleo_f411re_writing_i2c_bench PRIVATE
        FANGDONG_WRITING_UPLOAD FANGDONG_WRITING_I2C MOTIONSCRIBE_PREIK_CAPTURE)
    add_ray_core_sources(nucleo_f411re_writing_i2c_bench)
endif()

if(BUILD_CIRCLE_DRY_RUN_BENCH)
    add_nucleo_firmware(nucleo_f411re_circle_uart_replay
        tests/firmware/communication/circle_uart_replay_bench.c)
endif()

if(BUILD_CIRCLE_S1_MOTION_BENCH)
    add_nucleo_firmware(nucleo_f411re_circle_s1_jog
        tests/firmware/communication/circle_uart_replay_bench.c)
    target_compile_definitions(nucleo_f411re_circle_s1_jog PRIVATE CIRCLE_S1_MOTION_BENCH)
endif()

if(BUILD_S2_HOME_BENCH_TEST)
    set(S2_HOME_US "0" CACHE STRING "S2 Home 实测脉宽（微秒；0 表示关闭输出）")
    if(NOT S2_HOME_US MATCHES "^(0|[1-9][0-9]*)$" OR S2_HOME_US GREATER_EQUAL 20000)
        message(FATAL_ERROR "S2_HOME_US 必须为 0 或小于 20000 微秒的已标定整数。")
    endif()

    add_nucleo_firmware(nucleo_f411re_s2_home_bench
        tests/firmware/motion_control/five_servo_bench.c)
    target_compile_definitions(nucleo_f411re_s2_home_bench PRIVATE
        "S2_HOME_BENCH_US=${S2_HOME_US}")
endif()

if(BUILD_MOTIONSCRIBE_APP)
    add_nucleo_firmware(motionscribe_hover app/main.c)
    target_sources(motionscribe_hover PRIVATE
        app/board.c
        app/i2c_target.c
        app/motion_task.c
        app/hover_plan.c
        app/v4_kinematics.c
        app/replay.c
        app/servo_pwm.c)
    target_include_directories(motionscribe_hover PRIVATE app)
    target_compile_definitions(motionscribe_hover PRIVATE MOTIONSCRIBE_PREIK_CAPTURE)
    add_ray_core_sources(motionscribe_hover)
    if(MOTIONSCRIBE_V4_1472_GEOMETRY)
        target_compile_definitions(motionscribe_hover PRIVATE MOTIONSCRIBE_V4_1472_GEOMETRY)
    endif()
    if(NOT MOTIONSCRIBE_ENABLE_SERVO_PWM)
        target_compile_definitions(motionscribe_hover PRIVATE MOTIONSCRIBE_DISABLE_SERVO_PWM)
    endif()
endif()
