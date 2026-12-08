cmake_minimum_required(VERSION 3.25)

project(nucleo_f411re_baremetal LANGUAGES C ASM)

set(MOTIONSCRIBE_PHASE2_MODE "3" CACHE STRING
    "0: baseline, 1: transition audit, 2: mechanical Home fixed, 3: mechanical Home with Roll")
if(NOT MOTIONSCRIBE_PHASE2_MODE MATCHES "^[0123]$")
    message(FATAL_ERROR "MOTIONSCRIBE_PHASE2_MODE must be 0, 1, 2 or 3")
endif()
option(BUILD_MOTIONSCRIBE_APP "Build the MotionScribe V4 application firmware" ON)
option(MOTIONSCRIBE_V4_1472_PLAN_ONLY "Legacy default for the nominal V4 dry run" OFF)
# 默认几何与正式 V4 preset 对齐，普通 CMake 配置也使用当前笔架模型。
option(MOTIONSCRIBE_V4_1472_GEOMETRY
    "Use measured V4 link lengths with S4 fixed at 1472 us"
    ON)
set(default_servo_pwm ON)
if(MOTIONSCRIBE_V4_1472_PLAN_ONLY)
    set(default_servo_pwm OFF)
endif()
option(MOTIONSCRIBE_ENABLE_SERVO_PWM
    "Route timer PWM to the four servo output pins"
    "${default_servo_pwm}")

option(MOTIONSCRIBE_COMPAT_ROLL "Use coordinated Roll with the legacy Home and calibration" OFF)
option(BUILD_PWM_SCOPE_TEST "Build the independent four-channel PWM scope test" OFF)

if(NOT BUILD_MOTIONSCRIBE_APP AND NOT BUILD_PWM_SCOPE_TEST)
    message(FATAL_ERROR "Select a MotionScribe firmware target")
endif()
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
if(BUILD_PWM_SCOPE_TEST)
    add_nucleo_firmware(motionscribe_pwm_scope tests/bench/pwm_scope_main.c)
    target_sources(motionscribe_pwm_scope PRIVATE drivers/board.c drivers/servo_pwm.c)
    target_include_directories(motionscribe_pwm_scope PRIVATE app)

    foreach(joint RANGE 1 3)
        set(target "motionscribe_pwm_travel_s${joint}")
        add_nucleo_firmware(${target} tests/bench/pwm_travel_main.c)
        set_target_properties(${target} PROPERTIES EXCLUDE_FROM_ALL TRUE)
        target_sources(${target} PRIVATE drivers/board.c drivers/servo_pwm.c)
        target_include_directories(${target} PRIVATE app)
        target_compile_definitions(${target} PRIVATE PWM_TRAVEL_JOINT=${joint})
    endforeach()
endif()

if(BUILD_MOTIONSCRIBE_APP)
    include(cmake/ray-core.cmake)
    include(motion/sources.cmake)
    add_nucleo_firmware(motionscribe_hover app/main.c)
    target_sources(motionscribe_hover PRIVATE
        drivers/board.c
        drivers/i2c_target.c
        app/motion_task.c
        ${MOTIONSCRIBE_PLANNER_SOURCE}
        ${MOTIONSCRIBE_MODEL_SOURCES}
        app/replay.c
        drivers/servo_pwm.c)
    target_include_directories(motionscribe_hover PRIVATE app)
    target_compile_options(motionscribe_hover PRIVATE
        "$<$<COMPILE_LANGUAGE:C>:-O2;-fstack-usage>")
    target_compile_definitions(motionscribe_hover PRIVATE
        MOTIONSCRIBE_PREIK_CAPTURE MOTIONSCRIBE_PHASE2_MODE=${MOTIONSCRIBE_PHASE2_MODE})
    target_sources(motionscribe_hover PRIVATE
        protocol/wire_task_data.c
        ${MOTIONSCRIBE_RAY_PLANNER}
        ${MOTIONSCRIBE_RAY_MODEL}
        ${MOTIONSCRIBE_RAY_PRESETS})
    target_include_directories(motionscribe_hover PRIVATE "${RAY_CORE}/Inc" "${RAY_CORE}/Src")
    target_link_libraries(motionscribe_hover PRIVATE m)
    if(MOTIONSCRIBE_COMPAT_ROLL)
        if(NOT MOTIONSCRIBE_PHASE2_MODE EQUAL 0 OR NOT MOTIONSCRIBE_V4_1472_GEOMETRY)
            message(FATAL_ERROR "Compatibility Roll requires mode 0 and the 1472 linkage geometry")
        endif()
        target_compile_definitions(motionscribe_hover PRIVATE MOTIONSCRIBE_COMPAT_ROLL)
    endif()
    if(MOTIONSCRIBE_V4_1472_GEOMETRY)
        target_compile_definitions(motionscribe_hover PRIVATE MOTIONSCRIBE_V4_1472_GEOMETRY)
    endif()
    if(NOT MOTIONSCRIBE_ENABLE_SERVO_PWM OR MOTIONSCRIBE_PHASE2_MODE EQUAL 1)
        target_compile_definitions(motionscribe_hover PRIVATE MOTIONSCRIBE_DISABLE_SERVO_PWM)
    endif()
endif()
