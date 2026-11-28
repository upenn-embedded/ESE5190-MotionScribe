# Purpose: Select the bundled ARM GCC cross-compilers for STM32F411RE firmware.
# Core Logic: Locate the newest installed ST GNU Arm toolchain and set C/ASM/objcopy tools.
# Hardware Interface: Cortex-M4 bare-metal target; this file does not configure peripherals.
# Run/Verify: Loaded automatically by each CMake configure preset.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m4)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(DEFINED ENV{CUBE_BUNDLE_PATH} AND NOT "$ENV{CUBE_BUNDLE_PATH}" STREQUAL "")
    set(CUBE_BUNDLE_ROOT "$ENV{CUBE_BUNDLE_PATH}")
else()
    set(CUBE_BUNDLE_ROOT "$ENV{LOCALAPPDATA}/stm32cube/bundles")
endif()

file(GLOB GNU_TOOLCHAIN_BIN_DIRS LIST_DIRECTORIES TRUE
    "${CUBE_BUNDLE_ROOT}/gnu-tools-for-stm32/*/bin")
list(SORT GNU_TOOLCHAIN_BIN_DIRS)
list(REVERSE GNU_TOOLCHAIN_BIN_DIRS)

set(ARM_GNU_BIN "")
foreach(candidate IN LISTS GNU_TOOLCHAIN_BIN_DIRS)
    if(EXISTS "${candidate}/arm-none-eabi-gcc.exe")
        set(ARM_GNU_BIN "${candidate}")
        break()
    endif()
endforeach()

if(NOT ARM_GNU_BIN)
    message(FATAL_ERROR
        "ST's GNU Arm toolchain was not found. Install the gnu-tools-for-stm32 bundle.")
endif()

set(CMAKE_C_COMPILER "${ARM_GNU_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_ASM_COMPILER "${ARM_GNU_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_OBJCOPY "${ARM_GNU_BIN}/arm-none-eabi-objcopy.exe")
