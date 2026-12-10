# =============================================================================
# ARM Cortex-M4F 交叉编译工具链（适配 STM32G474 / STM32G431）
# =============================================================================
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(DEFINED ENV{ARM_TOOLCHAIN_BIN} AND NOT "$ENV{ARM_TOOLCHAIN_BIN}" STREQUAL "")
    set(_ARM_BIN "$ENV{ARM_TOOLCHAIN_BIN}/")
else()
    set(_ARM_BIN "")
endif()

set(CMAKE_C_COMPILER   "${_ARM_BIN}arm-none-eabi-gcc")
set(CMAKE_CXX_COMPILER "${_ARM_BIN}arm-none-eabi-g++")
set(CMAKE_ASM_COMPILER "${_ARM_BIN}arm-none-eabi-gcc")
set(CMAKE_AR           "${_ARM_BIN}arm-none-eabi-ar")
set(CMAKE_OBJCOPY      "${_ARM_BIN}arm-none-eabi-objcopy")
set(CMAKE_SIZE         "${_ARM_BIN}arm-none-eabi-size")

set(_CPU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")
set(_COMMON_FLAGS "${_CPU_FLAGS} -ffunction-sections -fdata-sections -Wall -Wextra")

set(CMAKE_C_FLAGS_INIT   "${_COMMON_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${_COMMON_FLAGS} -fno-exceptions -fno-rtti -fno-threadsafe-statics")
set(CMAKE_ASM_FLAGS_INIT "${_CPU_FLAGS} -x assembler-with-cpp")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
