cmake_minimum_required(VERSION 3.23)

project(low3_dexterous_hand VERSION 0.1.0 LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 引入 Layer 1 + Layer 2 公共底座（关闭 SDK 自带宿主机单测，避免污染板卡构建）
set(SDK_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SDK_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory(modules/sdk)

# Layer 3 自研模块严格告警与 C++ 安全子集裁剪（对齐 04_软件规范.docx）
add_library(low3_internal_warnings INTERFACE)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(low3_internal_warnings INTERFACE
        -Wall
        -Wextra
        -Werror
        -Wvla
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
        $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
    )
endif()

# 板卡级通用接口头文件（config / bsp / protocol）
add_library(low3_config INTERFACE)
target_include_directories(low3_config
    INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/config
        ${CMAKE_CURRENT_SOURCE_DIR}/bsp
        ${CMAKE_CURRENT_SOURCE_DIR}/protocol
)

# -----------------------------------------------------------------------------
# Layer 3 共享纯 C11 控制算法库（PID + 五次 S 曲线，PC 单测与 MCU 固件共用同一份源码）
# -----------------------------------------------------------------------------
add_library(low3_control_algo STATIC
    app/common/pid_controller.c
    app/common/quintic_scurve.c
)
target_include_directories(low3_control_algo
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/app/common
)
target_link_libraries(low3_control_algo
    PUBLIC
        plat::base
    PRIVATE
        low3_internal_warnings
)

# -----------------------------------------------------------------------------
# Layer 3 板级配置默认表与双扇区 Flash 持久化（复用 plat::storage）
# -----------------------------------------------------------------------------
add_library(low3_board_config STATIC
    config/board_defaults.c
    config/board_config_store.c
)
target_link_libraries(low3_board_config
    PUBLIC
        low3_config
        plat::storage
        plat::base
    PRIVATE
        low3_internal_warnings
)

# -----------------------------------------------------------------------------
# Layer 3 业务装配库：low_finger_wave（装配 sdk::encoder / sdk::motor / sdk::temperature）
# -----------------------------------------------------------------------------
add_library(low3_wave_app STATIC
    app/wave/wave_app.cpp
    app/wave/wave_app_bridge.cpp
)
target_include_directories(low3_wave_app
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/app/wave
)
target_link_libraries(low3_wave_app
    PUBLIC
        low3_config
        low3_board_config
        low3_control_algo
        sdk::encoder
        sdk::motor
        sdk::temperature
        plat::base
    PRIVATE
        low3_internal_warnings
)

# Layer 3 业务装配库：low_finger_bend（装配 sdk::encoder / sdk::temperature / 五次 S 曲线）
add_library(low3_bend_app STATIC
    app/bend/bend_app.cpp
    app/bend/bend_app_bridge.cpp
)
target_include_directories(low3_bend_app
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/app/bend
)
target_link_libraries(low3_bend_app
    PUBLIC
        low3_config
        low3_board_config
        low3_control_algo
        sdk::encoder
        sdk::temperature
        plat::base
    PRIVATE
        low3_internal_warnings
)

# Layer 3 业务装配库：low_master（装配 sdk::periph / plat::sync / 3 路导纳控制）
add_library(low3_master_app STATIC
    app/master/master_app.cpp
    app/master/master_app_bridge.cpp
)
target_include_directories(low3_master_app
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/app/master
)
target_link_libraries(low3_master_app
    PUBLIC
        low3_config
        sdk::periph
        plat::sync
        plat::base
    PRIVATE
        low3_internal_warnings
)

# Layer 3 Bootloader / OTA 试运行适配库（纯 C11，复用 sdk::boot_record）
add_library(low3_bootloader STATIC
    bootloader/boot_ota.c
)
target_include_directories(low3_bootloader
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/bootloader
)
target_link_libraries(low3_bootloader
    PUBLIC
        sdk::boot_record
        plat::base
    PRIVATE
        low3_internal_warnings
)

# -----------------------------------------------------------------------------
# PC 宿主机单元测试（仅非交叉编译时启用，复用 modules/sdk 自带离线 GoogleTest）
# -----------------------------------------------------------------------------
if(NOT CMAKE_CROSSCOMPILING)
    include(CTest)
    enable_testing()
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    add_subdirectory(modules/sdk/third_party/googletest)
    include(GoogleTest)

    add_executable(test_low3_apps
        tests/test_wave_app.cpp
        tests/test_bend_app.cpp
        tests/test_master_app.cpp
        tests/test_board_config_store.cpp
        tests/test_boot_ota.cpp
    )
    target_link_libraries(test_low3_apps
        PRIVATE
            low3_wave_app
            low3_bend_app
            low3_master_app
            low3_board_config
            low3_bootloader
            GTest::gtest_main
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_low3_apps PRIVATE -Wall -Wextra -Werror)
    endif()
    gtest_discover_tests(test_low3_apps TEST_PREFIX "low3.")
endif()

# -----------------------------------------------------------------------------
# STM32G4 交叉编译可烧录固件（.elf / .bin / .hex）
# -----------------------------------------------------------------------------
if(CMAKE_CROSSCOMPILING)
    include(cmake/firmware_targets.cmake)
endif()

message(STATUS "[low_3] Layer 3 CMake ready: wave + bend + master + bootloader + modules/sdk")
