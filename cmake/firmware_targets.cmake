# =============================================================================
# Layer 3 可烧录固件构建规则（仅在 arm-debug / arm-release 交叉编译下启用）
# 架构约束：
#   1. 原厂 STM32G4 HAL / FreeRTOS / USBD 独立封装为第三方 OBJECT 库，单独降级告警；
#   2. 自研板级固件全部链接 Layer 3 库（low3_*_app / low3_control_algo / low3_board_config /
#      low3_bootloader）与 Layer 1/2 SDK（plat::* / sdk::*），实现 PC 与 MCU 双目标同源；
#   3. 同时产出 Bootloader、Standalone（0x08000000 直烧调试）与 OTA App（带 VECT_TAB_OFFSET
#      及自动 .ota 打包）三类固件产物。
# 产出（位于 build/<preset>/firmware/，OTA 包位于 firmware/ota/）：
#   - master_boot.elf / .bin / .hex                          (STM32G474, 0x08000000, 32KB)
#   - finger_boot.elf / .bin / .hex                          (STM32G431, 0x08000000, 16KB)
#   - low_master_standalone / low_master_ota_app             (STM32G474, FreeRTOS + USB + FDCAN)
#   - low_finger_bend_id{1,2,3}_standalone / _ota_app        (STM32G431, BEND_DEFAULT_NODE_ID=1..3)
#   - low_finger_wave_id{4,5}_standalone / _ota_app          (STM32G431, WAVE_DEFAULT_NODE_ID=4..5)
# =============================================================================

find_package(Python3 COMPONENTS Interpreter QUIET)

set(THIRDPARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty")
set(LDSCRIPTS_DIR  "${CMAKE_CURRENT_SOURCE_DIR}/target/ldscripts")
set(STM32_HAL_DIR  "${THIRDPARTY_DIR}/stm32g4/Drivers/STM32G4xx_HAL_Driver")
set(STM32_CMSIS_INCLUDES
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Device/ST/STM32G4xx/Include"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Include"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Core/Include"
)
set(STM32_HAL_INCLUDES
    "${STM32_HAL_DIR}/Inc"
    "${STM32_HAL_DIR}/Inc/Legacy"
)

# STM32G4 通用 HAL 源文件
set(STM32G4_HAL_COMMON_SRCS
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_rcc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_rcc_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash_ramfunc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_gpio.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_exti.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_dma.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_dma_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pwr.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pwr_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_cortex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_fdcan.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_tim.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_tim_ex.c"
)

# 仅对原厂第三方库降级编译告警（对齐 04_软件规范.docx）
set(VENDOR_SUPPRESS_WARNINGS -Wno-unused-parameter -Wno-missing-field-initializers -Wno-sign-compare)

# 公共工具函数：为可执行 .elf 附加链接脚本、.bin/.hex 生成、可选 .ota 打包与体积统计
function(low3_configure_firmware_target TARGET_NAME LINKER_SCRIPT)
    set(options)
    set(oneValueArgs OTA_HW_TYPE OTA_FW_VER)
    cmake_parse_arguments(FW "${options}" "${oneValueArgs}" "" ${ARGN})

    set_target_properties(${TARGET_NAME} PROPERTIES
        SUFFIX ".elf"
        LINK_DEPENDS "${LINKER_SCRIPT}"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/firmware"
    )
    target_link_options(${TARGET_NAME} PRIVATE
        "-T${LINKER_SCRIPT}"
        "-Wl,--gc-sections"
        "-Wl,-Map=${CMAKE_BINARY_DIR}/firmware/${TARGET_NAME}.map"
        "--specs=nano.specs"
        "--specs=nosys.specs"
    )
    target_link_libraries(${TARGET_NAME} PRIVATE m)

    add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}> "${CMAKE_BINARY_DIR}/firmware/${TARGET_NAME}.bin"
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${TARGET_NAME}> "${CMAKE_BINARY_DIR}/firmware/${TARGET_NAME}.hex"
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}>
        COMMENT "[FIRMWARE] Generating ${TARGET_NAME}.bin & ${TARGET_NAME}.hex"
    )

    if(FW_OTA_HW_TYPE AND Python3_FOUND)
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
            COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_ota.py"
                    --bin "${CMAKE_BINARY_DIR}/firmware/${TARGET_NAME}.bin"
                    --out "${CMAKE_BINARY_DIR}/firmware/ota/${TARGET_NAME}.ota"
                    --hw-type "${FW_OTA_HW_TYPE}"
                    --fw-ver "${FW_OTA_FW_VER}"
            COMMENT "[OTA] Packing ${TARGET_NAME}.ota (${FW_OTA_HW_TYPE} v${FW_OTA_FW_VER})"
        )
    endif()
endfunction()

# =============================================================================
# 1. low_finger_wave (STM32G431, ID4 / ID5: Standalone + OTA App)
# =============================================================================
set(WAVE_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/app/wave"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/wave"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol"
    "${CMAKE_CURRENT_SOURCE_DIR}/config"
    "${THIRDPARTY_DIR}/tinyekf"
    ${STM32_HAL_INCLUDES}
    ${STM32_CMSIS_INCLUDES}
)

add_library(stm32g4_hal_wave OBJECT
    ${STM32G4_HAL_COMMON_SRCS}
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_adc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_adc_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_ll_adc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_spi.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_spi_ex.c"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g431xx.s"
)
target_compile_definitions(stm32g4_hal_wave PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(stm32g4_hal_wave PRIVATE ${WAVE_INCLUDE_DIRS})
target_compile_options(stm32g4_hal_wave PRIVATE ${VENDOR_SUPPRESS_WARNINGS})

add_library(low_finger_wave_core OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common/ota_flash.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/adc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/dma.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/fdcan.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/gpio.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/hall.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/motor.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/spi.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/stm32g4xx_hal_msp.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/stm32g4xx_it.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/system_stm32g4xx.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/temperature.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/tim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/wave/can_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/wave/PID.c"
)
target_compile_definitions(low_finger_wave_core PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(low_finger_wave_core PRIVATE ${WAVE_INCLUDE_DIRS})
target_link_libraries(low_finger_wave_core PRIVATE low3_control_algo plat::base)

foreach(WAVE_ID 4 5)
    # 1a. Standalone (0x08000000 直烧调试)
    set(TGT_SA "low_finger_wave_id${WAVE_ID}_standalone")
    add_executable(${TGT_SA}
        $<TARGET_OBJECTS:stm32g4_hal_wave>
        $<TARGET_OBJECTS:low_finger_wave_core>
        "${CMAKE_CURRENT_SOURCE_DIR}/app/wave/main.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/wave_node_config.c"
    )
    target_compile_definitions(${TGT_SA} PRIVATE
        USE_HAL_DRIVER
        STM32G431xx
        WAVE_DEFAULT_NODE_ID=${WAVE_ID}
    )
    target_include_directories(${TGT_SA} PRIVATE ${WAVE_INCLUDE_DIRS})
    target_link_libraries(${TGT_SA} PRIVATE
        low3_wave_app
        low3_board_config
        low3_bootloader
    )
    low3_configure_firmware_target(${TGT_SA} "${LDSCRIPTS_DIR}/stm32g431_standalone.ld")

    # 1b. OTA App (0x08004000 偏移 + 自动打包 .ota)
    set(TGT_OTA "low_finger_wave_id${WAVE_ID}_ota_app")
    add_executable(${TGT_OTA}
        $<TARGET_OBJECTS:stm32g4_hal_wave>
        $<TARGET_OBJECTS:low_finger_wave_core>
        "${CMAKE_CURRENT_SOURCE_DIR}/app/wave/main.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/wave_node_config.c"
    )
    target_compile_definitions(${TGT_OTA} PRIVATE
        USE_HAL_DRIVER
        STM32G431xx
        WAVE_DEFAULT_NODE_ID=${WAVE_ID}
        VECT_TAB_OFFSET=0x4000U
    )
    target_include_directories(${TGT_OTA} PRIVATE ${WAVE_INCLUDE_DIRS})
    target_link_libraries(${TGT_OTA} PRIVATE
        low3_wave_app
        low3_board_config
        low3_bootloader
    )
    low3_configure_firmware_target(${TGT_OTA}
        "${LDSCRIPTS_DIR}/stm32g431_ota_app.ld"
        OTA_HW_TYPE wave
        OTA_FW_VER ${PROJECT_VERSION}
    )
endforeach()

# =============================================================================
# 2. low_finger_bend (STM32G431, ID1 / ID2 / ID3: Standalone + OTA App)
# =============================================================================
set(BEND_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/app/bend"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/bend"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol"
    "${CMAKE_CURRENT_SOURCE_DIR}/config"
    "${THIRDPARTY_DIR}/tinyekf"
    ${STM32_HAL_INCLUDES}
    ${STM32_CMSIS_INCLUDES}
)

add_library(stm32g4_hal_bend OBJECT
    ${STM32G4_HAL_COMMON_SRCS}
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_adc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_adc_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_ll_adc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_dac.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_dac_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_opamp.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_opamp_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_spi.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_spi_ex.c"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g431xx.s"
)
target_compile_definitions(stm32g4_hal_bend PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(stm32g4_hal_bend PRIVATE ${BEND_INCLUDE_DIRS})
target_compile_options(stm32g4_hal_bend PRIVATE ${VENDOR_SUPPRESS_WARNINGS})

add_library(low_finger_bend_core OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common/ota_flash.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/adc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/dac.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/dma.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/fdcan.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/gpio.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/kth7823.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/opamp.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/spi.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/stm32g4xx_hal_msp.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/stm32g4xx_it.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/strains.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/system_stm32g4xx.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/temperature.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/tim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/TMC6460.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/bend/Src/tmc_contrl.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/bend/can_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/bend/PID.c"
)
target_compile_definitions(low_finger_bend_core PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(low_finger_bend_core PRIVATE ${BEND_INCLUDE_DIRS})
target_link_libraries(low_finger_bend_core PRIVATE low3_control_algo plat::base)

foreach(BEND_ID 1 2 3)
    # 2a. Standalone (0x08000000 直烧调试)
    set(TGT_SA "low_finger_bend_id${BEND_ID}_standalone")
    add_executable(${TGT_SA}
        $<TARGET_OBJECTS:stm32g4_hal_bend>
        $<TARGET_OBJECTS:low_finger_bend_core>
        "${CMAKE_CURRENT_SOURCE_DIR}/app/bend/main.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/bend_node_config.c"
    )
    target_compile_definitions(${TGT_SA} PRIVATE
        USE_HAL_DRIVER
        STM32G431xx
        BEND_DEFAULT_NODE_ID=${BEND_ID}
    )
    target_include_directories(${TGT_SA} PRIVATE ${BEND_INCLUDE_DIRS})
    target_link_libraries(${TGT_SA} PRIVATE
        low3_bend_app
        low3_board_config
        low3_bootloader
    )
    low3_configure_firmware_target(${TGT_SA} "${LDSCRIPTS_DIR}/stm32g431_standalone.ld")

    # 2b. OTA App (0x08004000 偏移 + 自动打包 .ota)
    set(TGT_OTA "low_finger_bend_id${BEND_ID}_ota_app")
    add_executable(${TGT_OTA}
        $<TARGET_OBJECTS:stm32g4_hal_bend>
        $<TARGET_OBJECTS:low_finger_bend_core>
        "${CMAKE_CURRENT_SOURCE_DIR}/app/bend/main.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/bend_node_config.c"
    )
    target_compile_definitions(${TGT_OTA} PRIVATE
        USE_HAL_DRIVER
        STM32G431xx
        BEND_DEFAULT_NODE_ID=${BEND_ID}
        VECT_TAB_OFFSET=0x4000U
    )
    target_include_directories(${TGT_OTA} PRIVATE ${BEND_INCLUDE_DIRS})
    target_link_libraries(${TGT_OTA} PRIVATE
        low3_bend_app
        low3_board_config
        low3_bootloader
    )
    low3_configure_firmware_target(${TGT_OTA}
        "${LDSCRIPTS_DIR}/stm32g431_ota_app.ld"
        OTA_HW_TYPE bend
        OTA_FW_VER ${PROJECT_VERSION}
    )
endforeach()

# =============================================================================
# 3. low_master (STM32G474, FreeRTOS + USB CustomHID + FDCAN: Standalone + OTA App)
# =============================================================================
set(FREERTOS_SRC_DIR "${THIRDPARTY_DIR}/freertos/Source")
set(USBD_DIR         "${THIRDPARTY_DIR}/stm32_usb_device")

set(MASTER_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/USB_Device/App"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/USB_Device/Target"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol"
    "${CMAKE_CURRENT_SOURCE_DIR}/config"
    "${FREERTOS_SRC_DIR}/include"
    "${FREERTOS_SRC_DIR}/CMSIS_RTOS_V2"
    "${FREERTOS_SRC_DIR}/portable/GCC/ARM_CM4F"
    "${USBD_DIR}/Core/Inc"
    "${USBD_DIR}/Class/CustomHID/Inc"
    ${STM32_HAL_INCLUDES}
    ${STM32_CMSIS_INCLUDES}
)

add_library(stm32g4_vendor_master OBJECT
    ${STM32G4_HAL_COMMON_SRCS}
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pcd.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pcd_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_ll_usb.c"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g474xx.s"
    # FreeRTOS V10.3.1 (GCC ARM_CM4F)
    "${FREERTOS_SRC_DIR}/croutine.c"
    "${FREERTOS_SRC_DIR}/event_groups.c"
    "${FREERTOS_SRC_DIR}/list.c"
    "${FREERTOS_SRC_DIR}/queue.c"
    "${FREERTOS_SRC_DIR}/stream_buffer.c"
    "${FREERTOS_SRC_DIR}/tasks.c"
    "${FREERTOS_SRC_DIR}/timers.c"
    "${FREERTOS_SRC_DIR}/CMSIS_RTOS_V2/cmsis_os2.c"
    "${FREERTOS_SRC_DIR}/portable/MemMang/heap_4.c"
    "${FREERTOS_SRC_DIR}/portable/GCC/ARM_CM4F/port.c"
    # STM32 USB Device Library (CustomHID)
    "${USBD_DIR}/Core/Src/usbd_core.c"
    "${USBD_DIR}/Core/Src/usbd_ctlreq.c"
    "${USBD_DIR}/Core/Src/usbd_ioreq.c"
    "${USBD_DIR}/Class/CustomHID/Src/usbd_customhid.c"
)
target_compile_definitions(stm32g4_vendor_master PRIVATE USE_HAL_DRIVER STM32G474xx)
target_include_directories(stm32g4_vendor_master PRIVATE ${MASTER_INCLUDE_DIRS})
target_compile_options(stm32g4_vendor_master PRIVATE ${VENDOR_SUPPRESS_WARNINGS})

add_library(low_master_core OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common/ota_flash.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/fdcan.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/flash_storage.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/gpio.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/pump_fan.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/RGB.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/sensor_conversion.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/stm32g4xx_hal_msp.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/stm32g4xx_hal_timebase_tim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/stm32g4xx_it.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/system_stm32g4xx.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/tim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/USB_Device/Target/usbd_conf.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/USB_Device/App/usb_device.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/USB_Device/App/usbd_desc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/USB_Device/App/usbd_custom_hid_if.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/can_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/fault_error.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/ota_master_gw.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/protocol.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/admittance.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/app_freertos.c"
)
target_compile_definitions(low_master_core PRIVATE USE_HAL_DRIVER STM32G474xx)
target_include_directories(low_master_core PRIVATE ${MASTER_INCLUDE_DIRS})
target_link_libraries(low_master_core PRIVATE low3_master_app low3_board_config low3_bootloader)

# 3a. Master Standalone (0x08000000 直烧调试)
add_executable(low_master_standalone
    $<TARGET_OBJECTS:stm32g4_vendor_master>
    $<TARGET_OBJECTS:low_master_core>
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/main.c"
)
target_compile_definitions(low_master_standalone PRIVATE USE_HAL_DRIVER STM32G474xx)
target_include_directories(low_master_standalone PRIVATE ${MASTER_INCLUDE_DIRS})
target_link_libraries(low_master_standalone PRIVATE
    low3_master_app
    low3_board_config
    low3_bootloader
)
low3_configure_firmware_target(low_master_standalone "${LDSCRIPTS_DIR}/stm32g474_standalone.ld")

# 3b. Master OTA App (0x08008000 偏移 + 自动打包 .ota)
add_executable(low_master_ota_app
    $<TARGET_OBJECTS:stm32g4_vendor_master>
    $<TARGET_OBJECTS:low_master_core>
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/main.c"
)
target_compile_definitions(low_master_ota_app PRIVATE
    USE_HAL_DRIVER
    STM32G474xx
    VECT_TAB_OFFSET=0x8000U
)
target_include_directories(low_master_ota_app PRIVATE ${MASTER_INCLUDE_DIRS})
target_link_libraries(low_master_ota_app PRIVATE
    low3_master_app
    low3_board_config
    low3_bootloader
)
low3_configure_firmware_target(low_master_ota_app
    "${LDSCRIPTS_DIR}/stm32g474_ota_app.ld"
    OTA_HW_TYPE master
    OTA_FW_VER ${PROJECT_VERSION}
)

# =============================================================================
# 4. Bootloader 可执行固件（Master G474 32KB + Finger G431 16KB）
# =============================================================================
add_executable(master_boot
    "${CMAKE_CURRENT_SOURCE_DIR}/bootloader/master_boot_main.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common/ota_flash.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Src/system_stm32g4xx.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_cortex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash_ramfunc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_rcc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_rcc_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pwr.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pwr_ex.c"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g474xx.s"
)
target_compile_definitions(master_boot PRIVATE USE_HAL_DRIVER STM32G474xx)
target_include_directories(master_boot PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/bootloader"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/master/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol"
    ${STM32_HAL_INCLUDES}
    ${STM32_CMSIS_INCLUDES}
)
target_compile_options(master_boot PRIVATE ${VENDOR_SUPPRESS_WARNINGS})
target_link_libraries(master_boot PRIVATE low3_bootloader plat::base)
low3_configure_firmware_target(master_boot "${LDSCRIPTS_DIR}/stm32g474_boot.ld")

add_executable(finger_boot
    "${CMAKE_CURRENT_SOURCE_DIR}/bootloader/finger_boot_main.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common/ota_flash.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Src/system_stm32g4xx.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_cortex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_flash_ramfunc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_rcc.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_rcc_ex.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pwr.c"
    "${STM32_HAL_DIR}/Src/stm32g4xx_hal_pwr_ex.c"
    "${THIRDPARTY_DIR}/stm32g4/Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g431xx.s"
)
target_compile_definitions(finger_boot PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(finger_boot PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/bootloader"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/wave/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/bsp/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol"
    ${STM32_HAL_INCLUDES}
    ${STM32_CMSIS_INCLUDES}
)
target_compile_options(finger_boot PRIVATE ${VENDOR_SUPPRESS_WARNINGS})
target_link_libraries(finger_boot PRIVATE plat::base)
low3_configure_firmware_target(finger_boot "${LDSCRIPTS_DIR}/stm32g431_boot.ld")
