# =============================================================================
# Layer 3 可烧录固件构建规则（仅在 arm-cortex-m4f 交叉编译下启用）
# 架构约束：
#   1. 原厂 STM32G4 HAL / FreeRTOS / USBD 独立封装为第三方 OBJECT 库，单独降级告警；
#   2. 自研板级固件全部链接 Layer 3 库（low3_*_app / low3_control_algo / low3_board_config /
#      low3_bootloader）与 Layer 1/2 SDK（plat::* / sdk::*），实现 PC 与 MCU 双目标同源。
# 产出：
#   - low_finger_wave_id4.elf / .bin / .hex  (STM32G431, WAVE_DEFAULT_NODE_ID=4)
#   - low_finger_wave_id5.elf / .bin / .hex  (STM32G431, WAVE_DEFAULT_NODE_ID=5)
#   - low_finger_bend_id1.elf / .bin / .hex  (STM32G431, BEND_DEFAULT_NODE_ID=1)
#   - low_finger_bend_id2.elf / .bin / .hex  (STM32G431, BEND_DEFAULT_NODE_ID=2)
#   - low_finger_bend_id3.elf / .bin / .hex  (STM32G431, BEND_DEFAULT_NODE_ID=3)
#   - low_master.elf / .bin / .hex           (STM32G474, FreeRTOS + USB + FDCAN)
# =============================================================================

set(THIRDPARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty")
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

# 公共工具函数：为可执行 .elf 附加链接脚本、.bin/.hex 生成与体积统计
function(low3_configure_firmware_target TARGET_NAME LINKER_SCRIPT)
    set_target_properties(${TARGET_NAME} PROPERTIES
        SUFFIX ".elf"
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
endfunction()

# =============================================================================
# 1. low_finger_wave (STM32G431, ID4 / ID5)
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
    "${CMAKE_CURRENT_SOURCE_DIR}/app/wave/main.c"
)
target_compile_definitions(low_finger_wave_core PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(low_finger_wave_core PRIVATE ${WAVE_INCLUDE_DIRS})
target_link_libraries(low_finger_wave_core PRIVATE low3_control_algo plat::base)

foreach(WAVE_ID 4 5)
    set(TGT "low_finger_wave_id${WAVE_ID}")
    add_executable(${TGT}
        $<TARGET_OBJECTS:stm32g4_hal_wave>
        $<TARGET_OBJECTS:low_finger_wave_core>
        "${CMAKE_CURRENT_SOURCE_DIR}/config/wave_node_config.c"
    )
    target_compile_definitions(${TGT} PRIVATE
        USE_HAL_DRIVER
        STM32G431xx
        WAVE_DEFAULT_NODE_ID=${WAVE_ID}
    )
    target_include_directories(${TGT} PRIVATE ${WAVE_INCLUDE_DIRS})
    target_link_libraries(${TGT} PRIVATE
        low3_wave_app
        low3_board_config
        low3_bootloader
    )
    low3_configure_firmware_target(${TGT} "${CMAKE_CURRENT_SOURCE_DIR}/target/stm32g431.ld")
endforeach()

# =============================================================================
# 2. low_finger_bend (STM32G431, ID1 / ID2 / ID3)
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
    "${CMAKE_CURRENT_SOURCE_DIR}/app/bend/main.c"
)
target_compile_definitions(low_finger_bend_core PRIVATE USE_HAL_DRIVER STM32G431xx)
target_include_directories(low_finger_bend_core PRIVATE ${BEND_INCLUDE_DIRS})
target_link_libraries(low_finger_bend_core PRIVATE low3_control_algo plat::base)

foreach(BEND_ID 1 2 3)
    set(TGT "low_finger_bend_id${BEND_ID}")
    add_executable(${TGT}
        $<TARGET_OBJECTS:stm32g4_hal_bend>
        $<TARGET_OBJECTS:low_finger_bend_core>
        "${CMAKE_CURRENT_SOURCE_DIR}/config/bend_node_config.c"
    )
    target_compile_definitions(${TGT} PRIVATE
        USE_HAL_DRIVER
        STM32G431xx
        BEND_DEFAULT_NODE_ID=${BEND_ID}
    )
    target_include_directories(${TGT} PRIVATE ${BEND_INCLUDE_DIRS})
    target_link_libraries(${TGT} PRIVATE
        low3_bend_app
        low3_board_config
        low3_bootloader
    )
    low3_configure_firmware_target(${TGT} "${CMAKE_CURRENT_SOURCE_DIR}/target/stm32g431.ld")
endforeach()

# =============================================================================
# 3. low_master (STM32G474, FreeRTOS + USB CustomHID + FDCAN + Admittance)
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

add_executable(low_master
    $<TARGET_OBJECTS:stm32g4_vendor_master>
    # BSP & USB App/Target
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
    # Protocol & Fault & OTA Gateway
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/can_app.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/fault_error.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/ota_master_gw.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/protocol/master/protocol.c"
    # App & RTOS & Admittance
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/admittance.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/app_freertos.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/master/main.c"
)
target_compile_definitions(low_master PRIVATE USE_HAL_DRIVER STM32G474xx)
target_include_directories(low_master PRIVATE ${MASTER_INCLUDE_DIRS})
target_link_libraries(low_master PRIVATE
    low3_master_app
    low3_board_config
    low3_bootloader
)
low3_configure_firmware_target(low_master "${CMAKE_CURRENT_SOURCE_DIR}/target/stm32g474.ld")
