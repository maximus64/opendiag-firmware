include(${CMAKE_CURRENT_LIST_DIR}/firmware.cmake)

idf_component_register(SRCS main.c
                            transport/usb_cdc.c
                            transport/ble_uart.c
                            transport/comm_iface.c
                            vif/vif.c
                            vif/vif_ctrl.c
                            frontend/isotp.c
                            frontend/elm327/elm327_at.c
                            frontend/elm327/elm327_can_signal.c
                            frontend/elm327/elm327_pp.c
                            frontend/slcan/slcan.c
                            frontend/j2534/j2534.c
                            frontend/j2534/j2534_rx.c
                            frontend/j2534/j2534_scheduler.c
                            frontend/j2534/j2534_wire.c
                            frontend/j2534/j2534.pb.c
                            bus/bus.c
                            bus/bus_tx.c
                            bus/bus_tx_worker.c
                            bus/can/can_bus.c
                            bus/can/can_load.c
                            bus/kline/kline.c
                            bus/kline/kline_codec.c
                            bus/j1850/j1850_common.c
                            bus/j1850/j1850_lifecycle.c
                            bus/j1850/j1850_pwm.c
                            bus/j1850/j1850_pwm_codec.c
                            bus/j1850/j1850_vpw.c
                            bus/j1850/j1850_vpw_codec.c
                            hw/board.c
                            hw/button.c
                            hw/ws2812_led.c
                            shell/shell.c
                            util/utility.c
                            util/timer.c
                       PRIV_REQUIRES
                            nanopb
                            esp_hal_usb
                            spi_flash
                            bt
                            nvs_flash
                            esp_adc
                            esp_ringbuf
                            esp_app_format
                            esp_driver_ledc
                            esp_driver_gpio
                            esp_driver_mcpwm
                            esp_driver_uart
                            esp_driver_rmt
                            esp_driver_gptimer
                            esp_driver_twai
                       REQUIRES driver freertos
                       INCLUDE_DIRS ""
                       PRIV_INCLUDE_DIRS ${OPENDIAG_FW_DIRS})

# Board pin map. Each board has a directory under boards/ holding its own
# pinout.h. Select one with idf.py -DOPENDIAG_BOARD=<name>. The default is the
# OpenDIAG hardware v1 board, so an unchanged build is the same image.
set(OPENDIAG_BOARD "opendiag" CACHE STRING "Board pin map to build for")
set(OPENDIAG_BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../boards/${OPENDIAG_BOARD}")
if(NOT EXISTS "${OPENDIAG_BOARD_DIR}/pinout.h")
    message(FATAL_ERROR "Unknown board '${OPENDIAG_BOARD}': no boards/${OPENDIAG_BOARD}/pinout.h")
endif()
target_include_directories(${COMPONENT_LIB} PRIVATE "${OPENDIAG_BOARD_DIR}")
