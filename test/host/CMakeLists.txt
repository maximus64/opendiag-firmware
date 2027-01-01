# Host unit tests for the OpenDiag firmware.
#
# Standalone project: it does not use ESP-IDF and is not reachable from the
# top level CMakeLists.txt. From the repository root:
#
#   cmake -S test/host -B test/host/build
#   cmake --build test/host/build
#   ctest --test-dir test/host/build --output-on-failure
#
# The firmware sources are compiled from main/ directly. stubs/ shadows the
# ESP-IDF headers on the include path, which is the only seam: nothing in
# main/ is conditionally compiled for the host.

cmake_minimum_required(VERSION 3.16)
project(opendiag_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

set(FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../main)
# The firmware's own directory list, so a header moved in main/ is found here
# exactly as the ESP-IDF build finds it.
include(${FW_DIR}/firmware.cmake)
list(TRANSFORM OPENDIAG_FW_DIRS PREPEND "${FW_DIR}/" OUTPUT_VARIABLE FW_INCLUDE_DIRS)

# Board pin map, the same selection as the firmware build:
# -DOPENDIAG_BOARD=<name>. The default is the OpenDIAG hardware v1 board.
set(OPENDIAG_BOARD "opendiag" CACHE STRING "Board pin map for the host build")
set(BOARD_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../boards/${OPENDIAG_BOARD})
if(NOT EXISTS "${BOARD_DIR}/pinout.h")
    message(FATAL_ERROR "Unknown board '${OPENDIAG_BOARD}': no boards/${OPENDIAG_BOARD}/pinout.h")
endif()

option(COVERAGE "Instrument the firmware sources for coverage reporting" OFF)

# Pin 9 low side switching needs a board rework, so the firmware leaves it out
# by default and the tests follow suit. Configure with -DHW_LS_OBD_9=ON to
# exercise a reworked board instead.
option(HW_LS_OBD_9 "Build with OBD-II pin 9 low side switching enabled" OFF)
if(HW_LS_OBD_9)
    add_compile_definitions(OPENDIAG_HW_LS_OBD_9=1)
endif()

add_compile_options(
    -g
    -O0
    -Wall
    -Wextra
    -Wno-unused-parameter
    -fno-omit-frame-pointer
)

# The stub directory has to come first so that "freertos/FreeRTOS.h" and
# friends resolve here rather than in a real IDF checkout.
include_directories(BEFORE
    ${CMAKE_CURRENT_SOURCE_DIR}/stubs
    ${CMAKE_CURRENT_SOURCE_DIR}/framework
    ${CMAKE_CURRENT_SOURCE_DIR}/fakes
    ${BOARD_DIR}
    ${FW_INCLUDE_DIRS}
)

# ------------------------------------------------------------------ #
# Support libraries
# ------------------------------------------------------------------ #

add_library(td_framework STATIC
    framework/td_test.c
    stubs/idf_stub.c
)

add_library(bus_tx_control STATIC ${FW_DIR}/bus/bus_tx.c)
# Bus events notify a task through the RTOS stubs.
target_link_libraries(bus_tx_control PUBLIC td_framework)

add_library(td_fakes STATIC
    fakes/fake_ble_uart.c
    fakes/fake_board.c
    fakes/fake_bus.c
    fakes/fake_bus_tx_worker.c
    fakes/fake_can_bus.c
    fakes/fake_gpio.c
    fakes/fake_led.c
    fakes/fake_port.c
)
target_link_libraries(td_fakes PUBLIC td_framework bus_tx_control)
set_target_properties(td_framework td_fakes bus_tx_control
    PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ------------------------------------------------------------------ #
# Suites
#
# Each suite names the firmware sources it links. A suite that pulls a
# firmware .c into its own translation unit to reach that file's statics must
# NOT list it here as well, or the symbols land twice:
#
#   the ELM327 suites include elm327_at.c   -> they link comm_iface.c and vif.c
#   test_comm_iface includes comm_iface.c   -> it links neither
# ------------------------------------------------------------------ #

set(ELM327_FW
    ${FW_DIR}/frontend/isotp.c
    ${FW_DIR}/frontend/elm327/elm327_can_signal.c
    ${FW_DIR}/frontend/elm327/elm327_pp.c
    ${FW_DIR}/transport/comm_iface.c
    ${FW_DIR}/bus/kline/kline_codec.c
    ${FW_DIR}/bus/bus.c
    ${FW_DIR}/util/timer.c
    ${FW_DIR}/util/utility.c
    ${FW_DIR}/vif/vif.c
    fakes/fake_nvs.c
)

set(SUITES
    test_isotp
    test_bus_params
    test_elm327_at
    test_elm327_can
    test_elm327_bytebus
    test_elm327_search
    test_elm327_canguard
    test_elm327_extaddr
    test_elm327_fc
    test_elm327_can_signal
    test_comm_iface
    test_vif
    test_vif_link
    test_vif_ctrl
    test_slcan
    test_j2534
    test_j2534_rx
    test_j2534_scheduler
    test_bus_tx_worker
    test_button
    test_can_driver
    test_kline_driver
    test_j1850_lifecycle
    test_j1850_pwm_codec
    test_j1850_vpw_codec
    test_kline_codec
    test_kline_codec_cov
    test_can_load
    test_kline_init_cov
    test_kline_api_cov
    test_utility_cov
    test_comm_iface_cov
    test_button_cov
    test_slcan_cov
    test_vif_cov
    test_bus_tx_worker_cov
    test_j2534_cfg_cov
    test_j2534_misc_cov
    test_j2534_wire_cov
    test_can_driver_cov
)

set(test_elm327_at_FW      ${ELM327_FW})
set(test_bus_tx_worker_FW driver_stubs/driver_rtos.c)
set(test_j2534_rx_FW         ${FW_DIR}/frontend/j2534/j2534_rx.c)
set(test_j2534_scheduler_FW ${FW_DIR}/frontend/j2534/j2534_scheduler.c)
set(test_isotp_FW          ${FW_DIR}/frontend/isotp.c)
set(test_bus_params_FW    ${FW_DIR}/bus/bus.c)
set(test_elm327_can_FW     ${ELM327_FW})
set(test_elm327_bytebus_FW ${ELM327_FW})
set(test_elm327_search_FW  ${ELM327_FW})
set(test_elm327_canguard_FW ${ELM327_FW})
set(test_elm327_extaddr_FW ${ELM327_FW})
set(test_elm327_fc_FW ${ELM327_FW})
set(test_elm327_can_signal_FW ${FW_DIR}/frontend/elm327/elm327_can_signal.c)
set(test_comm_iface_FW     "")
set(test_button_FW         "")
set(test_ble_pair_policy_FW "")
set(test_vif_FW
    ${FW_DIR}/transport/comm_iface.c
    ${FW_DIR}/bus/kline/kline_codec.c
    ${FW_DIR}/bus/bus.c
    ${FW_DIR}/vif/vif.c
)
set(test_vif_ctrl_FW
    ${FW_DIR}/transport/comm_iface.c
    ${FW_DIR}/bus/kline/kline_codec.c
    ${FW_DIR}/bus/bus.c
    ${FW_DIR}/vif/vif.c
    ${FW_DIR}/vif/vif_ctrl.c
)
set(test_vif_link_FW
    ${FW_DIR}/transport/comm_iface.c
    ${FW_DIR}/bus/kline/kline_codec.c
    ${FW_DIR}/bus/bus.c
)
set(test_can_driver_FW ${FW_DIR}/bus/can/can_bus.c driver_stubs/driver_rtos.c)
set(test_kline_driver_FW ${FW_DIR}/bus/kline/kline_codec.c ${FW_DIR}/bus/bus.c
    ${FW_DIR}/util/utility.c driver_stubs/driver_rtos.c)
set(test_j1850_lifecycle_FW ${FW_DIR}/bus/j1850/j1850_lifecycle.c)
set(test_j1850_pwm_codec_FW ${FW_DIR}/bus/j1850/j1850_pwm_codec.c
    ${FW_DIR}/bus/j1850/j1850_common.c)
set(test_j1850_vpw_codec_FW ${FW_DIR}/bus/j1850/j1850_vpw_codec.c
    ${FW_DIR}/bus/j1850/j1850_common.c)
set(test_kline_codec_FW     ${FW_DIR}/bus/kline/kline_codec.c
    ${FW_DIR}/bus/bus.c)
set(test_can_load_FW       ${FW_DIR}/bus/can/can_load.c)
set(test_slcan_FW
    ${FW_DIR}/transport/comm_iface.c
    ${FW_DIR}/bus/kline/kline_codec.c
    ${FW_DIR}/bus/bus.c
    ${FW_DIR}/frontend/slcan/slcan.c
    ${FW_DIR}/util/utility.c
    ${FW_DIR}/vif/vif.c
)
set(NANOPB_DIR ${FW_DIR}/../components/nanopb/upstream)
if(NOT EXISTS "${NANOPB_DIR}/pb.h")
    message(FATAL_ERROR "Nanopb submodule missing. Run: git submodule update --init --recursive")
endif()
include_directories(${NANOPB_DIR})
set(test_j2534_FW ${test_slcan_FW}
    ${FW_DIR}/frontend/j2534/j2534.c
    ${FW_DIR}/frontend/j2534/j2534_rx.c
    ${FW_DIR}/frontend/j2534/j2534_scheduler.c
    ${FW_DIR}/frontend/j2534/j2534_wire.c
    ${FW_DIR}/frontend/j2534/j2534.pb.c
    ${FW_DIR}/frontend/isotp.c
    ${NANOPB_DIR}/pb_common.c ${NANOPB_DIR}/pb_encode.c ${NANOPB_DIR}/pb_decode.c)

# Coverage suites (test_*_cov): same source lists as the stock suite each one
# targets. A suite that #includes a firmware .c takes it from the list only if
# that file is not included, see the note above SUITES.
set(test_kline_codec_cov_FW   ${test_kline_codec_FW})
set(test_kline_init_cov_FW    ${test_kline_driver_FW})
set(test_kline_api_cov_FW     ${test_kline_driver_FW})
set(test_utility_cov_FW       "")
set(test_comm_iface_cov_FW    "")
set(test_button_cov_FW        "")
set(test_slcan_cov_FW         ${test_slcan_FW})
set(test_vif_cov_FW           ${test_vif_FW})
set(test_bus_tx_worker_cov_FW driver_stubs/driver_rtos.c)
set(test_j2534_cfg_cov_FW     ${test_j2534_FW})
set(test_j2534_misc_cov_FW    ${test_j2534_FW})
set(test_j2534_wire_cov_FW    ${test_j2534_FW})
set(test_can_driver_cov_FW    ${test_can_driver_FW})

# Public-API contracts load the real firmware core behind a loopback wire peer.
add_library(j2534_contract_firmware SHARED EXCLUDE_FROM_ALL
    fakes/j2534_contract_firmware.c ${test_j2534_FW})
target_link_libraries(j2534_contract_firmware PRIVATE td_fakes td_framework)
if(APPLE)
    target_link_options(j2534_contract_firmware PRIVATE -Wl,-undefined,error)
else()
    target_link_options(j2534_contract_firmware PRIVATE -Wl,--no-undefined)
endif()

if(COVERAGE)
    if(CMAKE_C_COMPILER_ID MATCHES "Clang")
        set(COV_FLAGS -fprofile-instr-generate -fcoverage-mapping)
    else()
        set(COV_FLAGS --coverage)
    endif()
endif()

foreach(suite ${SUITES})
    add_executable(${suite} suites/${suite}.c ${${suite}_FW})
    target_link_libraries(${suite} PRIVATE td_fakes td_framework)
    if(suite STREQUAL "test_can_driver" OR suite STREQUAL "test_kline_driver"
       OR suite STREQUAL "test_bus_tx_worker"
       OR suite STREQUAL "test_kline_init_cov" OR suite STREQUAL "test_kline_api_cov"
       OR suite STREQUAL "test_bus_tx_worker_cov" OR suite STREQUAL "test_can_driver_cov")
        target_include_directories(${suite} BEFORE PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/driver_stubs)
    endif()

    if(COVERAGE)
        # Only the suite objects are instrumented, and those are the ones
        # holding the firmware sources. Measuring the fakes and the framework
        # would just dilute the number.
        target_compile_options(${suite} PRIVATE ${COV_FLAGS})
        target_link_options(${suite} PRIVATE ${COV_FLAGS})
    endif()

    add_test(NAME ${suite} COMMAND ${suite})

    # Each binary writes its own profile, merged by coverage.sh.
    set_tests_properties(${suite} PROPERTIES
        ENVIRONMENT "LLVM_PROFILE_FILE=${CMAKE_BINARY_DIR}/${suite}.profraw")
endforeach()

# ------------------------------------------------------------------ #
# make coverage
# ------------------------------------------------------------------ #

add_custom_target(coverage
    COMMAND ${CMAKE_COMMAND} -E env
            COV_COMPILER=${CMAKE_C_COMPILER_ID}
            BUILD_DIR=${CMAKE_BINARY_DIR}
            SRC_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            FW_DIR=${FW_DIR}
            SUITE_LIST="${SUITES}"
            ${CMAKE_CURRENT_SOURCE_DIR}/coverage.sh
    DEPENDS ${SUITES}
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Running the suites and reporting firmware coverage"
    USES_TERMINAL
)
