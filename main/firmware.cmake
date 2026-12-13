# Firmware source directories, relative to main/. Read by main/CMakeLists.txt
# (the ESP-IDF build) and test/host/CMakeLists.txt (the host tests) so the two
# builds cannot disagree about where a header lives.
#
# Includes are flat ("can_bus.h", not "bus/can/can_bus.h"): every directory
# here is on the include path, so a header's basename must be unique across
# main/. That is also what lets a host suite #include a firmware .c by name.
set(OPENDIAG_FW_DIRS
    .
    transport
    vif
    frontend
    frontend/elm327
    frontend/slcan
    frontend/j2534
    bus
    bus/can
    bus/kline
    bus/j1850
    hw
    shell
    util
)
