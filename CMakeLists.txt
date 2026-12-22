cmake_minimum_required(VERSION 3.20)
project(ALTAY_Turret_FCS_APS_ECU VERSION 1.0.0 LANGUAGES C CXX)

option(ALTAY_BUILD_ARM_FIRMWARE "Build bare-metal ARM Cortex-M4F ELF firmware" OFF)
option(ALTAY_BUILD_HOST_SIM "Build host C++20 6-DOF HIL simulator and CTest V&V suite" ON)

# Strict MISRA-C:2012 oriented C11 flags for firmware
set(ALTAY_C_STRICT_FLAGS
    -std=c11
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wshadow
    -Wdouble-promotion
    -Werror
)

# Strict C++20 flags for HIL simulator and V&V tests
set(ALTAY_CXX_STRICT_FLAGS
    -std=c++20
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wshadow
)

# ==============================================================================
# Core Zero-Heap C11 Firmware Library (shared between ARM Cortex-M4F & Host HIL)
# ==============================================================================
add_library(altay_firmware STATIC
    firmware/common/src/altay_common.c
    firmware/rtos/src/rm_scheduler.c
    firmware/bus/src/mil1553b.c
    firmware/fcs/src/stabilizer.c
    firmware/fcs/src/ballistics.c
    firmware/fcs/src/kalman_tracker.c
    firmware/fcs/src/safety_interlock.c
    firmware/aps/src/akkor_aps.c
    firmware/ecu/src/turret_ecu.c
)

target_include_directories(altay_firmware PUBLIC
    firmware/common/include
    firmware/rtos/include
    firmware/bus/include
    firmware/fcs/include
    firmware/aps/include
    firmware/ecu/include
)

target_compile_options(altay_firmware PRIVATE ${ALTAY_C_STRICT_FLAGS})
if(NOT MSVC)
    target_link_libraries(altay_firmware PUBLIC m)
endif()

# ==============================================================================
# Target 1: Bare-Metal ARM Cortex-M4F Firmware (.elf / .bin + size report)
# ==============================================================================
if(ALTAY_BUILD_ARM_FIRMWARE)
    add_executable(altay_turret_ecu_cm4.elf
        firmware/bsp/cortex_m4/startup_cm4.c
        firmware/bsp/cortex_m4/main_cm4.c
    )
    target_link_libraries(altay_turret_ecu_cm4.elf PRIVATE altay_firmware)
    target_compile_options(altay_turret_ecu_cm4.elf PRIVATE ${ALTAY_C_STRICT_FLAGS})
    target_link_options(altay_turret_ecu_cm4.elf PRIVATE
        -T${CMAKE_CURRENT_SOURCE_DIR}/firmware/bsp/cortex_m4/altay_ecu_cm4.ld
        -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/altay_turret_ecu_cm4.map
    )
    add_custom_command(TARGET altay_turret_ecu_cm4.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:altay_turret_ecu_cm4.elf> ${CMAKE_CURRENT_BINARY_DIR}/altay_turret_ecu_cm4.bin
        COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:altay_turret_ecu_cm4.elf>
        COMMENT "Generating ARM Cortex-M4F binary and Flash/SRAM budget report"
    )
endif()

# ==============================================================================
# Target 2: Host C++20 6-DOF HIL Plant Simulator, UDP Telemetry & CTest Suite
# ==============================================================================
if(ALTAY_BUILD_HOST_SIM AND NOT ALTAY_BUILD_ARM_FIRMWARE)
    add_library(altay_hil_sim STATIC
        hil_sim/src/tank_plant.cpp
    )
    target_include_directories(altay_hil_sim PUBLIC hil_sim/include)
    target_link_libraries(altay_hil_sim PUBLIC altay_firmware)
    target_compile_options(altay_hil_sim PRIVATE ${ALTAY_CXX_STRICT_FLAGS})

    add_executable(altay_hil_runner
        apps/hil_runner/main.cpp
    )
    target_link_libraries(altay_hil_runner PRIVATE altay_hil_sim)
    target_compile_options(altay_hil_runner PRIVATE ${ALTAY_CXX_STRICT_FLAGS})
    if(WIN32)
        target_link_libraries(altay_hil_runner PRIVATE ws2_32)
    endif()

    enable_testing()

    add_executable(test_rtos_1553b tests/test_rtos_1553b.cpp)
    target_link_libraries(test_rtos_1553b PRIVATE altay_firmware)
    target_compile_options(test_rtos_1553b PRIVATE ${ALTAY_CXX_STRICT_FLAGS})
    add_test(NAME VV_01_RTOS_MIL1553B COMMAND test_rtos_1553b)

    add_executable(test_fcs_ballistics_kalman tests/test_fcs_ballistics_kalman.cpp)
    target_link_libraries(test_fcs_ballistics_kalman PRIVATE altay_firmware)
    target_compile_options(test_fcs_ballistics_kalman PRIVATE ${ALTAY_CXX_STRICT_FLAGS})
    add_test(NAME VV_02_FCS_Ballistics_Kalman COMMAND test_fcs_ballistics_kalman)

    add_executable(test_safety_aps_hil tests/test_safety_aps_hil.cpp)
    target_link_libraries(test_safety_aps_hil PRIVATE altay_hil_sim)
    target_compile_options(test_safety_aps_hil PRIVATE ${ALTAY_CXX_STRICT_FLAGS})
    add_test(NAME VV_03_Safety_AKKOR_HIL_E2E COMMAND test_safety_aps_hil)

    add_executable(test_security_hardening tests/test_security_hardening.cpp)
    target_link_libraries(test_security_hardening PRIVATE altay_firmware)
    target_compile_options(test_security_hardening PRIVATE ${ALTAY_CXX_STRICT_FLAGS})
    add_test(NAME VV_04_Security_Hardening COMMAND test_security_hardening)
endif()
