cmake_minimum_required(VERSION 3.20)

# Raspberry Pi Pico SDK & Toolchain FetchContent Configuration
if(PICO_BOARD OR BUILD_PICO2)
    include(cmake/pico_sdk_fetch.cmake)
endif()

project(inav_abstractx CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Offline/Disconnected FetchContent (Ensures zero network latency on regular builds)
set(FETCHCONTENT_UPDATES_DISCONNECTED ON CACHE BOOL "Disable remote update checks on build" FORCE)

# Default to Debug if CMAKE_BUILD_TYPE is not specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug" CACHE STRING "Choose the type of build." FORCE)
endif()

# Compiler Warnings & Hardening
if(MSVC)
    add_compile_options(/W4 /WX)
else()
    if(PICO_BOARD OR BUILD_PICO2)
        add_compile_options(-Wall -Wextra)
    else()
        add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Werror=vla)
    endif()
    # No exceptions and no RTTI on every target, so SITL and the tests compile only what the
    # firmware can run (the Pico SDK and AbstractX's bare-metal targets build this way).
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
    add_compile_options($<$<CONFIG:Debug>:-g3> $<$<CONFIG:Debug>:-O0> $<$<CONFIG:Debug>:-DDEBUG>)
    add_compile_options($<$<CONFIG:Release>:-O3> $<$<CONFIG:Release>:-DNDEBUG>)
endif()

# INAV's old coroutine engine (src/abstractx_engine/coroutine_task.hpp) still serves the chip drivers
# that have not moved to AbstractX's runtime ([SPEC-DRV-01]). It names its task abstractx::Task, so
# AbstractX must not export coro::Task under that name. Remove this line with the old engine.
add_compile_definitions(ABSTRACTX_NO_TASK_ALIASES=1)

# AbstractX location: always passed in (the tcmichals/flight workspace does). INAV keeps no copy of
# AbstractX and never guesses where one is.
set(ABSTRACTX_PATH "" CACHE PATH "Path to AbstractX repository")
if(NOT EXISTS "${ABSTRACTX_PATH}/include/asp_tlp64.hpp")
    message(FATAL_ERROR "AbstractX headers not found at '${ABSTRACTX_PATH}'. Build from the tcmichals/flight workspace, or pass -DABSTRACTX_PATH=.")
endif()
message(STATUS "Using AbstractX at: ${ABSTRACTX_PATH}")

# Include Directories
include_directories(
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/sensors"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/pitot"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/abstractx_engine"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/config"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/msp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/flight"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/bus"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/imu"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/baro"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/mag"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/gps"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/esc"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/rc"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/led"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/display"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/rangefinder"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/fake"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/logging"

    "${CMAKE_CURRENT_SOURCE_DIR}/src/scheduler"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/target"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/target/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/target/linux_common"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/target/sitl"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/target/pico2_rp2350"
    "${ABSTRACTX_PATH}/include"
    "${ABSTRACTX_PATH}/third_party/etl/include"
)
# AbstractX's Linux target headers, on host builds only: the Pico build takes hal/ports.hpp and the
# rest from AbstractX's Pico target, and a Linux header of the same name must not hide it.
if(NOT (PICO_BOARD OR BUILD_PICO2))
    include_directories("${ABSTRACTX_PATH}/targets/linux/include")
endif()


# Common source files (portable — no platform I/O)
set(COMMON_SOURCES
    src/config/flash_storage.cpp
    src/msp/msp_protocol.cpp
    src/logging/ctf_stream_server.cpp
    src/target/pico2_rp2350/pico2_target.cpp
)

# ==============================================================================
# Target Definitions: Pico 2 (RP2350) Bare-Metal Target
# ==============================================================================
if(PICO_BOARD OR BUILD_PICO2)
    message(STATUS "Configuring bare-metal firmware for board: ${PICO_BOARD}")

    # AbstractX's runtime and its Pico 2 W target (timer, SPI1 with DMA, GPIO interrupts, IoEngine).
    # Wi-Fi stays with INAV's own main() on Core 0, so AbstractX does not wrap main() or start CYW43.
    if(NOT TARGET abstractx_core)
        set(ABSTRACTX_TARGET "pico2w" CACHE STRING "AbstractX target")
        set(ABSTRACTX_PICO_WIFI OFF CACHE BOOL "AbstractX runs no Wi-Fi: INAV's Core 0 does")
        add_subdirectory(${ABSTRACTX_PATH} ${CMAKE_BINARY_DIR}/abstractx EXCLUDE_FROM_ALL)
    endif()

    add_executable(inav_abstractx_pico2w
        src/target/pico2_rp2350/pico2_main.cpp
        ${COMMON_SOURCES}
    )

    target_link_libraries(inav_abstractx_pico2w PRIVATE
        abstractx_core
        abstractx_target_pico2w
        pico_stdlib
        pico_multicore
        pico_cyw43_arch_lwip_poll
        hardware_pio
        hardware_dma
        hardware_spi
        hardware_i2c
        hardware_flash
    )

    # Enable .uf2, .bin, .hex firmware artifacts
    pico_add_extra_outputs(inav_abstractx_pico2w)

    # Dedicated ICM-42688-P Diagnostic Bench Test Target
    add_executable(inav_pico2_imu_test
        src/target/pico2_rp2350/pico2_imu_test.cpp
        ${COMMON_SOURCES}
    )

    target_link_libraries(inav_pico2_imu_test PRIVATE
        abstractx_core
        abstractx_target_pico2w
        pico_stdlib
        hardware_spi
        hardware_i2c
        hardware_flash
        hardware_gpio
        hardware_timer
        hardware_pio
        hardware_dma
    )

    pico_add_extra_outputs(inav_pico2_imu_test)

# ==============================================================================
# Target Definitions: Host Linux / SITL / SBC / Test Targets
# ==============================================================================
else()
    # AbstractX runtime and bus (asp_coro, CoroutineIoEngine, init/spawn/run) and the Linux target
    # (timer, IIoProcessor). INAV keeps no copy of them. The flight workspace adds AbstractX itself.
    if(NOT TARGET abstractx_core)
        set(ABSTRACTX_TARGET "host" CACHE STRING "AbstractX target")
        add_subdirectory(${ABSTRACTX_PATH} ${CMAKE_BINARY_DIR}/abstractx EXCLUDE_FROM_ALL)
    endif()
    link_libraries(abstractx_core abstractx_target_linux abstractx_host_posix)

    # Check for Boost (optional; native POSIX networking used by default)
    find_package(Boost 1.74 QUIET COMPONENTS system)
    if(Boost_FOUND)
        message(STATUS "Found Boost ${Boost_VERSION} at: ${Boost_INCLUDE_DIRS}")
        set(BOOST_LIBS Boost::system)
    else()
        message(STATUS "Using native POSIX TCP socket networking")
        set(BOOST_LIBS "")
    endif()

    # Core Production Executable Target for SITL / Desktop / HIL Verification
    add_executable(inav_abstractx_sitl
        src/target/sitl/sitl_main.cpp
        ${COMMON_SOURCES}
    )
    if(BOOST_LIBS)
        target_link_libraries(inav_abstractx_sitl PRIVATE ${BOOST_LIBS})
    endif()

    # Dedicated Debug Executable Target for GDB / VSCode Debugger (-O0 -g3)
    add_executable(inav_sitl_debug
        src/target/sitl/sitl_main.cpp
        ${COMMON_SOURCES}
    )
    target_compile_options(inav_sitl_debug PRIVATE -g3 -O0 -DDEBUG)
    if(BOOST_LIBS)
        target_link_libraries(inav_sitl_debug PRIVATE ${BOOST_LIBS})
    endif()

    # Dedicated Linux Quad-Core SBC Executable Target
    add_executable(inav_linux_sbc
        src/target/linux_sbc/linux_sbc_main.cpp
        ${COMMON_SOURCES}
    )
    if(BOOST_LIBS)
        target_link_libraries(inav_linux_sbc PRIVATE ${BOOST_LIBS})
    endif()

    # Locate CppUTest for Embedded Unit Testing & Test Groups
    find_package(PkgConfig QUIET)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(CPPUTEST QUIET cpputest)
    endif()

    if(CPPUTEST_FOUND)
        message(STATUS "Found CppUTest ${CPPUTEST_VERSION} (Include: ${CPPUTEST_INCLUDE_DIRS}, Libs: ${CPPUTEST_LIBRARIES})")
        include_directories(${CPPUTEST_INCLUDE_DIRS})
    else()
        find_library(CPPUTEST_LIB NAMES CppUTest PATHS /usr/local/lib /usr/lib)
        find_library(CPPUTEST_EXT_LIB NAMES CppUTestExt PATHS /usr/local/lib /usr/lib)
        find_path(CPPUTEST_INCLUDE_DIR NAMES CppUTest/TestHarness.h PATHS /usr/local/include /usr/include)
        if(CPPUTEST_LIB AND CPPUTEST_INCLUDE_DIR)
            set(CPPUTEST_LIBRARIES ${CPPUTEST_LIB} ${CPPUTEST_EXT_LIB})
            include_directories(${CPPUTEST_INCLUDE_DIR})
            set(CPPUTEST_FOUND TRUE)
            message(STATUS "Found CppUTest manually at ${CPPUTEST_LIB}")
        endif()
    endif()

    # Unit Test Runner Executable Target (Standalone & CppUTest Integration)
    add_executable(run_unit_tests
        test/test_main.cpp
        ${COMMON_SOURCES}
    )
    if(CPPUTEST_FOUND)
        target_link_libraries(run_unit_tests PRIVATE ${CPPUTEST_LIBRARIES})
        target_compile_definitions(run_unit_tests PRIVATE HAVE_CPPUTEST=1)
    endif()

    # On-Device Pico 2 W & Linux Hardware Test Target
    add_executable(pico2_hw_test
        src/target/pico2_rp2350/pico2_hw_test.cpp
        ${COMMON_SOURCES}
    )

    # Submodule Direct Differential Test Target (INAV & Betaflight Submodules)
    add_executable(submodule_differential_test
        test/test_submodule_differential.cpp
        ${COMMON_SOURCES}
    )

    # Legacy Task Scheduler vs C++20 Coroutine Performance Benchmark
    add_executable(scheduler_benchmark
        test/test_scheduler_benchmark.cpp
        ${COMMON_SOURCES}
    )

    # Full-Stack Multi-Phase Flight Mission Parity Test
    add_executable(full_stack_parity_test
        test/test_full_stack_parity.cpp
        ${COMMON_SOURCES}
    )
    if(BOOST_LIBS)
        target_link_libraries(full_stack_parity_test PRIVATE ${BOOST_LIBS})
    endif()

    # Enable CTest integration
    enable_testing()
    add_test(NAME UnitTests COMMAND run_unit_tests)
    add_test(NAME HardwareTest COMMAND pico2_hw_test)
    add_test(NAME SubmoduleDifferentialTest COMMAND submodule_differential_test)
    add_test(NAME SchedulerBenchmark COMMAND scheduler_benchmark)
    add_test(NAME FullStackParityTest COMMAND full_stack_parity_test)

    # @impl [SPEC-SITL-02] docs/SITL_SIMULATOR.md: INAV's TLPs match AbstractX's wire format.
    add_executable(tlp_wire_format_test test/test_tlp_wire_format.cpp)
    add_test(NAME TlpWireFormatTest COMMAND tlp_wire_format_test)

    # @impl [SPEC-DRV-01] docs/HARDWARE_DRIVERS.md: the one ICM-42688-P driver on AbstractX's bus.
    # NaN must not reach the motors or survive a PID reset
    add_executable(nan_safety_test test/test_nan_safety.cpp)
    add_test(NAME NanSafetyTest COMMAND nan_safety_test)

    # Arming (switch transition, low throttle), stale RC, failsafe, MSP_SET_RAW_RC limits
    add_executable(arming_failsafe_test test/test_arming_failsafe.cpp ${COMMON_SOURCES})
    add_test(NAME ArmingFailsafeTest COMMAND arming_failsafe_test)

    # Position estimator signs and GPS re-acceptance, FlightEngine GPS/dt/angle loop, SITL packets
    add_executable(estimator_engine_test test/test_estimator_engine.cpp ${COMMON_SOURCES})
    add_test(NAME EstimatorEngineTest COMMAND estimator_engine_test)

    # Signs and frames: stick, mixer, simulator, attitude, compass, return to home at every heading
    add_executable(flight_signs_test test/test_flight_signs.cpp ${COMMON_SOURCES})
    add_test(NAME FlightSignsTest COMMAND flight_signs_test)

    # Height with a noisy, wrong, silent and returning barometer
    add_executable(sensor_faults_test test/test_sensor_faults.cpp)
    add_test(NAME SensorFaultsTest COMMAND sensor_faults_test)

    # @impl [SPEC-DRV-02] docs/HARDWARE_DRIVERS.md: the u-blox driver on AbstractX's UART
    add_executable(ublox_gps_test test/test_ublox_gps.cpp)
    add_test(NAME UbloxGpsTest COMMAND ublox_gps_test)

    # PID output scaling, I-term rotation, PT2/PT3 cutoff: values worked out by hand
    add_executable(pid_scaling_test test/test_pid_scaling.cpp)
    add_test(NAME PidScalingTest COMMAND pid_scaling_test)

    # The local coroutine engine: frame pool, timers and child awaits
    add_executable(coroutine_engine_test test/test_coroutine_engine.cpp)
    add_test(NAME CoroutineEngineTest COMMAND coroutine_engine_test)

    add_executable(icm42688p_test test/test_icm42688p.cpp)
    add_test(NAME Icm42688pTest COMMAND icm42688p_test)

    # @impl [SPEC-SITL-03] docs/SITL_SIMULATOR.md: the SITL TLP link over TCP.
    add_executable(sitl_tlp_link_test test/test_sitl_tlp_link.cpp)
    add_test(NAME SitlTlpLinkTest COMMAND sitl_tlp_link_test)
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_FOUND)
        add_test(NAME SitlLinkPluginTest
                 COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sitl_link.py)
        set_tests_properties(SitlLinkPluginTest PROPERTIES ENVIRONMENT "ABSTRACTX_PATH=${ABSTRACTX_PATH}")
    endif()
endif()




