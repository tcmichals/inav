# INAV's own code, run by AbstractX. Builds the AbstractX side here, then INAV with INAV's own CMake.
cmake_minimum_required(VERSION 3.21)
project(inav_real LANGUAGES C CXX ASM)
set(ABSTRACTX_PATH "" CACHE PATH "AbstractX checkout")
if(NOT EXISTS "${ABSTRACTX_PATH}/CMakeLists.txt")
    message(FATAL_ERROR "Pass -DABSTRACTX_PATH=<AbstractX checkout>")
endif()
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 20)
add_subdirectory(${ABSTRACTX_PATH} abstractx)
option(INAV_OWN_SCHEDULER "Comparison build with INAV's own scheduler" OFF)
option(SIMULATOR "With the simulated aircraft and the tests; OFF for the aircraft" ON)
if(INAV_OWN_SCHEDULER AND NOT SIMULATOR)
    message(FATAL_ERROR "INAV_OWN_SCHEDULER is a comparison build for the simulator: its control task would run below 10 Hz on an aircraft")
endif()
add_library(flight_abx STATIC src/abx_scheduler.cpp src/profile.cpp src/realtime_setup.cpp src/settings_file.cpp src/output.cpp src/gyro_filters.cpp src/board_link.cpp)
if(SIMULATOR)
    target_sources(flight_abx PRIVATE sim/world.cpp sim/flights.cpp sim/flights_normal.cpp sim/flights_rc.cpp sim/flights_sensors.cpp sim/flights_link.cpp sim/board.cpp)
    set_source_files_properties(src/output.cpp PROPERTIES COMPILE_DEFINITIONS WITH_SIMULATOR)
else()
    target_sources(flight_abx PRIVATE src/no_simulator.cpp)
endif()
target_include_directories(flight_abx PUBLIC src sim board)
target_include_directories(flight_abx PRIVATE ${ABSTRACTX_PATH}/targets/linux/include)
target_link_libraries(flight_abx PUBLIC abstractx_core abstractx_target_host abstractx_host_posix)

set(libs "$<TARGET_FILE:flight_abx>" "$<TARGET_FILE:abstractx_host_posix>" "$<TARGET_FILE:abstractx_core>" "$<TARGET_LINKER_FILE:abstractx_target_linux>")
set(INAV_BUILD ${CMAKE_BINARY_DIR}/inav)
set(for_board)
if(CMAKE_TOOLCHAIN_FILE)      # the compiler for the board: INAV's own build has to get it too
    set(for_board -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE})
endif()
add_custom_target(inav ALL
    COMMAND ${CMAKE_COMMAND} -E env "PATH=$ENV{PATH}:${CMAKE_SOURCE_DIR}/.tools"
        ${CMAKE_COMMAND} -S ${CMAKE_SOURCE_DIR}/external/inav -B ${INAV_BUILD} ${for_board} -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE} -DSITL=ON -DINAV_REAL_DIR=${CMAKE_SOURCE_DIR} -DINAV_OWN_SCHEDULER=${INAV_OWN_SCHEDULER} -DINAV_SIMULATOR=${SIMULATOR}
        "-DINAV_REAL_LIBS=-Wl,--start-group$<SEMICOLON>$<JOIN:${libs},$<SEMICOLON>>$<SEMICOLON>-Wl,--end-group"
        -DCMAKE_PROJECT_INCLUDE=${CMAKE_SOURCE_DIR}/cmake/inav_hook.cmake
    COMMAND ${CMAKE_COMMAND} -E env "PATH=$ENV{PATH}:${CMAKE_SOURCE_DIR}/.tools" ${CMAKE_COMMAND} --build ${INAV_BUILD} --target SITL.elf -j3
    DEPENDS flight_abx abstractx_host_posix abstractx_core abstractx_target_linux
    VERBATIM USES_TERMINAL)
if(SIMULATOR)
    enable_testing()
    add_subdirectory(test)
endif()
