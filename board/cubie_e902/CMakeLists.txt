# The E902's program for the aircraft (Cubie A7Z): sensors to Linux, motor commands to the FPGA, RC from the FPGA.
# @impl [SPEC-IR-34] docs/SPECIFICATION.md
#   cmake -S board/cubie_e902 -B build-e902 -DABSTRACTX_PATH=<AbstractX> -DINAV_DRIVERS=<inav repository>/src/drivers \
#         --toolchain <AbstractX>/cmake/toolchains/riscv-e902-elf.cmake -DCMAKE_BUILD_TYPE=MinSizeRel
cmake_minimum_required(VERSION 3.20)
project(flight_e902 C CXX ASM)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(ABSTRACTX_PATH "" CACHE PATH "AbstractX repository")
set(INAV_DRIVERS "" CACHE PATH "Chip drivers: src/drivers of the inav repository's branch flight-abstractx-path")
if(NOT EXISTS "${ABSTRACTX_PATH}/include/asp_tlp64.hpp" OR NOT EXISTS "${INAV_DRIVERS}/imu/icm42688p.hpp")
    message(FATAL_ERROR "Pass -DABSTRACTX_PATH=<AbstractX> -DINAV_DRIVERS=<inav>/src/drivers")
endif()
set(ABSTRACTX_TARGET "e902" CACHE STRING "AbstractX target")
set(ABSTRACTX_CORO_POOL_SIZE 12288)
add_subdirectory(${ABSTRACTX_PATH} ${CMAKE_BINARY_DIR}/abstractx EXCLUDE_FROM_ALL)
add_executable(flight_e902 flight_e902.cpp)
target_include_directories(flight_e902 PRIVATE ${INAV_DRIVERS}/.. ${INAV_DRIVERS} ${INAV_DRIVERS}/imu ${INAV_DRIVERS}/gps ${INAV_DRIVERS}/mag)
target_compile_options(flight_e902 PRIVATE -Wall -Wextra)
target_link_libraries(flight_e902 PRIVATE abstractx_core etl)
abstractx_e902_firmware(flight_e902)
