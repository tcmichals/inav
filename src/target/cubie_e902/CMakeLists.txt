# Sensor program for the XuanTie E902 (Cubie A7Z), a remoteproc image on AbstractX's E902 target.
#   cmake -S src/target/cubie_e902 -B <build> -DABSTRACTX_PATH=<AbstractX> \
#         --toolchain <AbstractX>/cmake/toolchains/riscv-e902-elf.cmake -DCMAKE_BUILD_TYPE=MinSizeRel
cmake_minimum_required(VERSION 3.20)
project(inav_e902 C CXX ASM)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ABSTRACTX_PATH "" CACHE PATH "Path to AbstractX repository")
if(NOT EXISTS "${ABSTRACTX_PATH}/include/asp_tlp64.hpp")
    message(FATAL_ERROR "Pass -DABSTRACTX_PATH=<AbstractX>")
endif()
set(ABSTRACTX_TARGET "e902" CACHE STRING "AbstractX target")
set(ABSTRACTX_CORO_POOL_SIZE 12288)
add_subdirectory(${ABSTRACTX_PATH} ${CMAKE_BINARY_DIR}/abstractx EXCLUDE_FROM_ALL)

set(INAV_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../..)
add_executable(inav_e902 e902_main.cpp)
target_include_directories(inav_e902 PRIVATE ${INAV_SRC} ${INAV_SRC}/drivers ${INAV_SRC}/drivers/imu
    ${INAV_SRC}/drivers/gps ${INAV_SRC}/drivers/mag)
target_compile_options(inav_e902 PRIVATE -Wall -Wextra)
target_link_libraries(inav_e902 PRIVATE abstractx_core etl)
abstractx_e902_firmware(inav_e902)
