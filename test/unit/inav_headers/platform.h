/* Just enough of INAV's headers to compile its original filter files on a PC, with the filters its own PC build leaves out. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#define USE_DYNAMIC_FILTERS
#define USE_GYRO_KALMAN
#include <math.h>
#define FAST_CODE
#define NOINLINE
#define STATIC_FASTRAM static
#define EXTENDED_FASTRAM
#define UNUSED(x) (void)(x)
