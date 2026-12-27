/* Just enough of Betaflight's headers to compile its original notch filter on a PC. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#define USE_DYN_NOTCH_FILTER
#define FAST_CODE
#define FAST_CODE_NOINLINE_CRITICAL
#define FAST_DATA_ZERO_INIT
#define FAST_DATA
#define STATIC_UNIT_TESTED static
#define NOINLINE
#define FAST_CODE_NOINLINE
#define FAST_CODE_PREF
#define FAST_CODE_INLINE
#define UNUSED(x) (void)(x)
typedef uint32_t timeUs_t;
