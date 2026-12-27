/* Betaflight's own vibration notches, compiled from its files. In a library of its own: its functions have the same names as INAV's. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
__attribute__((visibility("default"))) void betaflight_init(uint32_t looptime_us, uint16_t min_hz, uint16_t max_hz, uint16_t q);    /* Betaflight's defaults: 100, 600, 300 */
__attribute__((visibility("default"))) void betaflight_run(float rate[3]);
__attribute__((visibility("default"))) void betaflight_sincos(float x, float *s, float *c, int separate);
#ifdef __cplusplus
}
#endif
