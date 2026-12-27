#include "platform.h"
#include "betaflight_reference.h"
#include "build/debug.h"
#include "sensors/gyro.h"
#include "common/maths.h"
#include "flight/dyn_notch_filter.h"
int debugMode;
__typeof__(gyro) gyro;
uint32_t micros(void) { return 0; }
uint8_t calculateThrottlePercentAbs(void) { return 0; }
void betaflight_init(uint32_t us, uint16_t min_hz, uint16_t max_hz, uint16_t q)
{
    const dynNotchConfig_t c = { .dyn_notch_min_hz = min_hz, .dyn_notch_max_hz = max_hz, .dyn_notch_q = q, .dyn_notch_count = 3 };   /* pg/dyn_notch.c */
    dynNotchInit(&c, us);
}
void betaflight_sincos(float x, float *s, float *c, int separate)
{
    if (separate) { *s = sin_approx(x); *c = cos_approx(x); } else sincosf_approx(x, s, c);
}
/* the order of sensors/gyro_filter_impl.c */
void betaflight_run(float rate[3])
{
    for (int i = 0; i < 3; i++) {
        dynNotchPush(i, rate[i]);
        rate[i] = dynNotchFilter(i, rate[i]);
    }
    dynNotchUpdate();
}
