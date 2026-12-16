#pragma once
#include <math.h>
#include <stdint.h>

/* Bench controller. U2 is the supply, U1/I1 are the low-side port.
 * 24 V is the contest terminal trip, not a lithium pack charge limit. */
typedef enum {
    CC_IDLE, CC_RUN, CC_ADC, CC_OV, CC_OC, CC_REVERSE, CC_BUS,
    CC_PWM, CC_TIMEOUT, CC_RANGE, CC_NO_CURRENT, CC_LIMIT, CC_CAL
} ChargeState;
typedef struct {
    float demand, volts, previous_error, duty;
    uint32_t weak_ms, limit_ms;
} ChargeLoop;

static inline ChargeState ChargeCheck(float u2, float u1, float i1, uint32_t set)
{
    if (!isfinite(u1) || !isfinite(u2) || !isfinite(i1)) return CC_ADC;
    if (u1 >= 24.0f) return CC_OV;
    if (i1 >= 2.20f) return CC_OC;
    if (i1 < -0.10f) return CC_REVERSE;
    if (u2 < 23.0f || u2 > 37.0f || u1 >= u2 || u1 < -0.25f) return CC_BUS;
    if (set < 10U || set > 20U) return CC_RANGE;
    return CC_RUN;
}

static inline float ChargeClamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

/* Incremental PI in volts, bus feedforward, limited slew and no hidden
 * integrator beyond either duty clamp. Gains require load validation. */
static inline ChargeState ChargeStep(ChargeLoop *p, float u2, float i1,
                                     uint32_t set, uint32_t ms)
{
    float dt = 0.001f * ms;
    p->demand += ChargeClamp(0.1f * set - p->demand, -2.0f * dt, 1.0f * dt);
    float error = p->demand - i1;
    float dv = 0.20f * (error - p->previous_error) + 12.0f * dt * error;
    p->previous_error = error;
    p->volts = ChargeClamp(p->volts + ChargeClamp(dv, -30.0f * dt, 12.0f * dt),
                           0.055f * u2, 0.94f * u2);
    p->duty = p->volts / u2;
    p->weak_ms = p->demand > 0.5f && i1 < 0.05f ? p->weak_ms + ms : 0U;
    p->limit_ms = p->duty >= 0.939f && error > 0.04f ? p->limit_ms + ms : 0U;
    if (p->weak_ms >= 250U) return CC_NO_CURRENT;
    if (p->limit_ms >= 500U) return CC_LIMIT;
    return CC_RUN;
}
