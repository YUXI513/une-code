#include "charge_2015.h"
#include "charge_loop.h"
#include "buck_adc.h"
#include "buck_pwm.h"
#include "oled.h"
#include <stdio.h>

/* Write via live watch without halting the core. Faults require reset. */
volatile uint32_t charge_run = 0U, charge_set_dA = 10U;
static ChargeLoop loop;
static volatile ChargeState state = CC_IDLE;
static volatile uint32_t last_ms, timed_out;
static uint32_t ready_batches;

static void Stop(ChargeState reason)
{
    BuckPWM_Stop();
    BuckADC_EndChargeSync();
    state = timed_out ? CC_TIMEOUT : reason;
    charge_run = 0U;
    ready_batches = 0U;
    loop = (ChargeLoop){0};
}

void Charge2015_Guard(uint32_t now)
{
    if (state == CC_RUN && now - last_ms > 20U) {
        timed_out = 1U;
        BuckPWM_Stop();
    }
}

void Charge2015_Update(int fresh)
{
    uint32_t now = HAL_GetTick(), dt = now - last_ms;
    if (state > CC_RUN) { charge_run = 0U; return; }
    if (timed_out) { Stop(CC_TIMEOUT); return; }
    if (state == CC_RUN && charge_run != 1U) { Stop(CC_IDLE); return; }

    float u1 = buck_output_voltage, u2 = buck_input_voltage, i1 = buck_output_current;
    uint32_t set = charge_set_dA;
    /* Bench reference is unconfirmed; require a valid VREFINT estimate.
     * Allow small signed zero noise on the unenergized output only. */
    int ok = fresh && adc_raw_valid && adc_reference_measured_valid
        && adc_output_current_valid && adc_input_current_valid
        && !(adc_input_error_code & ~BUCK_ADC_ERR_REFERENCE)
        && !(adc_output_error_code & ~(BUCK_ADC_ERR_REFERENCE | BUCK_ADC_ERR_NEGATIVE));
    ChargeState check = ok ? ChargeCheck(u2, u1, i1, set) : CC_ADC;
    if (state == CC_IDLE) {
        if (check != CC_RUN || fabsf(i1) > 0.10f) {
            ready_batches = 0U;
            if (charge_run) Stop(check == CC_RUN ? CC_OC : check);
            return;
        }
        if (ready_batches < 20U) { ++ready_batches; charge_run = 0U; return; }
        if (charge_run != 1U) return;
        loop.duty = ChargeClamp(u1 / u2, 0.055f, 0.94f);
        loop.volts = loop.duty * u2;
        if (!BuckPWM_SetDuty(loop.duty) || BuckADC_UsePWMSynchronizedTrigger() != HAL_OK) {
            Stop(CC_PWM);
            return;
        }
        BuckPWM_Start();
        if (!BuckPWM_IsRunning()) { Stop(CC_PWM); return; }
        last_ms = HAL_GetTick();
        state = CC_RUN;
        return;
    }
    if (check != CC_RUN) { Stop(check); return; }
    if (!BuckPWM_IsRunning()) { Stop(CC_PWM); return; }
    if (dt == 0U || dt > 20U) { Stop(CC_TIMEOUT); return; }
    check = ChargeStep(&loop, u2, i1, set, dt);
    if (check != CC_RUN) { Stop(check); return; }
    if (!BuckPWM_SetDuty(loop.duty)) { Stop(CC_PWM); return; }
    last_ms = now;
}

void Charge2015_Display(void)
{
    static const char *const status[] = {
        "WAIT", "RUN", "ADC", "OV 24V", "OC", "REVERSE", "BUS",
        "PWM", "TIMEOUT", "BAD SET", "NO CURRENT", "D LIMIT"
    };
    char line[24];
    uint32_t set = charge_set_dA;
    if (set >= 10U && set <= 20U)
        snprintf(line, sizeof line, "I1 SET %lu.%luA D%lu%%",
                 (unsigned long)set/10, (unsigned long)set%10,
                 (unsigned long)lroundf(loop.duty*100.0f));
    else snprintf(line, sizeof line, "SET RANGE 10..20");
    OLED_SetTextLine(6U, line);
    const char *label = state == CC_IDLE && ready_batches >= 20U ? "READY" : status[state];
    snprintf(line, sizeof line, "2015_A %s", label);
    OLED_SetTextLine(7U, line);
}
