#include "charge_2015.h"
#include "charge_loop.h"
#include "charge_keys.h"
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
static ChargeKeys keys;

/* Output only. Populate with simultaneous {CH25 mean, reference ammeter}
 * in amperes, sorted by reference. The final sentinel is not a sample. */
static const float i1_points[][2] = {
    {NAN, NAN}
};

static int LoadOutputFit(const float points[][2], uint32_t n)
{
    if (n == 0U) return 1; /* retain the provisional gain/offset */
    if (n < 3U || n > 32U) return 0;
    float raw[32], ref[32];
    for (uint32_t j = 0; j < n; ++j) {
        raw[j] = points[j][0];
        ref[j] = points[j][1];
        if (!isfinite(raw[j]) || !isfinite(ref[j]) || ref[j] < 0 || ref[j] > 2.2f ||
            (j && (raw[j] <= raw[j-1] || ref[j] <= ref[j-1]))) return 0;
    }
    if (ref[n-1] - ref[0] < 0.5f) return 0;
    BuckADCCalibration saved = buck_calibration[BUCK_ADC_OUTPUT_CURRENT];
    if (BuckADC_SetCalibrationPoints(BUCK_ADC_OUTPUT_CURRENT, raw, ref, n) != HAL_OK)
        return 0;
    BuckADCCalibration fit = buck_calibration[BUCK_ADC_OUTPUT_CURRENT];
    if (fit.gain < 0.85f || fit.gain > 1.15f || fabsf(fit.offset) > 0.10f) {
        buck_calibration[BUCK_ADC_OUTPUT_CURRENT] = saved;
        return 0;
    }
    return 1;
}

void Charge2015_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {.Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLUP};
    gpio.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &gpio);
    gpio.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &gpio);
    keys.since = HAL_GetTick();
    if (!LoadOutputFit(i1_points, sizeof i1_points / sizeof i1_points[0] - 1U))
        state = CC_CAL;
}

static void ReadKeys(uint32_t now)
{
    unsigned down = 0;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_RESET) down |= KEY_RUN;
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_2) == GPIO_PIN_RESET) down |= KEY_PLUS;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET) down |= KEY_MINUS;
    unsigned event = ChargeKeyEvent(&keys, down, now,
                                    state == CC_IDLE && ready_batches >= 20U,
                                    state == CC_RUN);
    if (event == KEY_RUN) charge_run = state == CC_IDLE;
    else if (event == KEY_PLUS && charge_set_dA < 20U) ++charge_set_dA;
    else if (event == KEY_MINUS && charge_set_dA > 10U) --charge_set_dA;
}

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
    ReadKeys(now);

    float u1 = buck_output_voltage, u2 = buck_input_voltage, i1 = buck_output_current;
    uint32_t set = charge_set_dA;
    /* Bench reference is unconfirmed; require a valid VREFINT estimate.
     * Allow small signed zero noise on the unenergized output only. */
    int ok = fresh && adc_raw_valid && adc_reference_measured_valid
        && adc_output_current_valid && adc_input_current_valid
        && !(adc_input_error_code & ~BUCK_ADC_ERR_REFERENCE)
        && !(adc_output_error_code & ~(BUCK_ADC_ERR_REFERENCE | BUCK_ADC_ERR_NEGATIVE));
    ChargeState check = ok ? ChargeCheck(u2, u1, i1, set) : CC_ADC;
    /* A provisional fit must not hide a trip on the original sensing path. */
    if (check == CC_RUN) {
        float original = buck_uncalibrated[BUCK_ADC_OUTPUT_CURRENT]
                       - BUCK_ADC_OUTPUT_CURRENT_BASE_ZERO_A;
        check = ChargeCheck(u2, u1, original, set);
    }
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
    if (charge_run != 1U) { Stop(CC_IDLE); return; }
    if (!BuckPWM_IsRunning()) { Stop(CC_PWM); return; }
    if (dt == 0U || dt > 20U) { Stop(CC_TIMEOUT); return; }
    check = ChargeStep(&loop, u2, i1, set, dt);
    if (check != CC_RUN) { Stop(check); return; }
    if (!BuckPWM_SetDuty(loop.duty)) { Stop(CC_PWM); return; }
    last_ms = now;
}

void Charge2015_Display(void)
{
    OLED_SetTextLine(2U, sizeof i1_points == sizeof i1_points[0] ? "I1 CAL: TEMP" :
                         state == CC_CAL ? "I1 CAL: ERROR" : "I1 CAL: FIT");
    static const char *const status[] = {
        "WAIT", "RUN", "ADC", "OV 24V", "OC", "REVERSE", "BUS",
        "PWM", "TIMEOUT", "BAD SET", "NO CURRENT", "D LIMIT", "I1 CAL ERROR"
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
