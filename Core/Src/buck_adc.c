
#include "buck_adc.h"
#include <math.h>

#define ADC_POLL_TIMEOUT_MS  2U
#define ADC_SEQUENCE_RANKS   BUCK_ADC_REGULAR_RANK_COUNT
#define ADC_CURRENT_SEQUENCE_RANKS 9U
#define ADC_MAX_RAW          4095U
#if defined(BUCK_OPEN_LOOP_TEST) && BUCK_OPEN_LOOP_TEST
#define OPEN_CURRENT_SYNC 1
#else
#define OPEN_CURRENT_SYNC 0
#endif
#if BUCK_ADC_OVERSAMPLE_RATIO == 64U
#define ADC_FRAME_MAX_MS     5U
#elif BUCK_ADC_OVERSAMPLE_RATIO == 16U
#define ADC_FRAME_MAX_MS     3U
#else
#define ADC_FRAME_MAX_MS     2U
#endif

volatile uint32_t adc_raw_plus, adc_raw_minus;
volatile uint32_t adc_input_raw_plus, adc_input_raw_minus;
volatile float adc_voltage_plus = NAN, adc_voltage_minus = NAN;
volatile float adc_voltage_diff = NAN, buck_output_voltage = NAN;
volatile float adc_input_voltage_plus = NAN, adc_input_voltage_minus = NAN;
volatile float adc_input_voltage_diff = NAN, buck_input_voltage = NAN;
volatile uint32_t adc_raw_valid, adc_sample_valid;
volatile uint32_t adc_error_code = BUCK_ADC_ERR_REFERENCE;
volatile uint32_t adc_input_sample_valid, adc_output_sample_valid;
volatile uint32_t adc_input_estimate_valid, adc_output_estimate_valid;
volatile uint32_t adc_input_error_code = BUCK_ADC_ERR_REFERENCE;
volatile uint32_t adc_output_error_code = BUCK_ADC_ERR_REFERENCE;
volatile uint32_t adc_hal_error, adc_last_hal_status, adc_failure_count;
volatile uint32_t adc_update_count, adc_last_sample_ms;
volatile uint32_t adc_clock_hz, adc_vrefbuf_csr;
volatile uint32_t adc_vrefbuf_ready, adc_vrefbuf_fault_csr;
volatile uint32_t adc_vrefbuf_startup_status = HAL_ERROR;
volatile float adc_reference_voltage = BUCK_ADC_REFERENCE_VOLTS;
volatile float adc_vdda_voltage = BUCK_ADC_VDDA_VOLTS;
volatile uint32_t adc_vrefint_raw, adc_vrefint_factory_raw, adc_reference_measured_valid;
volatile uint32_t adc_calfact[3] = {UINT32_MAX, UINT32_MAX, UINT32_MAX};
volatile uint32_t adc_vrefint_rejected;
static const uint32_t reference_ranks[] = {
    ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3, ADC_REGULAR_RANK_4,
    ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6, ADC_REGULAR_RANK_7, ADC_REGULAR_RANK_8,
    ADC_REGULAR_RANK_9, ADC_REGULAR_RANK_10
};
#define REF_RANKS (sizeof(reference_ranks) / sizeof(reference_ranks[0]))
volatile uint32_t adc_reference_confirmed = BUCK_ADC_REFERENCE_CONFIRMED;
volatile uint32_t adc_reference_hardware_confirmed = BUCK_ADC_REFERENCE_HARDWARE_CONFIRMED;
volatile uint32_t adc_current_raw[4];
volatile uint32_t adc_input_current_valid, adc_output_current_valid;
volatile uint32_t adc_input_current_error_code = BUCK_ADC_CURRENT_ERR_INIT;
volatile uint32_t adc_output_current_error_code = BUCK_ADC_CURRENT_ERR_INIT;
volatile uint32_t adc_current_sample_ms;
volatile float buck_input_current = NAN, buck_output_current = NAN;
/* Display-only outlier rejection. Control/fault readings retain all frames. */
static float display_batch[BUCK_ADC_SIGNAL_COUNT] = {NAN, NAN, NAN, NAN};
volatile float adc_input_current_diff = NAN, adc_output_current_diff = NAN;
volatile float buck_uncalibrated[BUCK_ADC_SIGNAL_COUNT] = {NAN, NAN, NAN, NAN};
/* Open-loop Iin, D=0.5, 2026-12-14. CH24 zero from two 300-frame
 * means (0.00715933 and 0.00681733 A). Fit gain through this zero.
 * CH24 (A): 0.17029967 0.211498 0.253091
 * Supply (A): 0.172    0.215    0.259
 * Higher currents have not been validated. */
#if defined(BUCK_OPEN_LOOP_TEST) && BUCK_OPEN_LOOP_TEST
#define BUCK_ADC_INPUT_CURRENT_INITIAL_GAIN 1.05221084f
#define BUCK_ADC_INPUT_CURRENT_ZERO_A  0.00698833f
#define BUCK_ADC_OUTPUT_CURRENT_ZERO_A BUCK_ADC_OUTPUT_CURRENT_BASE_ZERO_A
#if BUCK_PHASE_PROBE || CHARGE_2015
/* D=0.5 input display fit. Mean zero of two 300-frame runs before/after reset.
 * Fit gain through zero after subtracting the bias from (CH20 + CH38) / 0.32.
 * Raw: 0.19128125 0.33138750 0.41839583 0.62007292 0.80533958 0.91064792 1.05760833 1.44977083
 * Ref: 0.181      0.306      0.401      0.606      0.796      0.895      1.027      1.411 A */
#define INPUT_DISPLAY_ZERO_A 0.013785417f
#define INPUT_DISPLAY_GAIN   0.98927094f
#endif
#if BUCK_PHASE_PROBE
static const BuckADCCalibration input_display_cal = {
    .gain = INPUT_DISPLAY_GAIN, .offset = -INPUT_DISPLAY_GAIN * INPUT_DISPLAY_ZERO_A
};
#endif
#else
#define BUCK_ADC_INPUT_CURRENT_INITIAL_GAIN 1.0f
#define BUCK_ADC_INPUT_CURRENT_ZERO_A  0.0f
#define BUCK_ADC_OUTPUT_CURRENT_ZERO_A 0.0f
#endif
volatile BuckADCCalibration buck_calibration[BUCK_ADC_SIGNAL_COUNT] = {
    {1.0f, 0.0f}, {1.0f, 0.0f},
    {BUCK_ADC_INPUT_CURRENT_INITIAL_GAIN,
     -BUCK_ADC_INPUT_CURRENT_INITIAL_GAIN * BUCK_ADC_INPUT_CURRENT_ZERO_A},
#if CHARGE_2015
    /* Provisional I1 only. The I1 fit, when supplied, replaces both terms. */
    {INPUT_DISPLAY_GAIN, -INPUT_DISPLAY_GAIN * INPUT_DISPLAY_ZERO_A}
#else
    {1.0f, -BUCK_ADC_OUTPUT_CURRENT_ZERO_A}
#endif
};
volatile uint32_t buck_zero_calibration_pending, buck_zero_calibration_samples;
static double zero_sums[BUCK_ADC_SIGNAL_COUNT];
volatile BuckADCRawStats adc_input_stats[2];
volatile uint32_t adc_input_full_total[2], adc_input_zero_total[2];
volatile uint32_t adc_diagnostic_batches;
volatile BuckADCFirstInputRail adc_first_input_rail;

static ADC_HandleTypeDef hadc1;
static ADC_HandleTypeDef hadc2;
static ADC_HandleTypeDef hadc3;
static uint32_t adc_initialized;
static uint32_t adc_current_initialized;
static uint32_t adc_pwm_synchronized;
static uint32_t init_error;
static uint32_t first_rail_batch_active;
static uint32_t recovered_input_rail_streak;
static uint32_t adc_vrefint_initialized, adc_vrefint_last_ms, adc_vrefint_last_good_ms;

static float ApplyCalibration(BuckADCSignal signal, float raw)
{
    return buck_calibration[signal].gain * raw + buck_calibration[signal].offset;
}

HAL_StatusTypeDef BuckADC_StartZeroCalibration(uint32_t user_confirmed_zero)
{
    if (user_confirmed_zero != 1U || adc_initialized == 0U)
        return HAL_ERROR;
    for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index)
        zero_sums[index] = 0.0;
    buck_zero_calibration_samples = 0U;
    buck_zero_calibration_pending = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef BuckADC_SetCalibrationPoints(BuckADCSignal signal,
                                               const float *raw, const float *actual,
                                               uint32_t count)
{
    if (signal >= BUCK_ADC_SIGNAL_COUNT || raw == NULL || actual == NULL || count < 2U || count > 32U)
        return HAL_ERROR;
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (uint32_t index = 0U; index < count; ++index)
    {
        if (!isfinite(raw[index]) || !isfinite(actual[index])) return HAL_ERROR;
        const double x = raw[index], y = actual[index];
        sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    const double denominator = (double)count * sxx - sx * sx;
    if (denominator <= 1.0e-12) return HAL_ERROR;
    const double gain = ((double)count * sxy - sx * sy) / denominator;
    const double offset = (sy - gain * sx) / (double)count;
    if (!isfinite(gain) || !isfinite(offset) || gain <= 0.0 || gain > 2.0 || fabs(offset) > 100.0)
        return HAL_ERROR;
    buck_calibration[signal].gain = (float)gain;
    buck_calibration[signal].offset = (float)offset;
    return HAL_OK;
}

static void AccumulateZeroCalibration(void)
{
    if (buck_zero_calibration_pending == 0U)
        return;
    if (adc_raw_valid == 0U || adc_input_current_valid == 0U || adc_output_current_valid == 0U
        || (adc_error_code & ~(BUCK_ADC_ERR_REFERENCE | BUCK_ADC_ERR_NEGATIVE)) != 0U)
    {
        buck_zero_calibration_samples = 0U;
        for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index) zero_sums[index] = 0.0;
        return;
    }
    for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index)
    {
        if (!isfinite(buck_uncalibrated[index])) return;
        zero_sums[index] += (double)buck_uncalibrated[index];
    }
    if (++buck_zero_calibration_samples < 128U)
        return;
    for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index)
        buck_calibration[index].offset = (float)(-buck_calibration[index].gain *
                                                 zero_sums[index] / 128.0);
    buck_zero_calibration_pending = 0U;
}

/* One software-triggered scan, AutoWait and EOC per rank as on ADC1.
 * ES0430 2.7.9: discard first after idle. Also discard the end-of-scan
 * conversion. Remove one high and one low from the eight interior codes. */
static float ReadReferenceMean(void)
{
    uint32_t sum = 0U, low = ADC_MAX_RAW, high = 0U, i;
    uint32_t start = HAL_GetTick();
    if (HAL_ADC_Start(&hadc3) != HAL_OK)
        return NAN;
    for (i = 0U; i < REF_RANKS; ++i)
    {
        uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed >= ADC_POLL_TIMEOUT_MS ||
            HAL_ADC_PollForConversion(&hadc3, ADC_POLL_TIMEOUT_MS - elapsed) != HAL_OK)
            break;
        uint32_t flags = hadc3.Instance->ISR;
        uint32_t code = HAL_ADC_GetValue(&hadc3);
        if ((flags & ADC_FLAG_OVR) || (((flags & ADC_FLAG_EOS) != 0U) != (i + 1U == REF_RANKS)))
            break;
        if (i == 0U || i + 1U == REF_RANKS) continue;
        if (code == 0U || code >= ADC_MAX_RAW) break;
        if (code < low) low = code;
        if (code > high) high = code;
        sum += code;
    }
    if (HAL_ADC_Stop(&hadc3) != HAL_OK)
    {
        adc_vrefint_initialized = 0U;
        return NAN;
    }
    return i == REF_RANKS ? (float)(sum - low - high) / (float)(REF_RANKS - 4U) : NAN;
}

static void UpdateReferenceMeasurement(void)
{
    uint32_t now = HAL_GetTick();
    if (adc_reference_measured_valid && now - adc_vrefint_last_good_ms > 1000U)
    {
        adc_reference_measured_valid = 0U;
        adc_reference_voltage = BUCK_ADC_REFERENCE_VOLTS;
    }
    if (!adc_vrefint_initialized || now - adc_vrefint_last_ms < 100U) return;
    adc_vrefint_last_ms = now;
    float raw = ReadReferenceMean();
    const uint32_t factory = *VREFINT_CAL_ADDR;
    if (!isfinite(raw) || factory == 0U || factory >= ADC_MAX_RAW)
    {
        ++adc_vrefint_rejected;
        return;
    }
    const float measured = ((float)factory * (float)VREFINT_CAL_VREF) / (1000.0f * raw);
    if (!isfinite(measured) || measured < 2.0f || measured > adc_vdda_voltage
        || (BUCK_ADC_INTERNAL_REFERENCE_TEST && fabsf(measured - BUCK_ADC_REFERENCE_VOLTS) > 0.125f))
    {
        ++adc_vrefint_rejected;
        return;
    }
    adc_vrefint_raw = (uint32_t)(raw + 0.5f);
    adc_vrefint_factory_raw = factory;
    adc_reference_voltage = adc_reference_measured_valid
        ? adc_reference_voltage + 0.25f * (measured - adc_reference_voltage) : measured;
    adc_reference_measured_valid = 1U;
    adc_vrefint_last_good_ms = HAL_GetTick();
}

static void IncrementDiagnostic(volatile uint32_t *count)
{
    if (*count != UINT32_MAX) ++*count;
}

static void BeginInputDiagnosticBatch(void)
{
    first_rail_batch_active = 0U;
    IncrementDiagnostic(&adc_diagnostic_batches);
    for (uint32_t channel = 0U; channel < 2U; ++channel)
        adc_input_stats[channel] = (BuckADCRawStats){ADC_MAX_RAW, 0U, 0U, 0U, 0U};
}

static void RecordInputFrame(const uint32_t values[5], const uint32_t rank_raw[ADC_SEQUENCE_RANKS],
                             uint32_t frame_number)
{
    for (uint32_t channel = 0U; channel < 2U; ++channel)
    {
        volatile BuckADCRawStats *stats = &adc_input_stats[channel];
        uint32_t raw = values[channel];
        if (raw < stats->minimum) stats->minimum = raw;
        if (raw > stats->maximum) stats->maximum = raw;
        ++stats->samples;
        if (raw == 0U)
        {
            ++stats->zero_count;
            IncrementDiagnostic(&adc_input_zero_total[channel]);
        }
        if (raw == ADC_MAX_RAW)
        {
            ++stats->full_count;
            IncrementDiagnostic(&adc_input_full_total[channel]);
        }
    }
    uint32_t endpoint_mask = 0U;
    if (values[0] == 0U) endpoint_mask |= 1U << 0;
    if (values[0] == ADC_MAX_RAW) endpoint_mask |= 1U << 1;
    if (values[1] == 0U) endpoint_mask |= 1U << 2;
    if (values[1] == ADC_MAX_RAW) endpoint_mask |= 1U << 3;
    if (!adc_first_input_rail.valid && endpoint_mask != 0U)
    {
        adc_first_input_rail.timestamp_ms = HAL_GetTick();
        adc_first_input_rail.batch_number = adc_diagnostic_batches;
        adc_first_input_rail.frame_number = frame_number;
        adc_first_input_rail.endpoint_mask = endpoint_mask;
        for (uint32_t channel = 0U; channel < 4U; ++channel)
            adc_first_input_rail.raw[channel] = values[channel];
        adc_first_input_rail.input_plus_confirm = values[4];
        for (uint32_t rank = 0U; rank < ADC_SEQUENCE_RANKS; ++rank)
            adc_first_input_rail.rank_raw[rank] = rank_raw[rank];
        adc_first_input_rail.hal_status = HAL_BUSY;
        first_rail_batch_active = 1U;
        adc_first_input_rail.valid = 1U;
    }
    if (first_rail_batch_active)
        for (uint32_t channel = 0U; channel < 2U; ++channel)
            adc_first_input_rail.input_stats[channel] = adc_input_stats[channel];
}

static void FinishInputDiagnosticBatch(HAL_StatusTypeDef status, uint32_t error)
{
    if (first_rail_batch_active)
    {
        adc_first_input_rail.hal_status = (uint32_t)status;
        adc_first_input_rail.error_code = error;
    }
}

static void InvalidateVoltages(void)
{
    adc_sample_valid = 0U;
    adc_input_sample_valid = 0U;
    adc_output_sample_valid = 0U;
    adc_input_estimate_valid = 0U;
    adc_output_estimate_valid = 0U;
    adc_voltage_plus = NAN;
    adc_voltage_minus = NAN;
    adc_voltage_diff = NAN;
    buck_output_voltage = NAN;
    adc_input_voltage_plus = NAN;
    adc_input_voltage_minus = NAN;
    adc_input_voltage_diff = NAN;
    buck_input_voltage = NAN;
}

static HAL_StatusTypeDef Fail(uint32_t reason, HAL_StatusTypeDef status)
{
    adc_raw_valid = 0U;
    InvalidateVoltages();
    adc_error_code |= reason;
    adc_input_error_code |= adc_error_code;
    adc_output_error_code |= adc_error_code;
    adc_last_hal_status = (uint32_t)status;
    adc_hal_error = HAL_ADC_GetError(&hadc1);
    ++adc_failure_count;
    return status;
}

static uint32_t ReferenceScaleUsable(void)
{
    float ref = adc_reference_voltage;
    float supply = adc_vdda_voltage;
    /* This board plans 3.3 V VDDA. Below 2.4 V the analog input switch
     * booster needs separate configuration, which we do not guess/change.
     * Require a confirmed supply in the supported range before conversion. */
    float minimum_supply = BUCK_ADC_INTERNAL_REFERENCE_TEST ? 2.8f : 2.4f;
    return isfinite(ref) && isfinite(supply) && supply >= minimum_supply
        && supply <= 3.6f && ref >= 2.0f && ref <= supply;
}

static uint32_t ReferenceValid(void)
{
    return adc_reference_confirmed == 1U && ReferenceScaleUsable()
        && (!BUCK_ADC_INTERNAL_REFERENCE_TEST || adc_reference_hardware_confirmed == 1U);
}

static uint32_t ReferenceModeHealthy(void)
{
    adc_vrefbuf_csr = VREFBUF->CSR;
#if BUCK_ADC_INTERNAL_REFERENCE_TEST
    uint32_t mask = VREFBUF_CSR_ENVR | VREFBUF_CSR_HIZ | VREFBUF_CSR_VRR | VREFBUF_CSR_VRS;
    return (adc_vrefbuf_csr & mask)
        == (VREFBUF_CSR_ENVR | VREFBUF_CSR_VRR | SYSCFG_VREFBUF_VOLTAGE_SCALE1);
#else
    return (adc_vrefbuf_csr & (VREFBUF_CSR_ENVR | VREFBUF_CSR_HIZ)) == VREFBUF_CSR_HIZ;
#endif
}

static HAL_StatusTypeDef ReferenceFault(uint32_t reason, HAL_StatusTypeDef status)
{
    adc_vrefbuf_fault_csr = VREFBUF->CSR;
#if BUCK_ADC_INTERNAL_REFERENCE_TEST
    HAL_SYSCFG_DisableVREFBUF();
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_ENABLE);
#endif
    adc_vrefbuf_csr = VREFBUF->CSR;
    adc_vrefbuf_ready = 0U;
    adc_initialized = 0U;
    init_error = reason;
    return Fail(reason, status);
}

static HAL_StatusTypeDef InitializeReference(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    adc_vrefbuf_ready = 0U;
    HAL_SYSCFG_DisableVREFBUF();
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_ENABLE);
#if BUCK_ADC_INTERNAL_REFERENCE_TEST
    if (!isfinite(adc_vdda_voltage) || adc_vdda_voltage < 2.8f || adc_vdda_voltage > 3.6f)
        return ReferenceFault(BUCK_ADC_ERR_REFERENCE_MODE, HAL_ERROR);

    HAL_SYSCFG_VREFBUF_VoltageScalingConfig(SYSCFG_VREFBUF_VOLTAGE_SCALE1);
    HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_DISABLE);
    /* Installed HAL waits for VRR, bounded by its 10 ms timeout. */
    HAL_StatusTypeDef status = HAL_SYSCFG_EnableVREFBUF();
    adc_vrefbuf_startup_status = (uint32_t)status;
    if (status != HAL_OK)
        return ReferenceFault(BUCK_ADC_ERR_VREFBUF_READY, status);
    if (!ReferenceModeHealthy())
    {
        adc_vrefbuf_startup_status = HAL_ERROR;
        uint32_t reason = (adc_vrefbuf_csr & VREFBUF_CSR_VRR) == 0U
            ? BUCK_ADC_ERR_VREFBUF_READY : BUCK_ADC_ERR_REFERENCE_MODE;
        return ReferenceFault(reason, HAL_ERROR);
    }
    /* Bench startup only; VRR does not certify the unknown capacitor. */
    HAL_Delay(1U);
    if (!ReferenceModeHealthy())
        return ReferenceFault(BUCK_ADC_ERR_VREFBUF_READY, HAL_ERROR);
    adc_vrefbuf_ready = 1U;
#else
    if (!ReferenceModeHealthy())
        return ReferenceFault(BUCK_ADC_ERR_REFERENCE_MODE, HAL_ERROR);
    adc_vrefbuf_startup_status = HAL_OK;
#endif
    return HAL_OK;
}

static void InitializeCurrentADC(GPIO_InitTypeDef *gpio,
                                 const ADC_ChannelConfTypeDef *voltage_channel)
{
    static const uint32_t current_channels[ADC_CURRENT_SEQUENCE_RANKS] = {
        ADC_CHANNEL_14, ADC_CHANNEL_14, ADC_CHANNEL_14,
        ADC_CHANNEL_13, ADC_CHANNEL_13,
        ADC_CHANNEL_11, ADC_CHANNEL_11,
        ADC_CHANNEL_12, ADC_CHANNEL_12
    };
    static const uint32_t current_ranks[ADC_CURRENT_SEQUENCE_RANKS] = {
        ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2,
        ADC_REGULAR_RANK_3, ADC_REGULAR_RANK_4,
        ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6,
        ADC_REGULAR_RANK_7, ADC_REGULAR_RANK_8,
        ADC_REGULAR_RANK_9
    };
    ADC_ChannelConfTypeDef channel = *voltage_channel;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /* PA5 is also the board LED pin. The user's AMC1200 connection takes
     * ownership of it as an analog input while this firmware is running. */
    gpio->Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, gpio);
    gpio->Pin = GPIO_PIN_11 | GPIO_PIN_2;
    HAL_GPIO_Init(GPIOB, gpio);
    gpio->Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOC, gpio);

    hadc2.Instance = ADC2;
    hadc2.Init = hadc1.Init;
    hadc2.Init.NbrOfConversion = ADC_CURRENT_SEQUENCE_RANKS;
    if (HAL_ADC_Init(&hadc2) != HAL_OK
        || HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
    {
        adc_input_current_error_code = BUCK_ADC_CURRENT_ERR_INIT;
        adc_output_current_error_code = BUCK_ADC_CURRENT_ERR_INIT;
        adc_current_initialized = 0U;
        return;
    }

    adc_calfact[1] = HAL_ADCEx_Calibration_GetValue(&hadc2, ADC_SINGLE_ENDED);
    for (uint32_t rank = 0U; rank < ADC_CURRENT_SEQUENCE_RANKS; ++rank)
    {
        channel.Channel = current_channels[rank];
        channel.Rank = current_ranks[rank];
        channel.SamplingTime = BUCK_ADC_CURRENT_SAMPLE_TIME;
        if (HAL_ADC_ConfigChannel(&hadc2, &channel) != HAL_OK)
        {
            adc_input_current_error_code = BUCK_ADC_CURRENT_ERR_INIT;
            adc_output_current_error_code = BUCK_ADC_CURRENT_ERR_INIT;
            adc_current_initialized = 0U;
            return;
        }
    }
    adc_input_current_error_code = 0U;
    adc_output_current_error_code = 0U;
    adc_current_initialized = 1U;
}

HAL_StatusTypeDef BuckADC_Init(void)
{
    RCC_PeriphCLKInitTypeDef clock = {0};
    GPIO_InitTypeDef gpio = {0};
    ADC_MultiModeTypeDef multimode = {0};
    ADC_ChannelConfTypeDef channel = {0};
    static const uint32_t ranks[ADC_SEQUENCE_RANKS] = {
        ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3,
        ADC_REGULAR_RANK_4, ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6,
        ADC_REGULAR_RANK_7, ADC_REGULAR_RANK_8, ADC_REGULAR_RANK_9,
        ADC_REGULAR_RANK_10, ADC_REGULAR_RANK_11
    };
    static const uint32_t channels[ADC_SEQUENCE_RANKS] = {
        ADC_CHANNEL_1, ADC_CHANNEL_1, ADC_CHANNEL_1, ADC_CHANNEL_1, ADC_CHANNEL_1,
        ADC_CHANNEL_2, ADC_CHANNEL_2,
        ADC_CHANNEL_3, ADC_CHANNEL_3,
        ADC_CHANNEL_4, ADC_CHANNEL_4
    };
    HAL_StatusTypeDef status;

    /* One owner/one initialization: never reset the shared ADC12 block. */
    if (adc_initialized != 0U)
    {
        return HAL_OK;
    }
    recovered_input_rail_streak = 0U;
    adc_error_code = ReferenceValid() ? 0U : BUCK_ADC_ERR_REFERENCE;
    adc_input_error_code = adc_error_code;
    adc_output_error_code = adc_error_code;
    adc_raw_valid = 0U;
    InvalidateVoltages();
    hadc1.Instance = ADC1;

    status = InitializeReference();
    if (status != HAL_OK) return status;
    clock.PeriphClockSelection = RCC_PERIPHCLK_ADC12 | RCC_PERIPHCLK_ADC345;
    clock.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
    clock.Adc345ClockSelection = RCC_ADC345CLKSOURCE_SYSCLK;
    status = HAL_RCCEx_PeriphCLKConfig(&clock);
    if (status != HAL_OK)
    {
        init_error = BUCK_ADC_ERR_CLOCK;
        return Fail(init_error, status);
    }
    __HAL_RCC_ADC12_CLK_ENABLE();
    __HAL_RCC_ADC345_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    adc_clock_hz = HAL_RCC_GetSysClockFreq() / 8U; /* 168 MHz / 8 = 21 MHz */
    if (adc_clock_hz == 0U || adc_clock_hz > 42000000U)
    {
        init_error = BUCK_ADC_ERR_CLOCK;
        return Fail(init_error, HAL_ERROR);
    }
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.GainCompensation = 0U;
    hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    /* Hold each rank until DR is read so polling cannot overrun the scan. */
    hadc1.Init.LowPowerAutoWait = ENABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = ADC_SEQUENCE_RANKS;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.OversamplingMode = BUCK_ADC_OVERSAMPLE_RATIO == 0U ? DISABLE : ENABLE;
#if BUCK_ADC_OVERSAMPLE_RATIO == 16U
    hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
    hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
#elif BUCK_ADC_OVERSAMPLE_RATIO == 64U
    hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_64;
    hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_6;
#endif
#if BUCK_ADC_OVERSAMPLE_RATIO != 0U
    hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
    hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
#endif
    /* The installed G4 HAL exits deep-power-down, enables the ADC internal
     * regulator and waits tADCVREG_STUP here. This is NOT VREFBUF. */
    status = HAL_ADC_Init(&hadc1);
    if (status != HAL_OK)
    {
        init_error = BUCK_ADC_ERR_INIT;
        return Fail(init_error, status);
    }
    multimode.Mode = ADC_MODE_INDEPENDENT;
    status = HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode);
    if (status != HAL_OK)
    {
        init_error = BUCK_ADC_ERR_INIT;
        return Fail(init_error, status);
    }
    status = HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    if (status != HAL_OK)
    {
        init_error = BUCK_ADC_ERR_CALIBRATION;
        return Fail(init_error, status);
    }
    adc_calfact[0] = HAL_ADCEx_Calibration_GetValue(&hadc1, ADC_SINGLE_ENDED);
    channel.SamplingTime = BUCK_ADC_VOLTAGE_SAMPLE_TIME;
    channel.SingleDiff = ADC_SINGLE_ENDED;
    channel.OffsetNumber = ADC_OFFSET_NONE;
    channel.Offset = 0U;
    /* ES0430 2.7.8/2.7.9: discard the first conversion after a >1 ms idle gap,
     * then keep first-of-pair results and discard each pair's second result.
     * PA0 has a second accepted result to confirm an isolated rail sample:
     * IN+(dummy), IN+(primary), IN+(discard), IN+(confirm), IN+(discard),
     * then two conversions each for IN-, OUT+, and OUT-. */
    for (uint32_t rank = 0U; rank < ADC_SEQUENCE_RANKS; ++rank)
    {
        channel.Channel = channels[rank];
        channel.Rank = ranks[rank];
        status = HAL_ADC_ConfigChannel(&hadc1, &channel);
        if (status != HAL_OK)
        {
            init_error = BUCK_ADC_ERR_CHANNEL;
            return Fail(init_error, status);
        }
    }
    /* Exceeds the calibration-to-enable minimum (4 ADC cycles) at 21 MHz.
     * Startup only, in main context; SysTick must already be running. */
    HAL_Delay(1U);
    init_error = 0U;
    adc_initialized = 1U;
    adc_pwm_synchronized = 0U;
    InitializeCurrentADC(&gpio, &channel);
#if OPEN_CURRENT_SYNC
    /* PB11 is also ADC1_IN14. Its sample time is independent of the
     * ADC1 voltage ranks (channels 1..4). Keep both input apertures equal. */
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_14, BUCK_ADC_CURRENT_SAMPLE_TIME);
#endif
    /* ADC3 owns VREFINT; it is independent of ADC1/2 scan order and trigger. */
    hadc3.Instance = ADC3;
    hadc3.Init = hadc1.Init;
    hadc3.Init.NbrOfConversion = REF_RANKS;
    hadc3.Init.OversamplingMode = DISABLE;
    hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    ADC_ChannelConfTypeDef reference_channel = channel;
    reference_channel.Channel = ADC_CHANNEL_VREFINT;
    reference_channel.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
    if (HAL_ADC_Init(&hadc3) == HAL_OK
        && HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) == HAL_OK)
    {
        adc_calfact[2] = HAL_ADCEx_Calibration_GetValue(&hadc3, ADC_SINGLE_ENDED);
        uint32_t rank;
        for (rank = 0U; rank < REF_RANKS; ++rank)
        {
            reference_channel.Rank = reference_ranks[rank];
            if (HAL_ADC_ConfigChannel(&hadc3, &reference_channel) != HAL_OK) break;
        }
        adc_vrefint_initialized = (rank == REF_RANKS);
    }
    adc_last_hal_status = HAL_OK;
    return HAL_OK;
}

#if CHARGE_2015
void BuckADC_EndChargeSync(void)
{
    /* Called between completed batches only, after disabling TIM1. */
    if (!adc_pwm_synchronized) return;
    CLEAR_BIT(ADC1->CFGR, ADC_CFGR_EXTEN_Msk | ADC_CFGR_EXTSEL_Msk);
    CLEAR_BIT(ADC2->CFGR, ADC_CFGR_EXTEN_Msk | ADC_CFGR_EXTSEL_Msk);
    adc_pwm_synchronized = 0U;
}
#endif

HAL_StatusTypeDef BuckADC_UsePWMSynchronizedTrigger(void)
{
    if (adc_initialized == 0U) return HAL_ERROR;
    if (adc_pwm_synchronized != 0U) return HAL_OK;
    if ((READ_BIT(hadc1.Instance->CR, ADC_CR_ADSTART | ADC_CR_ADSTP)) != 0U)
        return HAL_BUSY;

    /* TIM1 CH4 produces one trigger per PWM cycle in a quiet phase. */
    MODIFY_REG(hadc1.Instance->CFGR,
               ADC_CFGR_EXTSEL_Msk | ADC_CFGR_EXTEN_Msk,
               ADC_EXTERNALTRIG_T1_TRGO2 | ADC_EXTERNALTRIGCONVEDGE_RISING);
    if (adc_current_initialized != 0U)
        MODIFY_REG(hadc2.Instance->CFGR,
                   ADC_CFGR_EXTSEL_Msk | ADC_CFGR_EXTEN_Msk,
                   ADC_EXTERNALTRIG_T1_TRGO2 | ADC_EXTERNALTRIGCONVEDGE_RISING);
    adc_pwm_synchronized = 1U;
    return HAL_OK;
}

static HAL_StatusTypeDef ReadFrame(uint32_t values[5], uint32_t rank_raw[ADC_SEQUENCE_RANKS],
                                   uint32_t *reason)
{
    uint32_t started = HAL_GetTick();
    HAL_StatusTypeDef status = HAL_ADC_Start(&hadc1);
    if (status != HAL_OK)
    {
        *reason = BUCK_ADC_ERR_START;
    }
    for (uint32_t rank = 0U; status == HAL_OK && rank < ADC_SEQUENCE_RANKS; ++rank)
    {
        status = HAL_ADC_PollForConversion(&hadc1, ADC_POLL_TIMEOUT_MS);
        if (status != HAL_OK)
        {
            *reason = status == HAL_TIMEOUT ? BUCK_ADC_ERR_TIMEOUT
                                           : BUCK_ADC_ERR_CONVERSION;
            break;
        }
        uint32_t flags = hadc1.Instance->ISR;
        if ((flags & ADC_FLAG_OVR) != 0U)
        {
            *reason = BUCK_ADC_ERR_OVERRUN;
            status = HAL_ERROR;
            break;
        }
        /* AutoWait leaves EOS/EOC set until the DR read. Verify rank order. */
        if (((flags & ADC_FLAG_EOS) != 0U) != (rank == ADC_SEQUENCE_RANKS - 1U))
        {
            *reason = BUCK_ADC_ERR_SEQUENCE;
            status = HAL_ERROR;
            break;
        }
        uint32_t value = HAL_ADC_GetValue(&hadc1);
        rank_raw[rank] = value;
        /* Keep first-of-pair ranks 2/4/6/8/10. Rank 4 is PA0's backup. */
        switch (rank)
        {
            case 1U: values[0] = value; break; /* PA0 primary */
            case 3U: values[4] = value; break; /* PA0 confirmation */
            case 5U: values[1] = value; break; /* PA1 */
            case 7U: values[2] = value; break; /* PA2 */
            case 9U: values[3] = value; break; /* PA3 */
            default: break;
        }
        if (value > ADC_MAX_RAW)
        {
            *reason = BUCK_ADC_ERR_CONVERSION;
            status = HAL_ERROR;
            break;
        }
    }
    /* Always stop/disable, including on errors. A failed stop latches the
     * module unusable until explicit reinitialization/reset, avoiding an
     * untrusted sequencer restart. */
    HAL_StatusTypeDef stopped = HAL_ADC_Stop(&hadc1);
    if (stopped != HAL_OK)
    {
        *reason |= BUCK_ADC_ERR_STOP;
        adc_initialized = 0U;
        init_error = BUCK_ADC_ERR_STOP;
        status = stopped;
    }
    if (status == HAL_OK && (uint32_t)(HAL_GetTick() - started) >= ADC_FRAME_MAX_MS)
    {
        *reason = BUCK_ADC_ERR_STALE; /* Reject a debugger-stalled sequence. */
        status = HAL_TIMEOUT;
    }
    return status;
}

#if OPEN_CURRENT_SYNC
/* No regular group is active here. TIM1 TRGO2 clocks both injected
 * sequencers. ES0430 2.7.8: repeat each channel and keep the first rank.
 * AutoWait holds the injected results until JEOS is cleared. */
static HAL_StatusTypeDef ReadCurrentEdge(uint32_t output_channel, uint32_t edge[3],
                                         uint32_t *reason)
{
    const uint32_t trigger = LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2;
    ADC1->JSQR = trigger | (1U << ADC_JSQR_JL_Pos)
        | (14U << ADC_JSQR_JSQ1_Pos) | (14U << ADC_JSQR_JSQ2_Pos);
    ADC2->JSQR = trigger | (3U << ADC_JSQR_JL_Pos)
        | (13U << ADC_JSQR_JSQ1_Pos) | (13U << ADC_JSQR_JSQ2_Pos)
        | (output_channel << ADC_JSQR_JSQ3_Pos) | (output_channel << ADC_JSQR_JSQ4_Pos);
    /* Arm the longer scan first. If the trigger splits the two starts,
     * ADC1 cannot have completed when ADC2 finishes. Reject that pair. */
    uint32_t start = HAL_GetTick();
    HAL_StatusTypeDef status = HAL_ADCEx_InjectedStart(&hadc2);
    if (status == HAL_OK) status = HAL_ADCEx_InjectedStart(&hadc1);
    if (status == HAL_OK)
    {
        while ((ADC2->ISR & ADC_ISR_JEOS) == 0U)
        {
            if (HAL_GetTick() - start >= ADC_POLL_TIMEOUT_MS)
            {
                status = HAL_TIMEOUT;
                break;
            }
        }
        if (status == HAL_OK && ((ADC1->ISR & ADC_ISR_JEOS) == 0U
            || ((ADC1->ISR | ADC2->ISR) & (ADC_ISR_JQOVF | ADC_ISR_OVR)) != 0U))
        {
            *reason |= BUCK_ADC_CURRENT_ERR_SEQUENCE;
            status = HAL_ERROR;
        }
        if (status == HAL_OK)
        {
            edge[0] = ADC1->JDR1; /* PB11 */
            edge[1] = ADC2->JDR1; /* PA5 */
            edge[2] = ADC2->JDR3; /* PC5 or PB2 */
        }
    }
    HAL_StatusTypeDef stop1 = HAL_ADCEx_InjectedStop(&hadc1);
    HAL_StatusTypeDef stop2 = HAL_ADCEx_InjectedStop(&hadc2);
    if (stop1 != HAL_OK || stop2 != HAL_OK)
    {
        if (stop1 != HAL_OK)
        {
            adc_initialized = 0U;
            init_error = BUCK_ADC_ERR_STOP;
        }
        adc_current_initialized = 0U;
        status = HAL_ERROR;
    }
    if (status != HAL_OK)
        *reason |= status == HAL_TIMEOUT ? BUCK_ADC_CURRENT_ERR_TIMEOUT : BUCK_ADC_CURRENT_ERR_SAMPLE;
    return status;
}

#if BUCK_PHASE_PROBE
volatile float adc_input_low_phase_diff = NAN;
volatile float adc_output_low_phase_diff = NAN;

/* CH4 is preloaded. Wait for a natural wrap, never force a TIM1 update. */
static int WaitForPhaseLatch(void)
{
    uint32_t start = HAL_GetTick(), previous = TIM1->CNT;
    do {
        uint32_t now = TIM1->CNT;
        if (now < previous) return 1;
        previous = now;
    } while (HAL_GetTick() - start < ADC_POLL_TIMEOUT_MS);
    return 0;
}

static float ProbeLowPhase(float reference)
{
    uint32_t period = TIM1->ARR + 1U, high = TIM1->CCR4;
    if (TIM1->CCR3 * 2U != period || !high || high >= period / 2U ||
        !(TIM1->CR1 & TIM_CR1_CEN) || !(TIM1->CCMR2 & TIM_CCMR2_OC4PE))
        return NAN;

    /* Only move the internal ADC event. Never write the CH3/CH3N duty.
     * Match the alternating ADC2 channel history of ReadCurrentPair. */
    TIM1->CCR4 = high + period / 2U;
    uint32_t reason = 0U, edge[3];
    int32_t sum = 0, out_sum = 0;
    int out_ok = 1;
    int ok = WaitForPhaseLatch();
    for (uint32_t i = 0; ok && i < 8U; ++i)
    {
        uint32_t minus = (i ^ (i >> 1)) & 1U;
        if (ReadCurrentEdge(11U + minus, edge, &reason) != HAL_OK ||
            !edge[0] || !edge[1] || edge[0] >= ADC_MAX_RAW || edge[1] >= ADC_MAX_RAW)
            ok = 0;
        else
        {
            sum += (int32_t)edge[0] - (int32_t)edge[1];
            if (!edge[2] || edge[2] >= ADC_MAX_RAW) out_ok = 0;
            out_sum += minus ? -(int32_t)edge[2] : (int32_t)edge[2];
        }
    }
    TIM1->CCR4 = high;
    if (!WaitForPhaseLatch() || !ok) return NAN;
    if (out_ok) adc_output_low_phase_diff = (float)out_sum * reference / (4.0f * ADC_MAX_RAW);
    return (float)sum * reference / (8.0f * ADC_MAX_RAW);
}
#endif

static HAL_StatusTypeDef ReadCurrentPair(uint32_t sample, uint32_t values[4],
                                         uint32_t *reason, uint32_t *input_rail)
{
    uint32_t edge[2][3];
    /* Discard the first sequence after the idle interval (ES0430 2.7.9). */
    if (sample == 0U && ReadCurrentEdge(11U, edge[0], reason) != HAL_OK)
        return HAL_ERROR;
    /* PC5 and PB2 only have ADC2. Use identical rank/time on successive
     * triggers, alternating +/- then -/+ to balance linear drift. */
    for (uint32_t i = 0; i < 2U; ++i)
    {
        uint32_t side = (sample & 1U) ^ i;
        if (ReadCurrentEdge(11U + side, edge[side], reason) != HAL_OK)
            return HAL_ERROR;
        values[2U + side] = edge[side][2];
        for (uint32_t pin = 0; pin < 2U; ++pin)
            if (edge[side][pin] == 0U || edge[side][pin] >= ADC_MAX_RAW)
                *input_rail = 1U;
    }
    /* Keep both counts until the batch conversion to volts. */
    values[0] = edge[0][0] + edge[1][0];
    values[1] = edge[0][1] + edge[1][1];
    return HAL_OK;
}
#endif

static HAL_StatusTypeDef ReadCurrentFrame(uint32_t values[4], uint32_t *reason)
{
    HAL_StatusTypeDef status = HAL_ADC_Start(&hadc2);
    if (status != HAL_OK)
        *reason = BUCK_ADC_CURRENT_ERR_SAMPLE;

    for (uint32_t rank = 0U; status == HAL_OK && rank < ADC_CURRENT_SEQUENCE_RANKS; ++rank)
    {
        status = HAL_ADC_PollForConversion(&hadc2, ADC_POLL_TIMEOUT_MS);
        if (status != HAL_OK)
        {
            *reason = status == HAL_TIMEOUT ? BUCK_ADC_CURRENT_ERR_TIMEOUT
                                            : BUCK_ADC_CURRENT_ERR_SAMPLE;
            break;
        }
        uint32_t flags = hadc2.Instance->ISR;
        if ((flags & ADC_FLAG_OVR) != 0U)
        {
            *reason = BUCK_ADC_CURRENT_ERR_OVERRUN;
            status = HAL_ERROR;
            break;
        }
        if (((flags & ADC_FLAG_EOS) != 0U) != (rank == ADC_CURRENT_SEQUENCE_RANKS - 1U))
        {
            *reason = BUCK_ADC_CURRENT_ERR_SEQUENCE;
            status = HAL_ERROR;
            break;
        }
        uint32_t value = HAL_ADC_GetValue(&hadc2);
        if (rank > 0U && (rank & 1U) != 0U)
            values[(rank - 1U) / 2U] = value;
        if (value > ADC_MAX_RAW)
        {
            *reason = BUCK_ADC_CURRENT_ERR_SAMPLE;
            status = HAL_ERROR;
            break;
        }
    }

    HAL_StatusTypeDef stopped = HAL_ADC_Stop(&hadc2);
    if (stopped != HAL_OK)
    {
        *reason |= BUCK_ADC_CURRENT_ERR_SAMPLE;
        status = stopped;
    }
    if (status != HAL_OK)
        adc_current_initialized = 0U; /* Display-only channel; keep voltage PID alive. */
    return status;
}

HAL_StatusTypeDef BuckADC_ReadVoltage(void)
{
    uint32_t batch_started = HAL_GetTick();
    uint32_t sums[4] = {0U};
    uint32_t current_sums[4] = {0U};
    int32_t display_diff_sum[BUCK_ADC_SIGNAL_COUNT] = {0};
    int32_t display_diff_max[BUCK_ADC_SIGNAL_COUNT] = {INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN};
    uint32_t current_frames = 0U;
    uint32_t current_input_rail = 0U, current_output_rail = 0U;
    uint32_t current_read_error = 0U;
    uint32_t reason = 0U, input_rail = 0U, output_rail = 0U;
    uint32_t recovered_input_rail = 0U;
    BeginInputDiagnosticBatch();
    adc_raw_valid = 0U;
    InvalidateVoltages();
#if OPEN_CURRENT_SYNC && BUCK_PHASE_PROBE
    adc_input_low_phase_diff = NAN;
    adc_output_low_phase_diff = NAN;
#endif
    adc_error_code = ReferenceValid() ? 0U : BUCK_ADC_ERR_REFERENCE;
    adc_input_error_code = adc_error_code;
    adc_output_error_code = adc_error_code;
    adc_input_current_valid = 0U;
    adc_output_current_valid = 0U;
    buck_input_current = NAN;
    buck_output_current = NAN;
    adc_input_current_diff = NAN;
    adc_output_current_diff = NAN;
    for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index)
    {
        buck_uncalibrated[index] = NAN;
        display_batch[index] = NAN;
    }
    if (adc_current_initialized != 0U)
    {
        adc_input_current_error_code = 0U;
        adc_output_current_error_code = 0U;
    }
    if (adc_initialized == 0U)
    {
        return Fail(init_error | BUCK_ADC_ERR_INIT, HAL_ERROR);
    }
    if (!ReferenceModeHealthy())
        return ReferenceFault(BUCK_ADC_ERR_VREFBUF_READY, HAL_ERROR);
    /* Freeze the reference used by this complete ADC1/ADC2 batch. */
    UpdateReferenceMeasurement();
    const float batch_reference_voltage = adc_reference_voltage;
    const uint32_t input_count_scale = OPEN_CURRENT_SYNC && adc_pwm_synchronized ? 2U : 1U;
    for (uint32_t sample = 0U; sample < BUCK_ADC_AVERAGE_COUNT; ++sample)
    {
        uint32_t values[5] = {0U};
        uint32_t rank_raw[ADC_SEQUENCE_RANKS] = {0U};
        HAL_StatusTypeDef status = ReadFrame(values, rank_raw, &reason);
        if (status != HAL_OK)
        {
            FinishInputDiagnosticBatch(status, reason | adc_error_code | input_rail | output_rail);
            return Fail(reason, status);
        }
        if (adc_current_initialized != 0U)
        {
            uint32_t current_values[4] = {0U};
            uint32_t current_reason = 0U;
            HAL_StatusTypeDef current_status;
#if OPEN_CURRENT_SYNC
            if (adc_pwm_synchronized)
                current_status = ReadCurrentPair(sample, current_values, &current_reason, &current_input_rail);
            else
#endif
                current_status = ReadCurrentFrame(current_values, &current_reason);
            if (adc_initialized == 0U)
            {
                FinishInputDiagnosticBatch(HAL_ERROR, BUCK_ADC_ERR_STOP);
                return Fail(BUCK_ADC_ERR_STOP, HAL_ERROR);
            }
            if (current_status == HAL_OK)
            {
                ++current_frames;
#if !OPEN_CURRENT_SYNC
                int32_t output_diff = (int32_t)current_values[2] - (int32_t)current_values[3];
                display_diff_sum[BUCK_ADC_OUTPUT_CURRENT] += output_diff;
                if (output_diff > display_diff_max[BUCK_ADC_OUTPUT_CURRENT])
                    display_diff_max[BUCK_ADC_OUTPUT_CURRENT] = output_diff;
#endif
                for (uint32_t index = 0U; index < 4U; ++index)
                {
                    current_sums[index] += current_values[index];
                    if ((index >= 2U || input_count_scale == 1U)
                        && (current_values[index] == 0U || current_values[index] == ADC_MAX_RAW))
                    {
                        if (index < 2U) current_input_rail = 1U;
                        else current_output_rail = 1U;
                    }
                }
            }
            else
            {
                current_read_error |= current_reason;
                /* A failed current scan invalidates current
                 * readouts but must never reject good ADC1 voltage feedback. */
            }
        }
        RecordInputFrame(values, rank_raw, sample + 1U);
        /* Confirm a clipped PA0 primary sample once per batch. Repeated or
         * clipped confirmation values still invalidate VIN and stop PID. */
        uint32_t input_plus = values[0];
        if (input_plus == 0U || input_plus == ADC_MAX_RAW)
        {
            uint32_t confirm = values[4];
            if (confirm == 0U || confirm == ADC_MAX_RAW || recovered_input_rail != 0U)
                input_rail = BUCK_ADC_ERR_RAIL;
            else
            {
                input_plus = confirm;
                recovered_input_rail = 1U;
            }
        }
        if (values[1] == 0U || values[1] == ADC_MAX_RAW) input_rail = BUCK_ADC_ERR_RAIL;
        if (values[2] == 0U || values[2] == ADC_MAX_RAW
            || values[3] == 0U || values[3] == ADC_MAX_RAW)
            output_rail = BUCK_ADC_ERR_RAIL;
        sums[0] += input_plus;
        for (uint32_t index = 1U; index < 4U; ++index) sums[index] += values[index];
        int32_t voltage_diff[2] = {
            (int32_t)input_plus - (int32_t)values[1],
            (int32_t)values[2] - (int32_t)values[3]
        };
        for (uint32_t pair = 0U; pair < 2U; ++pair)
        {
            display_diff_sum[pair] += voltage_diff[pair];
            if (voltage_diff[pair] > display_diff_max[pair])
                display_diff_max[pair] = voltage_diff[pair];
        }
    }
    if (recovered_input_rail != 0U)
    {
        if (recovered_input_rail_streak != UINT32_MAX) ++recovered_input_rail_streak;
        if (recovered_input_rail_streak >= 2U) input_rail = BUCK_ADC_ERR_RAIL;
    }
    else
    {
        recovered_input_rail_streak = 0U;
    }
    if ((uint32_t)(HAL_GetTick() - batch_started) >= BUCK_ADC_UPDATE_MS)
    {
        FinishInputDiagnosticBatch(HAL_TIMEOUT, BUCK_ADC_ERR_STALE | adc_error_code | input_rail | output_rail);
        return Fail(BUCK_ADC_ERR_STALE, HAL_TIMEOUT);
    }
    if (!ReferenceModeHealthy())
    {
        FinishInputDiagnosticBatch(HAL_ERROR, BUCK_ADC_ERR_VREFBUF_READY | adc_error_code | input_rail | output_rail);
        return ReferenceFault(BUCK_ADC_ERR_VREFBUF_READY, HAL_ERROR);
    }
    adc_input_raw_plus = (sums[0] + BUCK_ADC_AVERAGE_COUNT / 2U) / BUCK_ADC_AVERAGE_COUNT;
    adc_input_raw_minus = (sums[1] + BUCK_ADC_AVERAGE_COUNT / 2U) / BUCK_ADC_AVERAGE_COUNT;
    adc_raw_plus = (sums[2] + BUCK_ADC_AVERAGE_COUNT / 2U) / BUCK_ADC_AVERAGE_COUNT;
    adc_raw_minus = (sums[3] + BUCK_ADC_AVERAGE_COUNT / 2U) / BUCK_ADC_AVERAGE_COUNT;
    adc_raw_valid = 1U;
    adc_current_sample_ms = HAL_GetTick();
    if (current_frames == BUCK_ADC_AVERAGE_COUNT && ReferenceScaleUsable())
    {
        float raw_scale = batch_reference_voltage /
                          ((float)ADC_MAX_RAW * BUCK_ADC_AVERAGE_COUNT);
        for (uint32_t index = 0U; index < 4U; ++index)
        {
            uint32_t count = BUCK_ADC_AVERAGE_COUNT * (index < 2U ? input_count_scale : 1U);
            adc_current_raw[index] = (current_sums[index] + count / 2U) / count;
        }
        if (current_input_rail != 0U)
            adc_input_current_error_code |= BUCK_ADC_CURRENT_ERR_RAIL;
        else
        {
            adc_input_current_diff = ((float)current_sums[0] - (float)current_sums[1])
                                     * (raw_scale / (float)input_count_scale);
            buck_uncalibrated[BUCK_ADC_INPUT_CURRENT] = adc_input_current_diff
                / (BUCK_ADC_CURRENT_AMP_GAIN * BUCK_ADC_CURRENT_SHUNT_OHMS);
            buck_input_current = ApplyCalibration(BUCK_ADC_INPUT_CURRENT,
                                                   buck_uncalibrated[BUCK_ADC_INPUT_CURRENT]);
            adc_input_current_valid = isfinite(buck_input_current) ? 1U : 0U;
            if (adc_input_current_valid != 0U)
                display_batch[BUCK_ADC_INPUT_CURRENT] = buck_input_current;
        }
        if (current_output_rail != 0U)
            adc_output_current_error_code |= BUCK_ADC_CURRENT_ERR_RAIL;
        else
        {
            adc_output_current_diff = ((float)current_sums[2] - (float)current_sums[3]) * raw_scale;
            buck_uncalibrated[BUCK_ADC_OUTPUT_CURRENT] = adc_output_current_diff
                / (BUCK_ADC_CURRENT_AMP_GAIN * BUCK_ADC_CURRENT_SHUNT_OHMS);
            buck_output_current = ApplyCalibration(BUCK_ADC_OUTPUT_CURRENT,
                                                    buck_uncalibrated[BUCK_ADC_OUTPUT_CURRENT]);
            adc_output_current_valid = isfinite(buck_output_current) ? 1U : 0U;
            if (adc_output_current_valid != 0U)
            {
#if OPEN_CURRENT_SYNC
                display_batch[BUCK_ADC_OUTPUT_CURRENT] = buck_output_current;
#else
                float trimmed = BUCK_ADC_AVERAGE_COUNT > 1U
                    ? (float)(display_diff_sum[BUCK_ADC_OUTPUT_CURRENT] - display_diff_max[BUCK_ADC_OUTPUT_CURRENT])
                        / (float)(BUCK_ADC_AVERAGE_COUNT - 1U)
                    : (float)display_diff_sum[BUCK_ADC_OUTPUT_CURRENT];
                display_batch[BUCK_ADC_OUTPUT_CURRENT] = ApplyCalibration(BUCK_ADC_OUTPUT_CURRENT,
                    trimmed * batch_reference_voltage / (float)ADC_MAX_RAW
                    / (BUCK_ADC_CURRENT_AMP_GAIN * BUCK_ADC_CURRENT_SHUNT_OHMS));
#endif
            }
        }
    }
    else
    {
        if (adc_current_initialized == 0U && current_read_error == 0U)
            current_read_error = BUCK_ADC_CURRENT_ERR_INIT;
        if (current_frames != 0U && !ReferenceScaleUsable())
            current_read_error |= BUCK_ADC_CURRENT_ERR_REFERENCE;
        if (current_read_error == 0U)
            current_read_error = BUCK_ADC_CURRENT_ERR_SAMPLE;
        adc_input_current_error_code |= current_read_error;
        adc_output_current_error_code |= current_read_error;
    }
#if OPEN_CURRENT_SYNC && BUCK_PHASE_PROBE
    if (adc_pwm_synchronized && adc_input_current_valid && adc_current_initialized)
    {
        adc_input_low_phase_diff = ProbeLowPhase(batch_reference_voltage);
        /* Equal phase weights at D=0.5. Keep original feedback and CH24..29.
         * A missing phase invalidates the display sample, never mix estimators. */
        const float scale = 0.5f / (BUCK_ADC_CURRENT_AMP_GAIN * BUCK_ADC_CURRENT_SHUNT_OHMS);
        const float input_mean = (adc_input_current_diff + adc_input_low_phase_diff) * scale;
        display_batch[BUCK_ADC_INPUT_CURRENT] =
            input_display_cal.gain * input_mean + input_display_cal.offset;
        if (adc_output_current_valid)
            display_batch[BUCK_ADC_OUTPUT_CURRENT] = ApplyCalibration(BUCK_ADC_OUTPUT_CURRENT,
                (adc_output_current_diff + adc_output_low_phase_diff) * scale);
    }
#endif
    adc_last_sample_ms = HAL_GetTick();
    ++adc_update_count;
    adc_last_hal_status = HAL_OK;
    adc_hal_error = HAL_ADC_GetError(&hadc1);
    adc_vrefbuf_csr = VREFBUF->CSR;
    adc_input_error_code |= input_rail;
    adc_output_error_code |= output_rail;
    /* Raw signed ordering is meaningful even before VREF+ is known. */
    if (sums[0] < sums[1]) adc_input_error_code |= BUCK_ADC_ERR_NEGATIVE;
    if (sums[2] < sums[3]) adc_output_error_code |= BUCK_ADC_ERR_NEGATIVE;
    /* Explicit bench mode may calculate nominal estimates. Their separate
     * flags/getters do not turn an unconfirmed measurement into PI data. */
    if (ReferenceValid() || (BUCK_ADC_INTERNAL_REFERENCE_TEST && ReferenceScaleUsable()))
    {
        /* Keep sub-count information from the average. Integer raw Watch
         * values above are rounded for inspection only, not conversion. */
        float scale = batch_reference_voltage / ((float)ADC_MAX_RAW * BUCK_ADC_AVERAGE_COUNT);
        adc_voltage_plus = (float)sums[2] * scale;
        adc_voltage_minus = (float)sums[3] * scale;
        adc_voltage_diff = ((float)sums[2] - (float)sums[3]) * scale;
        buck_uncalibrated[BUCK_ADC_OUTPUT_VOLTAGE] = adc_voltage_diff * BUCK_ADC_OUTPUT_DIVIDER_RATIO;
        buck_output_voltage = ApplyCalibration(BUCK_ADC_OUTPUT_VOLTAGE,
                                               buck_uncalibrated[BUCK_ADC_OUTPUT_VOLTAGE]);
        float output_trimmed = BUCK_ADC_AVERAGE_COUNT > 1U
            ? (float)(display_diff_sum[BUCK_ADC_OUTPUT_VOLTAGE] - display_diff_max[BUCK_ADC_OUTPUT_VOLTAGE])
                / (float)(BUCK_ADC_AVERAGE_COUNT - 1U)
            : (float)display_diff_sum[BUCK_ADC_OUTPUT_VOLTAGE];
        display_batch[BUCK_ADC_OUTPUT_VOLTAGE] = ApplyCalibration(BUCK_ADC_OUTPUT_VOLTAGE,
            output_trimmed * batch_reference_voltage / (float)ADC_MAX_RAW
            * BUCK_ADC_OUTPUT_DIVIDER_RATIO);
        adc_input_voltage_plus = (float)sums[0] * scale;
        adc_input_voltage_minus = (float)sums[1] * scale;
        adc_input_voltage_diff = ((float)sums[0] - (float)sums[1]) * scale;
        buck_uncalibrated[BUCK_ADC_INPUT_VOLTAGE] = adc_input_voltage_diff * BUCK_ADC_INPUT_DIVIDER_RATIO;
        buck_input_voltage = ApplyCalibration(BUCK_ADC_INPUT_VOLTAGE,
                                              buck_uncalibrated[BUCK_ADC_INPUT_VOLTAGE]);
        float input_trimmed = BUCK_ADC_AVERAGE_COUNT > 1U
            ? (float)(display_diff_sum[BUCK_ADC_INPUT_VOLTAGE] - display_diff_max[BUCK_ADC_INPUT_VOLTAGE])
                / (float)(BUCK_ADC_AVERAGE_COUNT - 1U)
            : (float)display_diff_sum[BUCK_ADC_INPUT_VOLTAGE];
        display_batch[BUCK_ADC_INPUT_VOLTAGE] = ApplyCalibration(BUCK_ADC_INPUT_VOLTAGE,
            input_trimmed * batch_reference_voltage / (float)ADC_MAX_RAW
            * BUCK_ADC_INPUT_DIVIDER_RATIO);
    }
    adc_input_sample_valid = adc_input_error_code == 0U ? 1U : 0U;
    adc_output_sample_valid = adc_output_error_code == 0U ? 1U : 0U;
    adc_input_estimate_valid = isfinite(buck_input_voltage)
        && (adc_input_error_code & ~BUCK_ADC_ERR_REFERENCE) == 0U;
    adc_output_estimate_valid = isfinite(buck_output_voltage)
        && (adc_output_error_code & ~BUCK_ADC_ERR_REFERENCE) == 0U;
    adc_error_code = adc_input_error_code | adc_output_error_code;
    adc_sample_valid = adc_error_code == 0U ? 1U : 0U;
    AccumulateZeroCalibration();
    FinishInputDiagnosticBatch(HAL_OK, adc_error_code);
    return HAL_OK;
}

uint32_t BuckADC_GetRawPlus(void) { return adc_raw_plus; }
uint32_t BuckADC_GetRawMinus(void) { return adc_raw_minus; }

static void CheckVoltageFreshness(void)
{
    if (adc_initialized != 0U && !ReferenceModeHealthy())
        (void)ReferenceFault(BUCK_ADC_ERR_VREFBUF_READY, HAL_ERROR);
    if (!ReferenceValid())
    {
        adc_sample_valid = 0U;
        adc_input_sample_valid = 0U;
        adc_output_sample_valid = 0U;
        adc_error_code |= BUCK_ADC_ERR_REFERENCE;
        adc_input_error_code |= BUCK_ADC_ERR_REFERENCE;
        adc_output_error_code |= BUCK_ADC_ERR_REFERENCE;
    }
    if (!ReferenceScaleUsable())
    {
        adc_input_estimate_valid = 0U;
        adc_output_estimate_valid = 0U;
    }
    if ((uint32_t)(HAL_GetTick() - adc_last_sample_ms) > 3U * BUCK_ADC_UPDATE_MS)
    {
        adc_sample_valid = 0U;
        adc_input_sample_valid = 0U;
        adc_output_sample_valid = 0U;
        adc_input_estimate_valid = 0U;
        adc_output_estimate_valid = 0U;
        adc_error_code |= BUCK_ADC_ERR_STALE;
        adc_input_error_code |= BUCK_ADC_ERR_STALE;
        adc_output_error_code |= BUCK_ADC_ERR_STALE;
    }
}

/* Watch keeps the signed result on anomalies; getters intended for control
 * return NAN for EVERY invalid/stale result. No negative result is clamped. */
float BuckADC_GetDifferentialVoltage(void)
{
    CheckVoltageFreshness();
    return adc_output_sample_valid ? adc_voltage_diff : NAN;
}

float BuckADC_GetOutputVoltage(void)
{
    CheckVoltageFreshness();
    return adc_output_sample_valid ? buck_output_voltage : NAN;
}

float BuckADC_GetInputVoltage(void)
{
    CheckVoltageFreshness();
    return adc_input_sample_valid ? buck_input_voltage : NAN;
}

float BuckADC_GetInputVoltageEstimate(void)
{
    CheckVoltageFreshness();
    return adc_input_estimate_valid ? buck_input_voltage : NAN;
}

float BuckADC_GetOutputVoltageEstimate(void)
{
    CheckVoltageFreshness();
    return adc_output_estimate_valid ? buck_output_voltage : NAN;
}

static uint32_t SignedEstimateUsable(uint32_t error)
{
    uint32_t diagnostic_flags = BUCK_ADC_ERR_NEGATIVE;
#if BUCK_ADC_INTERNAL_REFERENCE_TEST
    diagnostic_flags |= BUCK_ADC_ERR_REFERENCE;
#endif
    return adc_raw_valid != 0U && ReferenceScaleUsable()
        && (ReferenceValid() || BUCK_ADC_INTERNAL_REFERENCE_TEST)
        && (error & ~diagnostic_flags) == 0U;
}

float BuckADC_GetInputVoltageForDisplay(void)
{
    CheckVoltageFreshness();
    return SignedEstimateUsable(adc_input_error_code) ? display_batch[BUCK_ADC_INPUT_VOLTAGE] : NAN;
}

float BuckADC_GetOutputVoltageForDisplay(void)
{
    CheckVoltageFreshness();
    return SignedEstimateUsable(adc_output_error_code) ? display_batch[BUCK_ADC_OUTPUT_VOLTAGE] : NAN;
}

static void CheckCurrentFreshness(void)
{
    if (!ReferenceScaleUsable() || !ReferenceModeHealthy())
    {
        adc_input_current_valid = 0U;
        adc_output_current_valid = 0U;
        adc_input_current_error_code |= BUCK_ADC_CURRENT_ERR_REFERENCE;
        adc_output_current_error_code |= BUCK_ADC_CURRENT_ERR_REFERENCE;
    }
    if ((uint32_t)(HAL_GetTick() - adc_current_sample_ms) > 3U * BUCK_ADC_UPDATE_MS)
    {
        adc_input_current_valid = 0U;
        adc_output_current_valid = 0U;
        adc_input_current_error_code |= BUCK_ADC_CURRENT_ERR_STALE;
        adc_output_current_error_code |= BUCK_ADC_CURRENT_ERR_STALE;
    }
}

float BuckADC_GetInputCurrentForDisplay(void)
{
    CheckCurrentFreshness();
    return adc_input_current_valid ? display_batch[BUCK_ADC_INPUT_CURRENT] : NAN;
}

float BuckADC_GetOutputCurrentForDisplay(void)
{
    CheckCurrentFreshness();
    return adc_output_current_valid ? display_batch[BUCK_ADC_OUTPUT_CURRENT] : NAN;
}

float BuckADC_GetOutputVoltageStartupEstimate(void)
{
    CheckVoltageFreshness();
    /* Same reference/freshness/error gates, explicit startup caller only.
     * Normal validity/estimate flags and signed raw values stay unchanged. */
    return SignedEstimateUsable(adc_output_error_code) ? buck_output_voltage : NAN;
}
