#include "vofa.h"
#include "buck_adc.h"
#include "buck_display_filter.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>

#define VOFA_BAUD_RATE       115200U
#define VOFA_PERIOD_MS       100U /* Full diagnostics exceed a 10 ms 115200-baud slot. */
#define VOFA_VALUE_SCALE     10000U

static UART_HandleTypeDef vofa_uart;
#if CHARGE_2015
#include "charge_2015.h"
#include <string.h>
/* Optional direct UART terminal. The read-only TCP bridge cannot send commands. */
static uint8_t rx;
static char command[8];
static unsigned used;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &vofa_uart) return;
    if (rx == '\n' || rx == '\r') {
        if (used == 4 && !memcmp(command, "STOP", 4)) charge_run = 0U;
        else if (used == 5 && !memcmp(command, "START", 5)) charge_run = 1U;
        else if (used == 6 && !memcmp(command, "SET ", 4)
                 && command[4] >= '1' && command[4] <= '2'
                 && command[5] >= '0' && command[5] <= '9') {
            unsigned set = 10U * (command[4] - '0') + command[5] - '0';
            if (set <= 20U) charge_set_dA = set;
        }
        used = 0;
    } else if (used < sizeof command) command[used++] = (char)rx;
    (void)HAL_UART_Receive_IT(uart, &rx, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &vofa_uart) return;
    charge_run = 0U;
    used = sizeof command;
    (void)HAL_UART_Receive_IT(uart, &rx, 1);
}
#endif
static uint8_t vofa_tx_buffer[512];
static uint8_t vofa_ready;
static uint32_t vofa_next_tick;

static uint32_t VOFA_ValueMagnitude(float value, float limit, uint32_t *valid, const char **sign)
{
    if (!isfinite(value) || value <= -limit || value >= limit)
    {
        *valid = 0U;
        *sign = "";
        return 0U;
    }

    *valid = 1U;
    *sign = (value < 0.0f) ? "-" : "";
    return (uint32_t)(fabsf(value) * (float)VOFA_VALUE_SCALE + 0.5f);
}

static uint32_t VOFA_AppendFloat(size_t *length, uint32_t *fields, float value, float limit,
                                 uint32_t *valid_out)
{
    uint32_t valid;
    const char *sign;
    uint32_t magnitude = VOFA_ValueMagnitude(value, limit, &valid, &sign);
    int added = snprintf((char *)vofa_tx_buffer + *length, sizeof(vofa_tx_buffer) - *length,
                         "%s%s%lu.%04lu", *fields == 0U ? "" : ",", sign,
                         (unsigned long)(magnitude / VOFA_VALUE_SCALE),
                         (unsigned long)(magnitude % VOFA_VALUE_SCALE));
    if (added <= 0 || (size_t)added >= sizeof(vofa_tx_buffer) - *length) return 0U;
    *length += (size_t)added;
    ++*fields;
    if (valid_out != NULL) *valid_out = valid;
    return 1U;
}

static uint32_t VOFA_AppendUnsigned(size_t *length, uint32_t *fields, uint32_t value)
{
    int added = snprintf((char *)vofa_tx_buffer + *length, sizeof(vofa_tx_buffer) - *length,
                         "%s%lu", *fields == 0U ? "" : ",", (unsigned long)value);
    if (added <= 0 || (size_t)added >= sizeof(vofa_tx_buffer) - *length) return 0U;
    *length += (size_t)added;
    ++*fields;
    return 1U;
}

void VOFA_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOB, &gpio);

    vofa_uart.Instance = USART1;
    vofa_uart.Init.BaudRate = VOFA_BAUD_RATE;
    vofa_uart.Init.WordLength = UART_WORDLENGTH_8B;
    vofa_uart.Init.StopBits = UART_STOPBITS_1;
    vofa_uart.Init.Parity = UART_PARITY_NONE;
    vofa_uart.Init.Mode = UART_MODE_TX_RX;
    vofa_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    vofa_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    vofa_uart.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    vofa_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    vofa_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&vofa_uart) != HAL_OK)
        return;

    HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
#if CHARGE_2015
    (void)HAL_UART_Receive_IT(&vofa_uart, &rx, 1);
#endif
    vofa_next_tick = HAL_GetTick();
    vofa_ready = 1U;
}

void VOFA_Process(void)
{
    if (vofa_ready == 0U)
        return;

    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - vofa_next_tick) < 0)
        return;
    vofa_next_tick = now + VOFA_PERIOD_MS;

    /* An armed command receiver keeps RxState BUSY_RX continuously.
     * Only the TX state owns vofa_tx_buffer. */
#if CHARGE_2015
    if (vofa_uart.gState != HAL_UART_STATE_READY)
#else
    if (HAL_UART_GetState(&vofa_uart) != HAL_UART_STATE_READY)
#endif
        return;

    size_t length = 0U;
    uint32_t fields = 0U, valid[4];
    int prefix = snprintf((char *)vofa_tx_buffer, sizeof(vofa_tx_buffer), "sample:");
    if (prefix <= 0) return;
    length = (size_t)prefix;
    /* Preserve existing channels 0..7: Iin, Iout, Uin, Uout, validity x4. */
    if (!VOFA_AppendFloat(&length, &fields, BuckADC_GetInputCurrentForDisplay(), 100.0f, &valid[0])
        || !VOFA_AppendFloat(&length, &fields, BuckADC_GetOutputCurrentForDisplay(), 100.0f, &valid[1])
        || !VOFA_AppendFloat(&length, &fields, BuckADC_GetInputVoltageForDisplay(), 1000.0f, &valid[2])
        || !VOFA_AppendFloat(&length, &fields, BuckADC_GetOutputVoltageForDisplay(), 1000.0f, &valid[3])) return;
    for (uint32_t index = 0U; index < 4U; ++index)
        if (!VOFA_AppendUnsigned(&length, &fields, valid[index])) return;

    /* Voltage and current codes retain the same order across ADC modes. */
    const uint32_t voltage_raw[4] = {
        adc_input_raw_plus, adc_input_raw_minus, adc_raw_plus, adc_raw_minus
    };
    for (uint32_t index = 0U; index < 4U; ++index)
        if (!VOFA_AppendUnsigned(&length, &fields, voltage_raw[index])) return;
    for (uint32_t index = 0U; index < 4U; ++index)
        if (!VOFA_AppendUnsigned(&length, &fields, adc_current_raw[index])) return;
    if (!VOFA_AppendFloat(&length, &fields, adc_reference_voltage, 10.0f, NULL)
        || !VOFA_AppendUnsigned(&length, &fields, adc_reference_measured_valid)) return;
    const float differences[4] = {
        adc_input_voltage_diff, adc_voltage_diff, adc_input_current_diff, adc_output_current_diff
    };
    for (uint32_t index = 0U; index < 4U; ++index)
        if (!VOFA_AppendFloat(&length, &fields, differences[index], 10.0f, NULL)) return;
    for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index)
        if (!VOFA_AppendFloat(&length, &fields, buck_uncalibrated[index], 1000.0f, NULL)) return;
    const float calibrated[4] = {
        buck_input_voltage, buck_output_voltage, buck_input_current, buck_output_current
    };
    for (uint32_t index = 0U; index < 4U; ++index)
        if (!VOFA_AppendFloat(&length, &fields, calibrated[index], 1000.0f, NULL)) return;
    for (uint32_t index = 0U; index < BUCK_ADC_SIGNAL_COUNT; ++index)
    {
        float peak = buck_signal_stats[index].peak_to_peak;
#if BUCK_OPEN_LOOP_TEST && BUCK_PHASE_PROBE
        /* Bridge requires exactly 46 fields. CH20/21 high, CH38/41 low (V).
         * -9 V is outside the ADC range and marks an invalid pair. */
        if (index == BUCK_ADC_INPUT_CURRENT)
            peak = valid[0] && isfinite(adc_input_low_phase_diff) ? adc_input_low_phase_diff : -9.0f;
        if (index == BUCK_ADC_OUTPUT_CURRENT)
            peak = valid[1] && isfinite(adc_output_low_phase_diff) ? adc_output_low_phase_diff : -9.0f;
#endif
        if (!VOFA_AppendFloat(&length, &fields, buck_signal_stats[index].mean, 1000.0f, NULL)
            || !VOFA_AppendFloat(&length, &fields, buck_signal_stats[index].standard_deviation, 1000.0f, NULL)
            || !VOFA_AppendFloat(&length, &fields, peak, 1000.0f, NULL)) return;
    }
    const float shown[4] = {
        buck_input_voltage_display, buck_output_voltage_display,
        buck_input_current_display, buck_output_current_display
    };
    for (uint32_t index = 0U; index < 4U; ++index)
        if (!VOFA_AppendFloat(&length, &fields, shown[index], 1000.0f, NULL)) return;
    if (length + 1U >= sizeof(vofa_tx_buffer)) return;
    vofa_tx_buffer[length++] = '\n';
    (void)HAL_UART_Transmit_IT(&vofa_uart, vofa_tx_buffer, (uint16_t)length);
}

void VOFA_UART_IRQHandler(void)
{
    HAL_UART_IRQHandler(&vofa_uart);
}
