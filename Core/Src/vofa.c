#include "vofa.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>

#define VOFA_BAUD_RATE       115200U
#define VOFA_PERIOD_MS       10U
#define VOFA_SINE_SAMPLES    100U
#define VOFA_SINE_SCALE      10000

static UART_HandleTypeDef vofa_uart;
static uint8_t vofa_tx_buffer[32];
static uint8_t vofa_ready;
static uint32_t vofa_next_tick;
static uint32_t vofa_phase;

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

    if (HAL_UART_GetState(&vofa_uart) != HAL_UART_STATE_READY)
        return;

    const float phase = (6.28318530718f * (float)vofa_phase)
                      / (float)VOFA_SINE_SAMPLES;
    const float sample = sinf(phase);
    int32_t scaled = (int32_t)(sample * (float)VOFA_SINE_SCALE
                               + (sample >= 0.0f ? 0.5f : -0.5f));
    uint32_t magnitude = (scaled < 0) ? (uint32_t)(-scaled) : (uint32_t)scaled;
    int length = snprintf((char *)vofa_tx_buffer, sizeof(vofa_tx_buffer),
                          "sine:%s%lu.%04lu\n",
                          scaled < 0 ? "-" : "",
                          (unsigned long)(magnitude / VOFA_SINE_SCALE),
                          (unsigned long)(magnitude % VOFA_SINE_SCALE));
    if (length <= 0 || (size_t)length >= sizeof(vofa_tx_buffer))
        return;

    if (HAL_UART_Transmit_IT(&vofa_uart, vofa_tx_buffer, (uint16_t)length) == HAL_OK)
    {
        vofa_phase++;
        if (vofa_phase >= VOFA_SINE_SAMPLES)
            vofa_phase = 0U;
    }
}

void VOFA_UART_IRQHandler(void)
{
    HAL_UART_IRQHandler(&vofa_uart);
}
