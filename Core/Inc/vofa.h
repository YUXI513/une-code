#ifndef VOFA_H
#define VOFA_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* USART1 on the existing board connection: PB6=TX, PB7=RX, 115200 8N1. */
void VOFA_Init(void);
void VOFA_Process(void);
void VOFA_UART_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* VOFA_H */
