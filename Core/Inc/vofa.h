#ifndef VOFA_H
#define VOFA_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* USART1 on the existing board connection: PB6=TX, PB7=RX, 115200 8N1. */
/* FireWater fields, in order:
 *  0..3 display-path Iin,Iout,Uin,Uout (open-loop currents use full means);
 *  4..7 validity for those four;
 *  8..11 ADC1 VIN+,VIN-,VOUT+,VOUT- raw;
 * 12..15 IIN+,IIN-,IOUT+,IOUT- batch mean codes (open-loop IIN+ on ADC1);
 * 16 measured/nominal VREF+; 17 VREFINT measurement valid;
 * 18..21 VIN,VOUT,IIN,IOUT differential amplifier voltage;
 * 22..25 uncalibrated Uin,Uout,Iin,Iout;
 * 26..29 calibrated full-batch Uin,Uout,Iin,Iout (control path);
 * 30..41 1 s mean/stddev/peak-to-peak triples in that same signal order;
 * 42..45 OLED shown Uin,Uout,Iin,Iout. */
void VOFA_Init(void);
void VOFA_Process(void);
void VOFA_UART_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* VOFA_H */
