#pragma once
#include <stdint.h>

extern volatile uint32_t charge_run, charge_set_dA;
void Charge2015_Init(void);
void Charge2015_Update(int fresh);
void Charge2015_Guard(uint32_t now);
void Charge2015_Display(void);
