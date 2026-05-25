#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

void Buzzer_Init(void);
void Buzzer_On(void);
void Buzzer_Off(void);
void Buzzer_BeepMs(uint32_t ms);
void Buzzer_Beep(uint8_t n);

#endif