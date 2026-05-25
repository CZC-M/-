#include "buzzer.h"
#include "ti_msp_dl_config.h"
#include "motor.h"

void Buzzer_Init(void) { }

void Buzzer_On(void) {
    DL_GPIO_clearPins(GPIO_BUZZER_PORT, GPIO_BUZZER_PIN);
}

void Buzzer_Off(void) {
    DL_GPIO_setPins(GPIO_BUZZER_PORT, GPIO_BUZZER_PIN);
}

void Buzzer_BeepMs(uint32_t ms) {
    Buzzer_On();
    delay_ms(ms);
    Buzzer_Off();
}

void Buzzer_Beep(uint8_t n) {
    for (uint8_t i = 0; i < n; i++) {
        Buzzer_BeepMs(100);
        if (i < n - 1u) delay_ms(100);
    }
}