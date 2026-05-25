#include "key.h"
#include "ti_msp_dl_config.h"
#include "motor.h"

#define KEY_DEBOUNCE_MS   20

static uint32_t key1_last_time = 0;
static uint32_t key2_last_time = 0;
static bool key1_pressed = false;
static bool key2_pressed = false;

void Key_Init(void) { }

bool Key1_IsPressed(void) {
    bool ret = key1_pressed;
    key1_pressed = false;
    return ret;
}

bool Key2_IsPressed(void) {
    bool ret = key2_pressed;
    key2_pressed = false;
    return ret;
}

void Key_Tick(void) {
    uint32_t now = Motor_GetTickMs();
    if (DL_GPIO_readPins(KEY1_PORT, KEY1_PIN) == 0) {
        if ((now - key1_last_time) >= KEY_DEBOUNCE_MS) {
            key1_pressed = true;
            key1_last_time = now;
        }
    }
    if (DL_GPIO_readPins(KEY2_PORT, KEY2_PIN) == 0) {
        if ((now - key2_last_time) >= KEY_DEBOUNCE_MS) {
            key2_pressed = true;
            key2_last_time = now;
        }
    }
}