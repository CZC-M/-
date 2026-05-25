#ifndef _KEY_H_
#define _KEY_H_

#include <stdint.h>
#include <stdbool.h>

// 按键引脚定义（MSPM0G3507）
#define KEY1_PORT       (GPIOB)
#define KEY1_PIN        (DL_GPIO_PIN_24)   // PB24
#define KEY2_PORT       (GPIOA)
#define KEY2_PIN        (DL_GPIO_PIN_15)   // PA15

void Key_Init(void);
bool Key1_IsPressed(void);
bool Key2_IsPressed(void);
void Key_Tick(void);        // 需在主循环中周期性调用（建议1ms~10ms）

#endif