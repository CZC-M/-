#ifndef _GRAYSCALE_H_
#define _GRAYSCALE_H_

#include <stdint.h>

/* 灰度传感器引脚定义（与硬件连接一致） */
#define GREY_1_PORT          (GPIOB)
#define GREY_1_PIN_4_PIN     (DL_GPIO_PIN_2)    /* X1 -> PB2  */
#define GREY_2_PORT          (GPIOB)
#define GREY_2_PIN_5_PIN     (DL_GPIO_PIN_3)    /* X2 -> PB3  */
#define GREY_3_PORT          (GPIOA)
#define GREY_3_PIN_6_PIN     (DL_GPIO_PIN_27)   /* X4 -> PA27 */
#define GREY_4_PORT          (GPIOB)
#define GREY_4_PIN_7_PIN     (DL_GPIO_PIN_20)   /* X5 -> PB20 */
#define GREY_5_PORT          (GPIOB)
#define GREY_5_PIN_8_PIN     (DL_GPIO_PIN_14)   /* X7 -> PB14 */
#define GREY_6_PORT          (GPIOB)
#define GREY_6_PIN_9_PIN     (DL_GPIO_PIN_15)   /* X8 -> PB15 */

void Grayscale_Init(void);
uint8_t Grayscale_Read(void);
int16_t Grayscale_GetError(void);
void Line_Follow(uint16_t base_speed, float kp);
void Line_Follow_Enhanced(void);   // PID + 速度自适应循迹

#endif