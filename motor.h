#ifndef _MOTOR_H_
#define _MOTOR_H_

#include <stdint.h>
#include <stdbool.h>

void Motor_Init(void);
void Motor_Tick(void);
void Motor_Forward(uint16_t speed);
void Motor_Stop(void);
void Motor_Turn_Left(uint16_t speed);
void Motor_Turn_Right(uint16_t speed);
void Motor_SetDifferential(int16_t left, int16_t right);
void Motor_GoDistance(uint32_t distance_mm, uint16_t speed);
void Motor_GoDistanceAsync(uint32_t distance_mm, uint16_t speed, uint32_t timeout_ms);
bool Motor_IsMoving(void);
void Encoder_Reset(void);
int32_t Encoder_GetPulse(void);
float Encoder_GetDistanceMM(void);
uint32_t Encoder_GetLeftPulse(void);
uint32_t Encoder_GetRightPulse(void);
bool Encoder_IsStuck(void);
void delay_ms(uint32_t ms);
uint32_t Motor_GetTickMs(void);
uint16_t Motor_GetLeftDuty(void);
uint16_t Motor_GetRightDuty(void);

#endif