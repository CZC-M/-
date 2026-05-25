#ifndef IMU_H
#define IMU_H

#include <stdint.h>
#include <stdbool.h>

void     IMU_Init(void);
float    IMU_GetYaw(void);
float    IMU_GetRoll(void);
float    IMU_GetPitch(void);
float    IMU_GetRelativeRoll(void);
float    IMU_GetRelativePitch(void);
float    IMU_GetRawYaw(void);
float    IMU_GetYawOffset(void);
float    IMU_GetGyroX(void);
float    IMU_GetGyroY(void);
float    IMU_GetGyroZ(void);
void     IMU_ResetYaw(void);
void     IMU_ResetAngles(void);
bool     IMU_IsDataReady(void);
uint32_t IMU_GetRawByteCount(void);
uint8_t  IMU_GetRawCapture(uint8_t *buf, uint8_t n);
uint8_t  IMU_GetLastFrame(uint8_t *buf, uint8_t n);
int16_t  IMU_GetCmd55Value(uint8_t index);
uint32_t IMU_GetCmd55Count(void);
int16_t  IMU_GetCmd3Value(uint8_t index);
uint32_t IMU_GetCmd3Count(void);
int16_t  IMU_GetHeadingGyroRaw(void);
uint32_t IMU_GetCksumOkCount(void);
uint32_t IMU_Get55Count(void);
uint8_t  IMU_GetLastCmd(void);
void     IMU_SendGyroOnlyConfig(void);
uint32_t IMU_GetConfigSendCount(void);

#endif