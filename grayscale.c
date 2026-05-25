#include "grayscale.h"
#include "ti_msp_dl_config.h"
#include "motor.h"
#include <stdlib.h>

static const int16_t weight[6] = {-5, -3, -1, 1, 3, 5};

typedef struct {
    float kp, ki, kd;
    float integral, last_error;
    float output_max, integral_limit;
} PID_t;

static PID_t pid = {
    .kp = 0.8f, .ki = 0.02f, .kd = 0.1f,
    .integral = 0.0f, .last_error = 0.0f,
    .output_max = 400.0f, .integral_limit = 200.0f
};

#define BASE_SPEED_MAX      500
#define BASE_SPEED_MIN      250
#define ERROR_THRESHOLD     30

static float PID_Update(float error) {
    float p_out = pid.kp * error;
    pid.integral += error;
    if (pid.integral > pid.integral_limit) pid.integral = pid.integral_limit;
    if (pid.integral < -pid.integral_limit) pid.integral = -pid.integral_limit;
    float i_out = pid.ki * pid.integral;
    float d_out = pid.kd * (error - pid.last_error);
    pid.last_error = error;
    float output = p_out + i_out + d_out;
    if (output > pid.output_max) output = pid.output_max;
    if (output < -pid.output_max) output = -pid.output_max;
    return output;
}

static uint16_t AdaptiveBaseSpeed(int16_t error) {
    if (abs(error) < ERROR_THRESHOLD) {
        return BASE_SPEED_MAX;
    } else {
        float factor = 1.0f - (float)(abs(error) - ERROR_THRESHOLD) / (100.0f - ERROR_THRESHOLD);
        if (factor < 0.3f) factor = 0.3f;
        return (uint16_t)(BASE_SPEED_MIN + (BASE_SPEED_MAX - BASE_SPEED_MIN) * factor);
    }
}

void Grayscale_Init(void) { }

uint8_t Grayscale_Read(void) {
    uint8_t val = 0;
    if (DL_GPIO_readPins(GREY_1_PORT, GREY_1_PIN_4_PIN) == 0) val |= 0x20;
    if (DL_GPIO_readPins(GREY_2_PORT, GREY_2_PIN_5_PIN) == 0) val |= 0x10;
    if (DL_GPIO_readPins(GREY_3_PORT, GREY_3_PIN_6_PIN) == 0) val |= 0x08;
    if (DL_GPIO_readPins(GREY_4_PORT, GREY_4_PIN_7_PIN) == 0) val |= 0x04;
    if (DL_GPIO_readPins(GREY_5_PORT, GREY_5_PIN_8_PIN) == 0) val |= 0x02;
    if (DL_GPIO_readPins(GREY_6_PORT, GREY_6_PIN_9_PIN) == 0) val |= 0x01;
    return val;
}

int16_t Grayscale_GetError(void) {
    uint8_t raw = Grayscale_Read();
    int16_t error = 0, sum_weight = 0;
    for (int i = 0; i < 6; i++) {
        if ((raw >> (5 - i)) & 0x01) {
            error += weight[i];
            sum_weight++;
        }
    }
    if (sum_weight == 0) {
        static int16_t last_error = 0;
        return last_error;
    }
    error = error * 100 / sum_weight;
    if (error > 100) error = 100;
    if (error < -100) error = -100;
    return error;
}

void Line_Follow(uint16_t base_speed, float kp) {
    int16_t err = Grayscale_GetError();
    int16_t correction = (int16_t)(kp * err);
    Motor_SetDifferential((int16_t)base_speed - correction, (int16_t)base_speed + correction);
}

void Line_Follow_Enhanced(void) {
    int16_t err = Grayscale_GetError();
    float correction = PID_Update((float)err);
    uint16_t base_speed = AdaptiveBaseSpeed(err);
    Motor_SetDifferential((int16_t)base_speed - (int16_t)correction,
                          (int16_t)base_speed + (int16_t)correction);
}