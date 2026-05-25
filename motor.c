#include "motor.h"
#include "ti_msp_dl_config.h"
#include <ti/driverlib/dl_timerg.h>

// ========== 用户标定参数 ==========
#define WHEEL_CIRCUM_MM        150.8f
#define ENCODER_PPR            98
#define DIST_PER_PULSE         (WHEEL_CIRCUM_MM / ENCODER_PPR)

// ========== 电机参数 ==========
#define MIN_START_PWM          100
#define MAX_PWM                1000
#define STUCK_TIMEOUT_MS       500

typedef enum {
    STATE_IDLE,
    STATE_MOVING_ASYNC
} MotorState;

static MotorState motor_state = STATE_IDLE;
static uint32_t target_pulse = 0;
static uint32_t start_tick = 0;
static uint32_t timeout_ms = 0;
static int32_t last_pulse = 0;
static uint16_t s_left_duty  = 0;
static uint16_t s_right_duty = 0;

static void Motor_SetLeftPWM(uint16_t duty);
static void Motor_SetRightPWM(uint16_t duty);
static uint32_t get_tick_ms(void);
static void Motor_InitTick(void);

static void Motor_SetLeftPWM(uint16_t duty) {
    if (duty > 0 && duty < MIN_START_PWM) duty = MIN_START_PWM;
    if (duty > MAX_PWM) duty = MAX_PWM;
    s_left_duty = duty;
    DL_TimerA_setCaptureCompareValue(PWM_LEFT_INST, duty, DL_TIMER_CC_0_INDEX);
}

static void Motor_SetRightPWM(uint16_t duty) {
    if (duty > 0 && duty < MIN_START_PWM) duty = MIN_START_PWM;
    if (duty > MAX_PWM) duty = MAX_PWM;
    s_right_duty = duty;
    DL_TimerA_setCaptureCompareValue(PWM_RIGHT_INST, duty, DL_TIMER_CC_1_INDEX);
}

void Motor_SetDifferential(int16_t left, int16_t right) {
    if (left >= 0) {
        DL_GPIO_setPins(MOTOR_AIN1_PORT,  MOTOR_AIN1_PIN_0_PIN);
        DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN_1_PIN);
    } else {
        DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN_0_PIN);
        DL_GPIO_setPins(MOTOR_AIN2_PORT,   MOTOR_AIN2_PIN_1_PIN);
        left = -left;
    }
    if (right >= 0) {
        DL_GPIO_setPins(MOTOR_BIN1_PORT,  MOTOR_BIN1_PIN_2_PIN);
        DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN_3_PIN);
    } else {
        DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN_2_PIN);
        DL_GPIO_setPins(MOTOR_BIN2_PORT,   MOTOR_BIN2_PIN_3_PIN);
        right = -right;
    }
    Motor_SetLeftPWM((uint16_t)left);
    Motor_SetRightPWM((uint16_t)right);
}

static volatile uint32_t g_sysTickCount = 0;
void SysTick_Handler(void) { g_sysTickCount++; }
static uint32_t get_tick_ms(void) { return g_sysTickCount; }
uint32_t Motor_GetTickMs(void) { return g_sysTickCount; }

void delay_ms(uint32_t ms) {
    uint32_t start = get_tick_ms();
    while ((get_tick_ms() - start) < ms) {}
}

static void Motor_InitTick(void) {
    SysTick_Config(32000);
}

static volatile uint32_t g_pulse_left  = 0;
static volatile uint32_t g_pulse_right = 0;
static volatile uint32_t g_enc_ms_left  = 0;
static volatile uint32_t g_enc_ms_right = 0;

void Encoder_Reset(void) {
    g_pulse_left  = 0;
    g_pulse_right = 0;
    last_pulse    = 0;
    g_enc_ms_left  = 0;
    g_enc_ms_right = 0;
}

int32_t Encoder_GetPulse(void) {
    return (int32_t)((g_pulse_left + g_pulse_right) / 2u);
}

float Encoder_GetDistanceMM(void) {
    return (float)Encoder_GetPulse() * DIST_PER_PULSE;
}

bool Encoder_IsStuck(void) {
    int32_t now = Encoder_GetPulse();
    bool stuck  = (now == last_pulse);
    last_pulse  = now;
    return stuck;
}

void Motor_Init(void) {
    Motor_InitTick();
    Motor_Stop();
    Encoder_Reset();
    motor_state = STATE_IDLE;
    // STBY 引脚已取消，不再设置
}

void Motor_Forward(uint16_t speed) {
    motor_state = STATE_IDLE;
    DL_GPIO_setPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN_0_PIN);
    DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN_1_PIN);
    DL_GPIO_setPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN_2_PIN);
    DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN_3_PIN);
    Motor_SetLeftPWM(speed);
    Motor_SetRightPWM(speed);
}

void Motor_Stop(void) {
    motor_state = STATE_IDLE;
    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN_0_PIN | MOTOR_AIN2_PIN_1_PIN);
    DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN_2_PIN | MOTOR_BIN2_PIN_3_PIN);
    Motor_SetLeftPWM(0);
    Motor_SetRightPWM(0);
}

void Motor_Turn_Left(uint16_t speed) {
    motor_state = STATE_IDLE;
    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN_0_PIN | MOTOR_AIN2_PIN_1_PIN);
    Motor_SetLeftPWM(0);
    DL_GPIO_setPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN_2_PIN);
    DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN_3_PIN);
    Motor_SetRightPWM(speed);
}

void Motor_Turn_Right(uint16_t speed) {
    motor_state = STATE_IDLE;
    DL_GPIO_setPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN_0_PIN);
    DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN_1_PIN);
    Motor_SetLeftPWM(speed);
    DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN_2_PIN | MOTOR_BIN2_PIN_3_PIN);
    Motor_SetRightPWM(0);
}

void Motor_GoDistance(uint32_t distance_mm, uint16_t speed) {
    Encoder_Reset();
    Motor_Forward(speed);
    while (Encoder_GetDistanceMM() < distance_mm) { for (volatile uint32_t i = 0; i < 100; i++); }
    Motor_Stop();
}

void Motor_GoDistanceAsync(uint32_t distance_mm, uint16_t speed, uint32_t timeout_msec) {
    if (motor_state != STATE_IDLE) return;
    Encoder_Reset();
    Motor_Forward(speed);
    target_pulse = (uint32_t)(distance_mm / DIST_PER_PULSE);
    start_tick = get_tick_ms();
    timeout_ms = timeout_msec;
    motor_state = STATE_MOVING_ASYNC;
    last_pulse = Encoder_GetPulse();
}

bool Motor_IsMoving(void) { return (motor_state != STATE_IDLE); }

void Motor_Tick(void) {
    if (motor_state != STATE_MOVING_ASYNC) return;
    uint32_t now = get_tick_ms();
    int32_t  cur = Encoder_GetPulse();
    if ((uint32_t)cur >= target_pulse || (now - start_tick) >= timeout_ms) {
        Motor_Stop();
        motor_state = STATE_IDLE;
        return;
    }
    static uint32_t last_check = 0;
    if (now - last_check >= 200u) {
        if (cur == last_pulse) {
            Motor_Stop();
            motor_state = STATE_IDLE;
            return;
        }
        last_pulse = cur;
        last_check = now;
    }
}

uint16_t Motor_GetLeftDuty(void)  { return s_left_duty;  }
uint16_t Motor_GetRightDuty(void) { return s_right_duty; }

#define ENC_DEBOUNCE_MS   4U
void TIMG0_IRQHandler(void) {
    uint32_t status = DL_TimerG_getEnabledInterruptStatus(QEI_LEFT_INST, DL_TIMER_INTERRUPT_CC0_DN_EVENT);
    DL_TimerG_clearInterruptStatus(QEI_LEFT_INST, status);
    if (status & DL_TIMER_INTERRUPT_CC0_DN_EVENT) {
        uint32_t now = g_sysTickCount;
        if ((now - g_enc_ms_left) >= ENC_DEBOUNCE_MS) { g_pulse_left++; g_enc_ms_left = now; }
    }
}
void TIMG8_IRQHandler(void) {
    uint32_t status = DL_TimerG_getEnabledInterruptStatus(QEI_RIGHT_INST, DL_TIMER_INTERRUPT_CC1_DN_EVENT);
    DL_TimerG_clearInterruptStatus(QEI_RIGHT_INST, status);
    if (status & DL_TIMER_INTERRUPT_CC1_DN_EVENT) {
        uint32_t now = g_sysTickCount;
        if ((now - g_enc_ms_right) >= ENC_DEBOUNCE_MS) { g_pulse_right++; g_enc_ms_right = now; }
    }
}
uint32_t Encoder_GetLeftPulse(void)  { return g_pulse_left;  }
uint32_t Encoder_GetRightPulse(void) { return g_pulse_right; }