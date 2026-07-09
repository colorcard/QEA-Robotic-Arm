#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "stm32f10x.h"
#include "PID.h"

/* ===== User parameters =====
 * Speed unit is wheel revolutions per second, not motor shaft revolutions.
 * CHASSIS_FORWARD_MAX_RPS decides max straight-line speed.
 * CHASSIS_TURN_MAX_DIFF_RPS decides max differential turning strength.
 * CHASSIS_PWM_LIMIT is a software protection limit. Increase carefully.
 */
#define CHASSIS_CONTROL_PERIOD_MS       50u
#define CHASSIS_CONTROL_PERIOD_S        0.05f
#define CHASSIS_CMD_TIMEOUT_MS          500u

#define CHASSIS_ENCODER_PPR             44.0f
#define CHASSIS_MOTOR_REDUCTION_RATIO   9.27666f

#define CHASSIS_FORWARD_MAX_RPS         4.0f
#define CHASSIS_TURN_MAX_DIFF_RPS       3.0f
#define CHASSIS_FORWARD_RAMP_STEP_RPS   0.15f
#define CHASSIS_TURN_RAMP_STEP_RPS      0.20f
#define CHASSIS_JOYSTICK_DEADZONE       5
#define CHASSIS_PWM_LIMIT               80
#define CHASSIS_STOP_SPEED_RPS          0.05f

typedef struct {
    uint8_t enable;

    float cmd_forward_rps;
    float cmd_turn_rps;
    float ramp_forward_rps;
    float ramp_turn_rps;

    float left_target_rps;
    float right_target_rps;
    float left_actual_rps;
    float right_actual_rps;

    int16_t left_pwm;
    int16_t right_pwm;
} Chassis_State_t;

void Chassis_Init(void);
void Chassis_Enable(uint8_t enable);
uint8_t Chassis_IsEnabled(void);
void Chassis_SetCommand(float forward_rps, float turn_rps);
void Chassis_SetCommandFromJoystick(int8_t forward, int8_t turn);
void Chassis_Update(void);
void Chassis_Stop(void);

const Chassis_State_t *Chassis_GetState(void);
PID_t *Chassis_GetLeftPID(void);
PID_t *Chassis_GetRightPID(void);

#endif
