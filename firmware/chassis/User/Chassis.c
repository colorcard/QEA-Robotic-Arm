#include "Chassis.h"
#include "Motor.h"
#include "Encoder.h"

static Chassis_State_t g_chassis;

static PID_t g_left_pid = {
    .Kp = 18.0f,
    .Ki = 1.2f,
    .Kd = 0.0f,
    .OutMax = CHASSIS_PWM_LIMIT,
    .OutMin = -CHASSIS_PWM_LIMIT,
    .IntegralMax = 80.0f,
    .DeadBand = 0.03f,
};

static PID_t g_right_pid = {
    .Kp = 18.0f,
    .Ki = 1.2f,
    .Kd = 0.0f,
    .OutMax = CHASSIS_PWM_LIMIT,
    .OutMin = -CHASSIS_PWM_LIMIT,
    .IntegralMax = 80.0f,
    .DeadBand = 0.03f,
};

static float Chassis_Abs(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static float Chassis_LimitFloat(float x, float min, float max)
{
    if (x > max) { return max; }
    if (x < min) { return min; }
    return x;
}

static int16_t Chassis_LimitPWM(float pwm)
{
    if (pwm > CHASSIS_PWM_LIMIT) { pwm = CHASSIS_PWM_LIMIT; }
    if (pwm < -CHASSIS_PWM_LIMIT) { pwm = -CHASSIS_PWM_LIMIT; }
    return (int16_t)pwm;
}

static float Chassis_Ramp(float current, float target, float step)
{
    if (target > current + step) { return current + step; }
    if (target < current - step) { return current - step; }
    return target;
}

static int8_t Chassis_ApplyDeadzone(int8_t value)
{
    if (value > -CHASSIS_JOYSTICK_DEADZONE && value < CHASSIS_JOYSTICK_DEADZONE)
    {
        return 0;
    }
    return value;
}

static float Chassis_EncoderToRps(int16_t encoder_delta)
{
    return (float)encoder_delta
           / CHASSIS_ENCODER_PPR
           / CHASSIS_MOTOR_REDUCTION_RATIO
           / CHASSIS_CONTROL_PERIOD_S;
}

void Chassis_Init(void)
{
    PID_Init(&g_left_pid);
    PID_Init(&g_right_pid);
    Chassis_Enable(0);
}

void Chassis_Enable(uint8_t enable)
{
    if (enable)
    {
        g_chassis.enable = 1;
        PID_Init(&g_left_pid);
        PID_Init(&g_right_pid);
        g_chassis.cmd_forward_rps = 0.0f;
        g_chassis.cmd_turn_rps = 0.0f;
        g_chassis.ramp_forward_rps = 0.0f;
        g_chassis.ramp_turn_rps = 0.0f;
    }
    else
    {
        Chassis_Stop();
    }
}

uint8_t Chassis_IsEnabled(void)
{
    return g_chassis.enable;
}

void Chassis_SetCommand(float forward_rps, float turn_rps)
{
    g_chassis.cmd_forward_rps = Chassis_LimitFloat(forward_rps,
                                                   -CHASSIS_FORWARD_MAX_RPS,
                                                   CHASSIS_FORWARD_MAX_RPS);
    g_chassis.cmd_turn_rps = Chassis_LimitFloat(turn_rps,
                                                -CHASSIS_TURN_MAX_DIFF_RPS,
                                                CHASSIS_TURN_MAX_DIFF_RPS);
}

void Chassis_SetCommandFromJoystick(int8_t forward, int8_t turn)
{
    forward = Chassis_ApplyDeadzone(forward);
    turn = Chassis_ApplyDeadzone(turn);

    Chassis_SetCommand((float)forward / 100.0f * CHASSIS_FORWARD_MAX_RPS,
                       (float)turn / 100.0f * CHASSIS_TURN_MAX_DIFF_RPS);
}

void Chassis_Update(void)
{
    g_chassis.left_actual_rps = Chassis_EncoderToRps(Encoder_Get(1));
    g_chassis.right_actual_rps = Chassis_EncoderToRps(Encoder_Get(2));

    if (!g_chassis.enable)
    {
        Motor_SetPWM(1, 0);
        Motor_SetPWM(2, 0);
        return;
    }

    g_chassis.ramp_forward_rps = Chassis_Ramp(g_chassis.ramp_forward_rps,
                                              g_chassis.cmd_forward_rps,
                                              CHASSIS_FORWARD_RAMP_STEP_RPS);
    g_chassis.ramp_turn_rps = Chassis_Ramp(g_chassis.ramp_turn_rps,
                                           g_chassis.cmd_turn_rps,
                                           CHASSIS_TURN_RAMP_STEP_RPS);

    /* Differential drive mixing:
     * forward > 0: both wheels move forward.
     * turn > 0: left wheel slows down, right wheel speeds up.
     * If the real turning direction is opposite, exchange the + and - signs below.
     */
    g_chassis.left_target_rps = g_chassis.ramp_forward_rps - g_chassis.ramp_turn_rps;
    g_chassis.right_target_rps = g_chassis.ramp_forward_rps + g_chassis.ramp_turn_rps;

    g_chassis.left_target_rps = Chassis_LimitFloat(g_chassis.left_target_rps,
                                                   -CHASSIS_FORWARD_MAX_RPS - CHASSIS_TURN_MAX_DIFF_RPS,
                                                   CHASSIS_FORWARD_MAX_RPS + CHASSIS_TURN_MAX_DIFF_RPS);
    g_chassis.right_target_rps = Chassis_LimitFloat(g_chassis.right_target_rps,
                                                    -CHASSIS_FORWARD_MAX_RPS - CHASSIS_TURN_MAX_DIFF_RPS,
                                                    CHASSIS_FORWARD_MAX_RPS + CHASSIS_TURN_MAX_DIFF_RPS);

    if (Chassis_Abs(g_chassis.left_target_rps) < CHASSIS_STOP_SPEED_RPS &&
        Chassis_Abs(g_chassis.left_actual_rps) < CHASSIS_STOP_SPEED_RPS)
    {
        PID_Init(&g_left_pid);
        g_chassis.left_pwm = 0;
    }
    else
    {
        g_left_pid.Target = g_chassis.left_target_rps;
        g_left_pid.Actual = g_chassis.left_actual_rps;
        PID_Update(&g_left_pid);
        g_chassis.left_pwm = Chassis_LimitPWM(g_left_pid.Out);
    }

    if (Chassis_Abs(g_chassis.right_target_rps) < CHASSIS_STOP_SPEED_RPS &&
        Chassis_Abs(g_chassis.right_actual_rps) < CHASSIS_STOP_SPEED_RPS)
    {
        PID_Init(&g_right_pid);
        g_chassis.right_pwm = 0;
    }
    else
    {
        g_right_pid.Target = g_chassis.right_target_rps;
        g_right_pid.Actual = g_chassis.right_actual_rps;
        PID_Update(&g_right_pid);
        g_chassis.right_pwm = Chassis_LimitPWM(g_right_pid.Out);
    }

    Motor_SetPWM(1, g_chassis.left_pwm);
    Motor_SetPWM(2, g_chassis.right_pwm);
}

void Chassis_Stop(void)
{
    g_chassis.enable = 0;
    g_chassis.cmd_forward_rps = 0.0f;
    g_chassis.cmd_turn_rps = 0.0f;
    g_chassis.ramp_forward_rps = 0.0f;
    g_chassis.ramp_turn_rps = 0.0f;
    g_chassis.left_target_rps = 0.0f;
    g_chassis.right_target_rps = 0.0f;
    g_chassis.left_pwm = 0;
    g_chassis.right_pwm = 0;
    PID_Init(&g_left_pid);
    PID_Init(&g_right_pid);
    Motor_SetPWM(1, 0);
    Motor_SetPWM(2, 0);
}

const Chassis_State_t *Chassis_GetState(void)
{
    return &g_chassis;
}

PID_t *Chassis_GetLeftPID(void)
{
    return &g_left_pid;
}

PID_t *Chassis_GetRightPID(void)
{
    return &g_right_pid;
}
