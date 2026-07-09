#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "PID.h"
#include "Chassis.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

/*
 * Three-wheel chassis:
 *   - Front wheel: caster wheel, no control.
 *   - Rear left/right wheels: PWM motor drive + encoder feedback.
 *
 * Control structure:
 *   joystick LV -> forward speed command
 *   joystick RH -> turn command
 *   differential mixing -> left/right target speed
 *   left/right wheel speed PID -> PWM output
 */

volatile uint32_t g_ms = 0;
volatile uint8_t g_control_flag = 0;
volatile uint8_t g_oled_flag = 0;
volatile uint8_t g_send_flag = 0;

static uint32_t g_last_cmd_ms = 0;
static uint8_t g_display_enable = 1;

static void App_ParseBluePacket(char *packet);
static void App_ShowOLED(void);
static void App_SendTelemetry(void);

int main(void)
{
    OLED_Init();
    LED_Init();
    Key_Init();
    Motor_Init();
    Encoder_Init();
    Serial_Init();
    BlueSerial_Init();
    Chassis_Init();
    Timer_Init();

    OLED_Clear();
    OLED_Printf(0, 0, OLED_6X8, "TriChassis Ready");
    OLED_Printf(0, 16, OLED_6X8, "K1: Enable/Stop");
    OLED_Update();
    Delay_ms(500);

    while (1)
    {
        uint8_t key = Key_GetNum();
        if (key == 1)
        {
            if (Chassis_IsEnabled())
            {
                Chassis_Enable(0);
            }
            else
            {
                Chassis_Enable(1);
                g_last_cmd_ms = g_ms;
            }
        }

        if (Chassis_IsEnabled()) { LED_ON(); }
        else { LED_OFF(); }

        if (BlueSerial_RxFlag == 1)
        {
            char packet[100];
            strncpy(packet, BlueSerial_RxPacket, sizeof(packet) - 1);
            packet[sizeof(packet) - 1] = '\0';
            BlueSerial_RxFlag = 0;
            App_ParseBluePacket(packet);
        }

        /* Communication safety: stop when joystick packet is lost. */
        if (Chassis_IsEnabled() && (g_ms - g_last_cmd_ms > CHASSIS_CMD_TIMEOUT_MS))
        {
            Chassis_SetCommandFromJoystick(0, 0);
        }

        if (g_control_flag)
        {
            g_control_flag = 0;
            Chassis_Update();
        }

        if (g_oled_flag)
        {
            g_oled_flag = 0;
            if (g_display_enable) { App_ShowOLED(); }
        }

        if (g_send_flag)
        {
            g_send_flag = 0;
            App_SendTelemetry();
        }
    }
}

static void App_ParseBluePacket(char *packet)
{
    char *tag = strtok(packet, ",");
    if (tag == NULL) { return; }

    if (strcmp(tag, "joystick") == 0)
    {
        /* Packet format: [joystick,LH,LV,RH,RV]
         * LV: forward/backward, RH: left/right turn.
         */
        char *p_lh = strtok(NULL, ",");
        char *p_lv = strtok(NULL, ",");
        char *p_rh = strtok(NULL, ",");
        char *p_rv = strtok(NULL, ",");
        (void)p_lh;
        (void)p_rv;

        if (p_lv != NULL && p_rh != NULL)
        {
            int16_t lv = atoi(p_lv);
            int16_t rh = atoi(p_rh);
            if (lv > 100) lv = 100;
            if (lv < -100) lv = -100;
            if (rh > 100) rh = 100;
            if (rh < -100) rh = -100;

            Chassis_SetCommandFromJoystick((int8_t)lv, (int8_t)rh);
            g_last_cmd_ms = g_ms;
        }
    }
    else if (strcmp(tag, "key") == 0)
    {
        /* Supported examples:
         * [key,Run,down]      toggle enable
         * [key,Stop,down]     stop immediately
         * [key,OLED,down]     toggle OLED refresh
         */
        char *name = strtok(NULL, ",");
        char *action = strtok(NULL, ",");
        if (name == NULL || action == NULL) { return; }
        if (strcmp(action, "down") != 0) { return; }

        if (strcmp(name, "Run") == 0)
        {
            Chassis_Enable(!Chassis_IsEnabled());
            g_last_cmd_ms = g_ms;
        }
        else if (strcmp(name, "Stop") == 0)
        {
            Chassis_Enable(0);
        }
        else if (strcmp(name, "OLED") == 0)
        {
            g_display_enable = !g_display_enable;
        }
    }
    else if (strcmp(tag, "slider") == 0)
    {
        /* Online tuning. Example: [slider,LeftKp,16.0] */
        char *name = strtok(NULL, ",");
        char *value_s = strtok(NULL, ",");
        if (name == NULL || value_s == NULL) { return; }

        float value = atof(value_s);
        PID_t *left = Chassis_GetLeftPID();
        PID_t *right = Chassis_GetRightPID();

        if (strcmp(name, "LeftKp") == 0) { left->Kp = value; }
        else if (strcmp(name, "LeftKi") == 0) { left->Ki = value; }
        else if (strcmp(name, "LeftKd") == 0) { left->Kd = value; }
        else if (strcmp(name, "RightKp") == 0) { right->Kp = value; }
        else if (strcmp(name, "RightKi") == 0) { right->Ki = value; }
        else if (strcmp(name, "RightKd") == 0) { right->Kd = value; }
        else if (strcmp(name, "BothKp") == 0) { left->Kp = value; right->Kp = value; }
        else if (strcmp(name, "BothKi") == 0) { left->Ki = value; right->Ki = value; }
        else if (strcmp(name, "BothKd") == 0) { left->Kd = value; right->Kd = value; }
    }
}

static void App_ShowOLED(void)
{
    const Chassis_State_t *s = Chassis_GetState();
    PID_t *left = Chassis_GetLeftPID();
    PID_t *right = Chassis_GetRightPID();

    OLED_Clear();
    OLED_Printf(0, 0, OLED_6X8, "EN:%d PWM:%d", s->enable, CHASSIS_PWM_LIMIT);
    OLED_Printf(0, 8, OLED_6X8, "CMD F:%+4.1f", s->cmd_forward_rps);
    OLED_Printf(0, 16, OLED_6X8, "CMD T:%+4.1f", s->cmd_turn_rps);

    OLED_Printf(0, 28, OLED_6X8, "L T:%+4.1f", s->left_target_rps);
    OLED_Printf(64, 28, OLED_6X8, "A:%+4.1f", s->left_actual_rps);
    OLED_Printf(0, 38, OLED_6X8, "R T:%+4.1f", s->right_target_rps);
    OLED_Printf(64, 38, OLED_6X8, "A:%+4.1f", s->right_actual_rps);

    OLED_Printf(0, 50, OLED_6X8, "LP:%+4.0f RP:%+4.0f", left->Out, right->Out);
    OLED_Update();
}

static void App_SendTelemetry(void)
{
    const Chassis_State_t *s = Chassis_GetState();
    BlueSerial_Printf("[plot,%f,%f,%f,%f]",
                      s->left_target_rps,
                      s->left_actual_rps,
                      s->right_target_rps,
                      s->right_actual_rps);
}

void TIM1_UP_IRQHandler(void)
{
    static uint8_t control_cnt = 0;
    static uint8_t oled_cnt = 0;
    static uint8_t send_cnt = 0;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

        g_ms++;
        Key_Tick();

        control_cnt++;
        oled_cnt++;
        send_cnt++;

        if (control_cnt >= CHASSIS_CONTROL_PERIOD_MS)
        {
            control_cnt = 0;
            g_control_flag = 1;
        }

        if (oled_cnt >= 100)
        {
            oled_cnt = 0;
            g_oled_flag = 1;
        }

        if (send_cnt >= 100)
        {
            send_cnt = 0;
            g_send_flag = 1;
        }
    }
}
