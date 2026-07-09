#include "stm32f10x.h"                  // Device header
#include "PWM.h"

static int16_t Motor_Limit(int16_t pwm)
{
    if (pwm > 100) { return 100; }
    if (pwm < -100) { return -100; }
    return pwm;
}

void Motor_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    PWM_Init();
    Motor_SetPWM(1, 0);
    Motor_SetPWM(2, 0);
}

void Motor_SetPWM(uint8_t n, int16_t PWM)
{
    PWM = Motor_Limit(PWM);

    if (n == 1)
    {
        if (PWM >= 0)
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_12);
            GPIO_ResetBits(GPIOB, GPIO_Pin_13);
            PWM_SetCompare1((uint16_t)PWM);
        }
        else
        {
            GPIO_ResetBits(GPIOB, GPIO_Pin_12);
            GPIO_SetBits(GPIOB, GPIO_Pin_13);
            PWM_SetCompare1((uint16_t)(-PWM));
        }
    }
    else if (n == 2)
    {
        if (PWM >= 0)
        {
            GPIO_ResetBits(GPIOB, GPIO_Pin_14);
            GPIO_SetBits(GPIOB, GPIO_Pin_15);
            PWM_SetCompare2((uint16_t)PWM);
        }
        else
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_14);
            GPIO_ResetBits(GPIOB, GPIO_Pin_15);
            PWM_SetCompare2((uint16_t)(-PWM));
        }
    }
}
