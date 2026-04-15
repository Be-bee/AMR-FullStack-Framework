#include "motor.h"
#include "pwm.h"

/* 电机控制 GPIO */
void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);
}

void Motor_Init(void)
{
    MX_GPIO_Init();   // 初始化 GPIO
    MX_TIM2_Init();   // PWM A
    MX_TIM3_Init();   // PWM B

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

    HAL_GPIO_WritePin(STBY_GPIO_PORT, STBY_PIN, GPIO_PIN_SET); // 使能驱动
}

void MotorA_SetSpeed(int16_t speed)
{
    if(speed >= 0) // 正PWM指令 -> 对应硬件的反转电平
    {
        HAL_GPIO_WritePin(AIN1_GPIO_PORT, AIN1_PIN, GPIO_PIN_SET); // AIN1 HIGH
        HAL_GPIO_WritePin(AIN2_GPIO_PORT, AIN2_PIN, GPIO_PIN_RESET);   // AIN2 LOW
    }
    else // 负PWM指令 -> 对应硬件的正转电平
    {
        HAL_GPIO_WritePin(AIN1_GPIO_PORT, AIN1_PIN, GPIO_PIN_RESET);   // AIN1 LOW
        HAL_GPIO_WritePin(AIN2_GPIO_PORT, AIN2_PIN, GPIO_PIN_SET); // AIN2 HIGH
        speed = -speed;
    }

    if(speed > 1000) speed = 1000;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, speed);
}

void MotorB_SetSpeed(int16_t speed)
{
    if(speed >= 0) // 正PWM指令 -> 对应硬件的反转电平
    {
        HAL_GPIO_WritePin(BIN1_GPIO_PORT, BIN1_PIN, GPIO_PIN_SET); // BIN1 HIGH
        HAL_GPIO_WritePin(BIN2_GPIO_PORT, BIN2_PIN, GPIO_PIN_RESET);   // BIN2 LOW
    }
    else // 负PWM指令 -> 对应硬件的正转电平
    {
        HAL_GPIO_WritePin(BIN1_GPIO_PORT, BIN1_PIN, GPIO_PIN_RESET);   // BIN1 LOW
        HAL_GPIO_WritePin(BIN2_GPIO_PORT, BIN2_PIN, GPIO_PIN_SET); // BIN2 HIGH
        speed = -speed;
    }

    if(speed > 1000) speed = 1000;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, speed);
}


