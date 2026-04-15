#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f4xx_hal.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
// 电机A引脚
#define PWMA_GPIO_PORT   GPIOA
#define PWMA_PIN         GPIO_PIN_1
#define AIN1_GPIO_PORT   GPIOC
#define AIN1_PIN         GPIO_PIN_3
#define AIN2_GPIO_PORT   GPIOA
#define AIN2_PIN         GPIO_PIN_4
#define STBY_GPIO_PORT   GPIOA
#define STBY_PIN         GPIO_PIN_5

// 电机B引脚
#define PWMB_GPIO_PORT   GPIOA
#define PWMB_PIN         GPIO_PIN_7
#define BIN1_GPIO_PORT   GPIOC
#define BIN1_PIN         GPIO_PIN_4
#define BIN2_GPIO_PORT   GPIOC
#define BIN2_PIN         GPIO_PIN_5

void MX_GPIO_Init(void);
void Motor_Init(void);
void MotorA_SetSpeed(int16_t speed); // speed正负表示方向
void MotorB_SetSpeed(int16_t speed);


#endif
