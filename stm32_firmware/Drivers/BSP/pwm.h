#ifndef __PWM_H
#define __PWM_H

#include "stm32f4xx_hal.h"

/* 外部 TIM 句柄 */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;

/* PWM 初始化 */
void MX_TIM2_Init(void); // PA1 -> MotorA
void MX_TIM3_Init(void); // PA7 -> MotorB

#endif
