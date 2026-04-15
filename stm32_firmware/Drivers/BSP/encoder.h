#ifndef __ENCODER_H
#define __ENCODER_H
#include "stm32f4xx_hal.h"

void Encoder_Init(void);
int32_t GetMotorA_Count(void); // 返回带符号计数
int32_t GetMotorB_Count(void);

float GetMotorA_SpeedRPM(void);
float GetMotorB_SpeedRPM(void);

int32_t GetMotorA_TotalCount(void);
int32_t GetMotorB_TotalCount(void);

#endif
