#ifndef __PID_H
#define __PID_H

#include "stdint.h"
#include "stm32f4xx_hal.h" // 保持你原来的 include

/*
 * @brief  初始化PID控制器和ADC
 * @note   你原来的头文件有 Voltage_ADC_Init，但 main.c 调用了 PID_Init。
 * 我们遵循 main.c，在 PID_Init 内部实现 ADC 初始化。
 */
void PID_Init(void);

/**
 * @brief  计算电机A的PID+FF输出 (状态感知)
 * @param  target_rpm 目标RPM
 * @param  current_rpm 编码器反馈的当前RPM
 * @param  voltage 电池电压
 * @retval 最终的PWM值 (-1000 到 1000)
 */
int16_t PID_ComputeA(float target_rpm, float current_rpm, float voltage);

/**
 * @brief  计算电机B的PID+FF输出 (状态感知)
 * @param  target_rpm 目标RPM
 * @param  current_rpm 编码器反馈的当前RPM
 * @param  voltage 电池电压
 * @retval 最终的PWM值 (-1000 到 1000)
 */
int16_t PID_ComputeB(float target_rpm, float current_rpm, float voltage);

/**
 * @brief  获取电池电压
 * @note   这个函数在你的 main.c 中被调用，在 pid.c 中实现
 * @retval 电池电压值
 */
float Get_Battery_Voltage(void);

/**
 * @brief  设置目标速度 (核心：运动状态机在这里)
 * @param  speedA A轮的目标RPM
 * @param  speedB B轮的目标RPM
 */
void PID_SetTargetSpeed(float speedA, float speedB);

/**
 * @brief  获取当前A轮的目标速度
 */
float PID_GetTargetSpeedA(void);

/**
 * @brief  获取当前B轮的目标速度
 */
float PID_GetTargetSpeedB(void);

#endif // __PID_H
