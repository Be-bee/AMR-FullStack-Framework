#include "stm32f4xx_hal.h"
#include "system_stm32.h"
#include "motor.h"
#include "usart.h"
#include "usart2.h"
#include "delay.h"
#include "pwm.h"
#include "encoder.h"
#include "pid.h"
#include "led.h"

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    Motor_Init();
    Encoder_Init();
    usart_init(115200);
    USART2_Init(115200);
    delay_init(168);
    PID_Init();
    led_init();

    uint32_t last_print_tick = 0;  // 调试统计用

    while(1)
    {
        Parse_USART2_Command();
        USART2_CheckTxComplete();  // 轮询检查TX完成
        
        float voltage = Get_Battery_Voltage();

        float currentA = GetMotorA_SpeedRPM();
        float currentB = GetMotorB_SpeedRPM();
        float targetA = PID_GetTargetSpeedA();
        float targetB = PID_GetTargetSpeedB();

        int16_t pwmA = PID_ComputeA(targetA, currentA, voltage);
        int16_t pwmB = PID_ComputeB(targetB, currentB, voltage);

        MotorA_SetSpeed(pwmA);
        MotorB_SetSpeed(pwmB);

        int32_t pulseA = GetMotorA_TotalCount();
        int32_t pulseB = GetMotorB_TotalCount();

        // 拼JSON
        char msg[256];
        int msg_len = snprintf(msg, 256,
                "{\"A_rpm\":%.2f,\"A_target\":%.2f,"
                "\"B_rpm\":%.2f,\"B_target\":%.2f,"
                "\"V\":%.2f,\"pulseA\":%ld,\"pulseB\":%ld}\r\n",
                currentA, targetA, 
                currentB, targetB,
                voltage, (long)pulseA, (long)pulseB);

        if (msg_len > 0 && msg_len < sizeof(msg)) {
            USART2_SendString(msg);
        }
        
        /* 调试统计（每5秒打印一次） */
        if (HAL_GetTick() - last_print_tick > 5000) {
            uint32_t start, done, timeout;
            USART2_GetStats(&start, &done, &timeout);
            printf("TX: Start=%lu, Done=%lu, Timeout=%lu\n", start, done, timeout);
            last_print_tick = HAL_GetTick();
        }
        
        LED0_TOGGLE();
        HAL_Delay(50);
    }
}
