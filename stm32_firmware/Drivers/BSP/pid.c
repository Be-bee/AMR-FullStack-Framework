#include "pid.h"
#include <math.h>

// ===================================================================
// 核心：双模态标定参数 (基于 2025-11-12 的标定数据)
// ===================================================================

// --- 模式 1：前进/后退 (FORWARD/BACKWARD) ---
// (基于 PWM 300-700 档位拟合)
#define PID_KP_FWD  0.5f  // (保留旧值，稍后微调)
#define PID_KI_FWD  0.5f  // (保留旧值，稍后微调)
#define PID_KD_FWD  0.0f
// (K/B 基于地上数据计算)
#define K_FWD_POS   1.68f
#define B_FWD_POS   -2.5f
#define K_FWD_NEG   1.67f
#define B_FWD_NEG   10.0f

// --- 模式 2：旋转 (ROTATE) ---
// (基于 PWM 400-800 档位拟合)
#define PID_KP_ROT  0.6f  // (保留旧值，稍后微调)
#define PID_KI_ROT  1.0f  // (保留旧值，稍后微调)
#define PID_KD_ROT  0.0f
// (K/B 基于地上数据计算 - B 值很大是正常的，这是滑动摩擦)
#define K_ROT_POS   1.70f
#define B_ROT_POS   -181.5f
#define K_ROT_NEG   1.55f
#define B_ROT_NEG   98.0f

// ===================================================================
// 系统和模型参数
// ===================================================================
// 【!! 关键 !!】 你的 main.c 使用 HAL_Delay(50)，所以 DT 必须是 0.05
#define SAMPLE_DT 0.05f         // 50ms 采样周期

// 【!! 关键 !!】 使用你数据中的平均电压作为标称电压
#define VOLTAGE_NOMINAL 9.9f

#define INTEGRAL_LIMIT 200.0f
#define TARGET_CHANGE_THRESHOLD 50.0f
#define SPEED_DEADZONE 2.0f     // 目标RPM死区
#define PWM_MIN_THRESHOLD 50      // 最小启动PWM (物理死区)
#define VOLTAGE_COMP_THRESHOLD 80.0f
#define VOLTAGE_MIN 6.0f
#define FF_MAX_DELTA 1000.0f    // 前馈斜率限制

// ===================================================================
// 运动状态机定义 (文件内私有)
// ===================================================================
typedef enum {
    STATE_STOPPED,  // 停止
    STATE_FORWARD,  // 前进
    STATE_BACKWARD, // 后退
    STATE_ROTATE    // 旋转
} RobotState_t;

// ===================================================================
// 文件内静态变量 (状态变量)
// ===================================================================
static float integralA = 0;
static float integralB = 0;
static float targetSpeedA = 0;
static float targetSpeedB = 0;
static float last_feedforwardA = 0;
static float last_feedforwardB = 0;
static float last_derivativeA = 0;
static float last_derivativeB = 0;

// 状态机变量
static RobotState_t currentState = STATE_STOPPED;
static RobotState_t lastState = STATE_STOPPED;

// ADC 句柄 (文件内私有)
static ADC_HandleTypeDef hadc3;

// ===================================================================
// 函数实现
// ===================================================================

/**
 * @brief  HAL ADC 回调
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    (void)hadc;
}

/**
 * @brief  初始化PID控制器和ADC (实现你头文件的 PID_Init)
 */
void PID_Init(void)
{
    // 重置所有状态变量
    integralA = 0;
    integralB = 0;
    targetSpeedA = 0;
    targetSpeedB = 0;
    last_feedforwardA = 0;
    last_feedforwardB = 0;
    last_derivativeA = 0;
    last_derivativeB = 0;
    
    currentState = STATE_STOPPED;
    lastState = STATE_STOPPED;

    // --- ADC 初始化 (来自你的旧代码) ---
    __HAL_RCC_ADC3_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

    hadc3.Instance = ADC3;
    hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc3.Init.Resolution = ADC_RESOLUTION_12B;
    hadc3.Init.ScanConvMode = DISABLE;
    hadc3.Init.ContinuousConvMode = DISABLE;
    hadc3.Init.DiscontinuousConvMode = DISABLE;
    hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc3.Init.NbrOfConversion = 1;
    HAL_ADC_Init(&hadc3);
}

/**
 * @brief  获取电池电压 (实现你头文件的 Get_Battery_Voltage)
 */
float Get_Battery_Voltage(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_4;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    HAL_ADC_ConfigChannel(&hadc3, &sConfig);

    HAL_ADC_Start(&hadc3);
    HAL_ADC_PollForConversion(&hadc3, HAL_MAX_DELAY);
    uint16_t adc_val = HAL_ADC_GetValue(&hadc3);
    HAL_ADC_Stop(&hadc3);

    float v_adc = (adc_val / 4095.0f) * 3.3f;
    float v_bat = v_adc * 11.0f;
    if (v_bat < 1.0f) v_bat = 1.0f; // 避免除零或无效值
    return v_bat;
}

/**
 * @brief  设置目标速度 (实现你头文件的 PID_SetTargetSpeed)
 */
void PID_SetTargetSpeed(float speedA, float speedB)
{
    // --- 1. 保留你原有的“大变化重置积分”逻辑 ---
    if (speedA != targetSpeedA) 
    {
        if ((speedA * targetSpeedA < 0) || (fabs(speedA - targetSpeedA) > TARGET_CHANGE_THRESHOLD) || speedA == 0) 
        {
            integralA = 0;
            last_feedforwardA = 0;
            last_derivativeA = 0; 
        }
    }
    if (speedB != targetSpeedB)
    {
        if ((speedB * targetSpeedB < 0) || (fabs(speedB - targetSpeedB) > TARGET_CHANGE_THRESHOLD) || speedB == 0)
        {
            integralB = 0;
            last_feedforwardB = 0;
            last_derivativeB = 0; 
        }
    }

    targetSpeedA = speedA;
    targetSpeedB = speedB;

    // --- 2. 核心修改：检测运动状态 ---
    lastState = currentState;

    if (fabs(speedA) < SPEED_DEADZONE && fabs(speedB) < SPEED_DEADZONE) {
        currentState = STATE_STOPPED;
    } 
    else if (speedA * speedB < -SPEED_DEADZONE) { 
        currentState = STATE_ROTATE;
    } 
    else if (speedA > 0 && speedB > 0) {
        currentState = STATE_FORWARD;
    } 
    else if (speedA < 0 && speedB < 0) {
        currentState = STATE_BACKWARD;
    }
    
    // --- 3. 核心修改：如果工况切换，必须重置积分 ---
    if (currentState != lastState && currentState != STATE_STOPPED) {
        integralA = 0;
        integralB = 0;
        last_feedforwardA = 0;
        last_feedforwardB = 0;
        last_derivativeA = 0;
        last_derivativeB = 0;
    }
}


/**
 * @brief  计算电机A的PID输出值 (实现你头文件的 PID_ComputeA)
 */
int16_t PID_ComputeA(float target_rpm, float current_rpm, float voltage)
{
    if (fabs(target_rpm) < SPEED_DEADZONE) {
        integralA = 0;
        return 0;
    }

    float error = target_rpm - current_rpm;
    integralA += error * SAMPLE_DT; // DT 必须是 0.05f

    static float last_current_rpm_A = 0;
    float derivative = (current_rpm - last_current_rpm_A) / SAMPLE_DT;
    last_current_rpm_A = current_rpm;
    derivative = 0.7f * derivative + 0.3f * last_derivativeA;
    last_derivativeA = derivative;

    // --- 3. 核心修改：根据状态选择参数 ---
    float Kp, Ki, Kd;
    float K_pos, B_pos, K_neg, B_neg;

    if (currentState == STATE_ROTATE) {
        Kp = PID_KP_ROT;
        Ki = PID_KI_ROT;
        Kd = PID_KD_ROT;
        // 旋转时，A轮可能正转也可能反转
        if (target_rpm >= 0) {
             K_pos = K_ROT_POS; B_pos = B_ROT_POS;
        } else {
             K_neg = K_ROT_NEG; B_neg = B_ROT_NEG;
        }
    } else { 
        // 默认使用前进/后退模型
        Kp = PID_KP_FWD;
        Ki = PID_KI_FWD;
        Kd = PID_KD_FWD;
        if (target_rpm >= 0) {
             K_pos = K_FWD_POS; B_pos = B_FWD_POS;
        } else {
             K_neg = K_FWD_NEG; B_neg = B_FWD_NEG;
        }
    }

    // --- 4. 前馈计算 (FF) ---
    // 【!! 关键：删除了 ff_target *= 0.17f !!】
    float ff_target;
    if (target_rpm >= 0) {
        ff_target = (target_rpm - B_pos) / K_pos;
    } else {
        ff_target = (target_rpm - B_neg) / K_neg;
    }

    // (保持你原来的前馈斜率限制)
    if (ff_target > last_feedforwardA + FF_MAX_DELTA) ff_target = last_feedforwardA + FF_MAX_DELTA;
    else if (ff_target < last_feedforwardA - FF_MAX_DELTA) ff_target = last_feedforwardA - FF_MAX_DELTA;
    last_feedforwardA = ff_target;

    // --- 5. PID 计算 ---
    float pid = Kp * error + Ki * integralA - (Kd * derivative);

    // --- 6. 最终 PWM = FF + PID ---
    float pwm = ff_target + pid;

    // --- 7. 电压补偿 (保持不变) ---
    if (fabs(target_rpm) >= VOLTAGE_COMP_THRESHOLD) {
        if (voltage < VOLTAGE_MIN) voltage = VOLTAGE_MIN;
        float voltage_factor = VOLTAGE_NOMINAL / voltage;
        if (voltage_factor > 1.2f) voltage_factor = 1.2f;
        pwm *= voltage_factor;
    }

    // --- 8. PWM 限幅 (保持不变) ---
    float pwm_limited = pwm;
    if (pwm_limited > 1000) pwm_limited = 1000;
    else if (pwm_limited < -1000) pwm_limited = -1000;

    // --- 9. 抗积分饱和 (Anti-Windup) (保持不变) ---
    float Kc = Ki;
    integralA -= Kc * (pwm - pwm_limited) * SAMPLE_DT;
    if (integralA > INTEGRAL_LIMIT) integralA = INTEGRAL_LIMIT;
    else if (integralA < -INTEGRAL_LIMIT) integralA = -INTEGRAL_LIMIT;

    // --- 10. 物理死区/最小PWM (保持不变) ---
    if (pwm_limited > 0 && pwm_limited < PWM_MIN_THRESHOLD) {
        pwm_limited = PWM_MIN_THRESHOLD;
    } else if (pwm_limited < 0 && pwm_limited > -PWM_MIN_THRESHOLD) {
        pwm_limited = -PWM_MIN_THRESHOLD;
    }

    return (int16_t)pwm_limited;
}

/**
 * @brief  计算电机B的PID输出值 (实现你头文件的 PID_ComputeB)
 */
int16_t PID_ComputeB(float target_rpm, float current_rpm, float voltage)
{
    if (fabs(target_rpm) < SPEED_DEADZONE) {
        integralB = 0;
        return 0;
    }

    float error = target_rpm - current_rpm;
    integralB += error * SAMPLE_DT; // DT 必须是 0.05f

    static float last_current_rpm_B = 0;
    float derivative = (current_rpm - last_current_rpm_B) / SAMPLE_DT;
    last_current_rpm_B = current_rpm;
    derivative = 0.7f * derivative + 0.3f * last_derivativeB;
    last_derivativeB = derivative;

    // --- 3. 核心修改：根据状态选择参数 ---
    float Kp, Ki, Kd;
    float K_pos, B_pos, K_neg, B_neg;

    if (currentState == STATE_ROTATE) {
        Kp = PID_KP_ROT;
        Ki = PID_KI_ROT;
        Kd = PID_KD_ROT;
        // 旋转时，B轮可能正转也可能反转
        if (target_rpm >= 0) {
             K_pos = K_ROT_POS; B_pos = B_ROT_POS;
        } else {
             K_neg = K_ROT_NEG; B_neg = B_ROT_NEG;
        }
    } else { 
        // 默认使用前进/后退模型
        Kp = PID_KP_FWD;
        Ki = PID_KI_FWD;
        Kd = PID_KD_FWD;
        if (target_rpm >= 0) {
             K_pos = K_FWD_POS; B_pos = B_FWD_POS;
        } else {
             K_neg = K_FWD_NEG; B_neg = B_FWD_NEG;
        }
    }

    // --- 4. 前馈计算 (FF) ---
    // 【!! 关键：删除了 ff_target *= 0.17f !!】
    float ff_target;
    if (target_rpm >= 0) {
        ff_target = (target_rpm - B_pos) / K_pos;
    } else {
        ff_target = (target_rpm - B_neg) / K_neg;
    }

    // (保持你原来的前馈斜率限制)
    if (ff_target > last_feedforwardB + FF_MAX_DELTA) ff_target = last_feedforwardB + FF_MAX_DELTA;
    else if (ff_target < last_feedforwardB - FF_MAX_DELTA) ff_target = last_feedforwardB - FF_MAX_DELTA;
    last_feedforwardB = ff_target;

    // --- 5. PID 计算 ---
    float pid = Kp * error + Ki * integralB - (Kd * derivative);

    // --- 6. 最终 PWM = FF + PID ---
    float pwm = ff_target + pid;

    // (7, 8, 9, 10... 剩余逻辑与 ComputeA 相同)
    // ... (电压补偿)
    if (fabs(target_rpm) >= VOLTAGE_COMP_THRESHOLD) {
        if (voltage < VOLTAGE_MIN) voltage = VOLTAGE_MIN;
        float voltage_factor = VOLTAGE_NOMINAL / voltage;
        if (voltage_factor > 1.2f) voltage_factor = 1.2f;
        pwm *= voltage_factor;
    }
    
    // ... (PWM 限幅)
    float pwm_limited = pwm;
    if (pwm_limited > 1000) pwm_limited = 1000;
    else if (pwm_limited < -1000) pwm_limited = -1000;

    // ... (抗积分饱和)
    float Kc = Ki;
    integralB -= Kc * (pwm - pwm_limited) * SAMPLE_DT;
    if (integralB > INTEGRAL_LIMIT) integralB = INTEGRAL_LIMIT;
    else if (integralB < -INTEGRAL_LIMIT) integralB = -INTEGRAL_LIMIT;

    // ... (物理死区)
    if (pwm_limited > 0 && pwm_limited < PWM_MIN_THRESHOLD) {
        pwm_limited = PWM_MIN_THRESHOLD;
    } else if (pwm_limited < 0 && pwm_limited > -PWM_MIN_THRESHOLD) {
        pwm_limited = -PWM_MIN_THRESHOLD;
    }
    
    return (int16_t)pwm_limited;
}

/**
 * @brief  获取当前A轮的目标速度
 */
float PID_GetTargetSpeedA(void)
{
    return targetSpeedA;
}

/**
 * @brief  获取当前B轮的目标速度
 */
float PID_GetTargetSpeedB(void)
{
    return targetSpeedB;
}
