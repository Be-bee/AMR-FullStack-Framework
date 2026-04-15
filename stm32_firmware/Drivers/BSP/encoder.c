#include "encoder.h"
#include "stm32f4xx_hal.h"

TIM_HandleTypeDef htim4_encoder; // A电机
TIM_HandleTypeDef htim8_encoder; // B电机

static int16_t lastCountA_speed = 0;
static int16_t lastCountB_speed = 0;

static int16_t lastCountA_total = 0;
static int16_t lastCountB_total = 0;

#define ENCODER_LINES   500
#define REDUCTION_RATIO 30
#define SAMPLE_TIME_S   0.01f

static int32_t totalCountA = 0;
static int32_t totalCountB = 0;

int32_t GetMotorA_TotalCount(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim4_encoder);
    int16_t delta = cnt - lastCountA_total;
    lastCountA_total = cnt;

    if(delta > 32767) delta -= 65536;
    else if(delta < -32768) delta += 65536;

    totalCountA += delta;
    return totalCountA;
}

int32_t GetMotorB_TotalCount(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim8_encoder);
    int16_t delta = cnt - lastCountB_total;
    lastCountB_total = cnt;

    if(delta > 32767) delta -= 65536;
    else if(delta < -32768) delta += 65536;

    totalCountB += delta;
    return totalCountB;
}

void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    TIM_Encoder_InitTypeDef sConfig = {0};

    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // TIM4 Motor A PD12, PD13
    GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    htim4_encoder.Instance = TIM4;
    htim4_encoder.Init.Prescaler = 0;
    htim4_encoder.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4_encoder.Init.Period = 0xFFFF;
    htim4_encoder.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4_encoder.Init.RepetitionCounter = 0;
    htim4_encoder.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter = 0;
    sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter = 0;

    HAL_TIM_Encoder_Init(&htim4_encoder, &sConfig);
    HAL_TIM_Encoder_Start(&htim4_encoder, TIM_CHANNEL_ALL);

    // TIM8 Motor B PC6, PC7
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    htim8_encoder.Instance = TIM8;
    htim8_encoder.Init = htim4_encoder.Init;
    HAL_TIM_Encoder_Init(&htim8_encoder, &sConfig);
    HAL_TIM_Encoder_Start(&htim8_encoder, TIM_CHANNEL_ALL);

    lastCountA_speed = (int16_t)__HAL_TIM_GET_COUNTER(&htim4_encoder);
    lastCountB_speed = (int16_t)__HAL_TIM_GET_COUNTER(&htim8_encoder);
    lastCountA_total = lastCountA_speed;
    lastCountB_total = lastCountB_speed;
}

int32_t GetMotorA_Count(void)
{
    return (int16_t)__HAL_TIM_GET_COUNTER(&htim4_encoder);
}

int32_t GetMotorB_Count(void)
{
    return (int16_t)__HAL_TIM_GET_COUNTER(&htim8_encoder);
}

float GetMotorA_SpeedRPM(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim4_encoder);
    int16_t delta = cnt - lastCountA_speed;

    if(delta > 32767) delta -= 65536;
    else if(delta < -32768) delta += 65536;

    lastCountA_speed = cnt;

    float rev = (float)delta / (ENCODER_LINES * 4);
    float rpm = rev * 60.0f / (SAMPLE_TIME_S * REDUCTION_RATIO);

    static float rpm_filtered = 0;
    const float alpha = 0.2f;
    rpm_filtered = rpm_filtered * (1 - alpha) + rpm * alpha;
    return rpm_filtered;
}

float GetMotorB_SpeedRPM(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim8_encoder);
    int16_t delta = cnt - lastCountB_speed;

    if(delta > 32767) delta -= 65536;
    else if(delta < -32768) delta += 65536;

    lastCountB_speed = cnt;

    float rev = (float)delta / (ENCODER_LINES * 4);
    float rpm = rev * 60.0f / (SAMPLE_TIME_S * REDUCTION_RATIO);

    static float rpm_filtered = 0;
    const float alpha = 0.2f;
    rpm_filtered = rpm_filtered * (1 - alpha) + rpm * alpha;
    return rpm_filtered;
}
