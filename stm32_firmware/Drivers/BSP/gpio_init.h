#ifndef __GPIO_INIT_H
#define __GPIO_INIT_H

#include "stm32f4xx_hal.h"

/* GPIO 初始化 */
void MX_GPIO_Init(void);

/* PWM GPIO 单独初始化 */
void MX_GPIO_PWM_PA1_Init(void);
void MX_GPIO_PWM_PA7_Init(void);

#endif
