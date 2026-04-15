#ifndef __USART2_H
#define __USART2_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdio.h>

#define USART2_RXBUFFERSIZE 64
#define USART2_TX_DMA_BUFSIZE 512

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;

extern volatile uint8_t g_usart2_rx_flag; 
extern char g_usart2_command_to_parse[USART2_RXBUFFERSIZE];

void USART2_Init(uint32_t baudrate);
void USART2_SendString(const char *str);
void Parse_USART2_Command(void);

void USART2_CheckTxComplete(void);
void USART2_GetStats(uint32_t *start, uint32_t *done, uint32_t *timeout);  // ? 改成3个参数

#endif
