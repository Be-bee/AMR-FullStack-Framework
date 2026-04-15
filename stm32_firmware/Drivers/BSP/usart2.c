#include "usart2.h"
#include "pid.h"
#include <string.h>

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;
DMA_HandleTypeDef hdma_usart2_rx;

static uint8_t rx_dma_buffer[USART2_RXBUFFERSIZE];
volatile uint8_t g_usart2_rx_flag = 0;
char g_usart2_command_to_parse[USART2_RXBUFFERSIZE];

static uint8_t tx_dma_buffer[USART2_TX_DMA_BUFSIZE];  // 改成单缓冲
static volatile uint8_t tx_dma_busy = 0;
static uint32_t tx_start_tick = 0;

static uint32_t tx_start_count = 0;
static uint32_t tx_complete_count = 0;
static uint32_t tx_timeout_count = 0;

void Error_Handler(void) { while(1) {} }

/* ========== USART2 初始化 ========== */
void USART2_Init(uint32_t baudrate)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = baudrate;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if(HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();

    /* TX DMA */
    hdma_usart2_tx.Instance = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if(HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) Error_Handler();
    __HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);

    /* RX DMA */
    hdma_usart2_rx.Instance = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode = DMA_NORMAL;
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if(HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) Error_Handler();
    __HAL_LINKDMA(&huart2, hdmarx, hdma_usart2_rx);

    /* 中断配置 */
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart2, rx_dma_buffer, USART2_RXBUFFERSIZE);
}

/*  手动启动DMA传输（绕过HAL库） */
static void DMA_Start_IT(DMA_Stream_TypeDef *DMA_Streamx, uint32_t src, uint32_t dst, uint32_t size)
{
    /* 1. 禁用DMA流 */
    DMA_Streamx->CR &= ~DMA_SxCR_EN;
    while(DMA_Streamx->CR & DMA_SxCR_EN);  // 等待禁用完成
    
    /* 2. 清除所有中断标志 */
    if (DMA_Streamx == DMA1_Stream6) {
        DMA1->HIFCR = 0x3F << 16;  // 清除Stream6的所有标志
    }
    
    /* 3. 配置地址和数据量 */
    DMA_Streamx->M0AR = src;   // 源地址（内存）
    DMA_Streamx->PAR = dst;    // 目标地址（外设）
    DMA_Streamx->NDTR = size;  // 数据量
    
    /* 4. 使能传输完成中断 */
    DMA_Streamx->CR |= DMA_SxCR_TCIE;
    
    /* 5. 启动DMA */
    DMA_Streamx->CR |= DMA_SxCR_EN;
}

/* ========== DMA发送（手动控制版本） ========== */
void USART2_SendString(const char *str)
{
    uint16_t len = strlen(str);
    if (len == 0 || len >= USART2_TX_DMA_BUFSIZE) return;
    
    /* 如果忙，直接跳过（不等待） */
    if (tx_dma_busy) {
        return;
    }
    
    /* 复制数据 */
    memcpy(tx_dma_buffer, str, len);
    
    /* 清除UART的TC和IDLE标志 */
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_TC);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_IDLE);
    
    /* 使能UART的DMA发送 */
    SET_BIT(huart2.Instance->CR3, USART_CR3_DMAT);
    
    /* 启动DMA */
    tx_dma_busy = 1;
    tx_start_tick = HAL_GetTick();
    tx_start_count++;
    
    DMA_Start_IT(DMA1_Stream6, 
                 (uint32_t)tx_dma_buffer, 
                 (uint32_t)&(USART2->DR), 
                 len);
}

/* ? 轮询检查（主要依靠这个） */
void USART2_CheckTxComplete(void)
{
    if (!tx_dma_busy) return;
    
    /* 检测1: DMA流是否禁用（传输完成后会自动禁用） */
    if (!(DMA1_Stream6->CR & DMA_SxCR_EN)) {
        /* 检测2: UART的TC标志 */
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC)) {
            tx_dma_busy = 0;
            tx_complete_count++;
            
            /* 清除标志 */
            __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_TC);
            CLEAR_BIT(huart2.Instance->CR3, USART_CR3_DMAT);
            return;
        }
    }
    
    /* 超时保护（30ms） */
    if ((HAL_GetTick() - tx_start_tick) > 30) {
        /* 强制停止DMA */
        DMA1_Stream6->CR &= ~DMA_SxCR_EN;
        while(DMA1_Stream6->CR & DMA_SxCR_EN);
        
        /* 清除UART DMA使能 */
        CLEAR_BIT(huart2.Instance->CR3, USART_CR3_DMAT);
        
        tx_dma_busy = 0;
        tx_timeout_count++;
    }
}

/* ========== TX DMA中断（作为备用） ========== */
void DMA1_Stream6_IRQHandler(void)
{
    /* 检查传输完成标志 */
    if (DMA1->HISR & (1 << 21)) {  // TCIF6 (传输完成中断标志)
        /* 清除标志 */
        DMA1->HIFCR = (1 << 21);
        
        /* 标记完成 */
        if (tx_dma_busy) {
            tx_dma_busy = 0;
            tx_complete_count++;
            CLEAR_BIT(huart2.Instance->CR3, USART_CR3_DMAT);
        }
    }
    
    /* 处理其他中断 */
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

/* ========== RX IDLE中断（保持不变） ========== */
void USART2_IRQHandler(void)
{
    if(__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
        
        HAL_UART_DMAStop(&huart2);
        
        uint32_t recv_len = USART2_RXBUFFERSIZE - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
        
        if(recv_len > 0 && recv_len < USART2_RXBUFFERSIZE) {
            rx_dma_buffer[recv_len] = '\0';
            strncpy(g_usart2_command_to_parse, (char*)rx_dma_buffer, recv_len);
            g_usart2_rx_flag = 1;
        }
        
        HAL_UART_Receive_DMA(&huart2, rx_dma_buffer, USART2_RXBUFFERSIZE);
    }
    
    HAL_UART_IRQHandler(&huart2);
}

void Parse_USART2_Command(void)
{
    if (g_usart2_rx_flag == 1) {
        g_usart2_rx_flag = 0;
        
        if(g_usart2_command_to_parse[0] == 'V') {
            int speedA = 0, speedB = 0;
            if(sscanf(g_usart2_command_to_parse + 1, "%d,%d", &speedA, &speedB) == 2) {
                PID_SetTargetSpeed((float)speedA, (float)speedB);
            }
        }
    }
}

void USART2_GetStats(uint32_t *start, uint32_t *done, uint32_t *timeout)
{
    *start = tx_start_count;
    *done = tx_complete_count;
    *timeout = tx_timeout_count;
}

void DMA1_Stream5_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

/* ? 不再需要这个回调 */
// void HAL_UART_TxCpltCallback() { }
