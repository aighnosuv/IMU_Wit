#ifndef RS485_H
#define RS485_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

// TODO: User should adjust these macros based on their hardware configuration
#define RS485_UART              huart1
#define RS485_DE_RE_PORT        GPIOA
#define RS485_DE_RE_PIN         GPIO_PIN_10
#define RS485_DMA_RX_STREAM     DMA2_Stream5
#define RS485_DMA_TX_STREAM     DMA2_Stream7

// External HAL handles (defined in main.c)
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;

// RS485 configuration
#define RS485_RX_BUFFER_SIZE    256
#define RS485_TX_BUFFER_SIZE    256
#define RS485_TIMEOUT_MS        100

// RS485 functions
void RS485_Init(void);
void RS485_SetTransmitMode(void);
void RS485_SetReceiveMode(void);
bool RS485_Transmit(uint8_t *data, uint16_t len);
bool RS485_IsTransmitting(void);
uint16_t RS485_GetReceivedData(uint8_t *buffer, uint16_t max_len);
void RS485_FlushRx(void);

// New DMA TX ring buffer functions
bool RS485_Enqueue(const uint8_t *frame, uint16_t len);
void RS485_ProcessTxRx(void); // Non-blocking TX/RX processing

// Interrupt handlers (called from stm32f4xx_it.c)
void RS485_UART_IdleCallback(void);
void RS485_UART_TxCpltCallback(void);
void RS485_DMA_RxCpltCallback(void);
void RS485_DMA_TxCpltCallback(void);

// Status functions
bool RS485_IsInitialized(void);
uint32_t RS485_GetRxFrameCount(void);
uint32_t RS485_GetTxFrameCount(void);
uint32_t RS485_GetErrorCount(void);
void RS485_RestartRx(void);  // Restart RX DMA if needed

#ifdef __cplusplus
}
#endif

#endif /* RS485_H */