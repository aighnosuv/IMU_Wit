#include "rs485.h"
#include "stm32f4xx_hal.h"
#include <string.h>

// RS485 state
static volatile bool rs485_initialized = false;
static volatile bool rs485_transmitting = false;
static volatile uint16_t rx_write_pos = 0;
static volatile uint16_t rx_read_pos = 0;
static volatile uint32_t rx_frame_count = 0;
static volatile uint32_t tx_frame_count = 0;
static volatile uint32_t error_count = 0;

// Circular RX buffer
static uint8_t rx_buffer[RS485_RX_BUFFER_SIZE];
static uint8_t tx_buffer[RS485_TX_BUFFER_SIZE];

// TX Ring buffer for DMA
#define TX_RING_SIZE 512
#define MAX_FRAME_SIZE 256
static uint8_t tx_ring[TX_RING_SIZE];
static volatile uint16_t tx_ring_head = 0;
static volatile uint16_t tx_ring_tail = 0;
static volatile bool tx_busy = false;

void RS485_Init(void) {
    if (rs485_initialized) return;
    
    // Initialize state
    rs485_transmitting = false;
    rx_write_pos = 0;
    rx_read_pos = 0;
    rx_frame_count = 0;
    tx_frame_count = 0;
    error_count = 0;
    
    // Set to receive mode initially
    RS485_SetReceiveMode();
    
    // Start DMA circular reception
    HAL_UART_Receive_DMA(&RS485_UART, (uint8_t*)rx_buffer, RS485_RX_BUFFER_SIZE);
    
    // Enable UART IDLE interrupt
    __HAL_UART_ENABLE_IT(&RS485_UART, UART_IT_IDLE);
    
    tx_ring_head = 0;
    tx_ring_tail = 0;
    tx_busy = false;
    
    rs485_initialized = true;
}

void RS485_SetTransmitMode(void) {
    HAL_GPIO_WritePin(RS485_DE_RE_PORT, RS485_DE_RE_PIN, GPIO_PIN_SET);
    // Small delay to ensure DE/RE switching
    for (volatile int i = 0; i < 10; i++) __NOP();
}

void RS485_SetReceiveMode(void) {
    HAL_GPIO_WritePin(RS485_DE_RE_PORT, RS485_DE_RE_PIN, GPIO_PIN_RESET);
    // Small delay to ensure DE/RE switching
    for (volatile int i = 0; i < 10; i++) __NOP();
}

bool RS485_Transmit(uint8_t *data, uint16_t len) {
    if (!rs485_initialized || rs485_transmitting || len == 0 || len > RS485_TX_BUFFER_SIZE) {
        return false;
    }
    
    // Copy data to local buffer
    memcpy(tx_buffer, data, len);
    
    // Switch to transmit mode
    RS485_SetTransmitMode();
    
    // Start DMA transmission
    rs485_transmitting = true;
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&RS485_UART, tx_buffer, len);
    
    if (status != HAL_OK) {
        rs485_transmitting = false;
        RS485_SetReceiveMode();
        error_count++;
        return false;
    }
    
    return true;
}

bool RS485_IsTransmitting(void) {
    return rs485_transmitting;
}

uint16_t RS485_GetReceivedData(uint8_t *buffer, uint16_t max_len) {
    if (!rs485_initialized || max_len == 0) return 0;
    
    __disable_irq();
    uint16_t available = 0;
    
    if (rx_write_pos >= rx_read_pos) {
        available = rx_write_pos - rx_read_pos;
    } else {
        available = (RS485_RX_BUFFER_SIZE - rx_read_pos) + rx_write_pos;
    }
    
    uint16_t to_copy = (available > max_len) ? max_len : available;
    
    for (uint16_t i = 0; i < to_copy; i++) {
        buffer[i] = rx_buffer[rx_read_pos];
        rx_read_pos = (rx_read_pos + 1) % RS485_RX_BUFFER_SIZE;
    }
    
    __enable_irq();
    return to_copy;
}

void RS485_FlushRx(void) {
    __disable_irq();
    rx_read_pos = rx_write_pos;
    __enable_irq();
}

// Interrupt handlers
void RS485_UART_IdleCallback(void) {
    if (!rs485_initialized) return;
    
    // Calculate how much data was received since last update
    uint16_t dma_remaining = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    uint16_t new_pos = RS485_RX_BUFFER_SIZE - dma_remaining;
    
    // Only update if we received new data
    if (new_pos != rx_write_pos) {
        rx_write_pos = new_pos % RS485_RX_BUFFER_SIZE;
        rx_frame_count++;
    }
    
    // Clear IDLE flag (this is already done in USART1_IRQHandler)
    // __HAL_UART_CLEAR_IDLEFLAG(&RS485_UART);
}

void RS485_UART_TxCpltCallback(void) {
    if (!rs485_initialized) return;
    
    // Mark transmission complete
    tx_busy = false;
    tx_frame_count++;
    
    // Check if more frames are queued for transmission
    if (tx_ring_head != tx_ring_tail) {
        // More frames in queue - don't switch to RX mode yet
        // The next frame will be processed by RS485_ProcessTxRx()
    } else {
        // No more frames - switch back to receive mode
        RS485_SetReceiveMode();
        rs485_transmitting = false;
        
        // Ensure DMA RX is still running - restart if needed
        if (HAL_UART_GetState(&RS485_UART) != HAL_UART_STATE_BUSY_RX) {
            HAL_UART_Receive_DMA(&RS485_UART, (uint8_t*)rx_buffer, RS485_RX_BUFFER_SIZE);
        }
    }
}

void RS485_DMA_RxCpltCallback(void) {
    // DMA completed full buffer - wrap around
    if (rs485_initialized) {
        rx_write_pos = 0;
        rx_frame_count++;
    }
}

void RS485_DMA_TxCpltCallback(void) {
    // Transmission DMA complete
    RS485_UART_TxCpltCallback();
}

// Status functions
bool RS485_IsInitialized(void) {
    return rs485_initialized;
}

uint32_t RS485_GetRxFrameCount(void) {
    return rx_frame_count;
}

uint32_t RS485_GetTxFrameCount(void) {
    return tx_frame_count;
}

uint32_t RS485_GetErrorCount(void) {
    return error_count;
}

void RS485_RestartRx(void) {
    if (!rs485_initialized) return;
    
    // Stop any ongoing RX
    HAL_UART_DMAStop(&RS485_UART);
    
    // Restart DMA RX
    HAL_UART_Receive_DMA(&RS485_UART, (uint8_t*)rx_buffer, RS485_RX_BUFFER_SIZE);
    
    // Reset RX buffer positions
    rx_write_pos = 0;
    rx_read_pos = 0;
}

// Debug counters (external from main.c)
extern volatile uint32_t debug_tx_frames;

// DMA TX Ring buffer functions
bool RS485_Enqueue(const uint8_t *frame, uint16_t len) {
    if (!rs485_initialized || len == 0 || len > MAX_FRAME_SIZE) {
        return false;
    }
    
    // Calculate space needed (length + frame data)
    uint16_t space_needed = len + 2; // 2 bytes for length prefix
    
    // Calculate available space
    uint16_t available;
    if (tx_ring_head >= tx_ring_tail) {
        available = TX_RING_SIZE - tx_ring_head + tx_ring_tail - 1;
    } else {
        available = tx_ring_tail - tx_ring_head - 1;
    }
    
    if (available < space_needed) {
        error_count++;
        return false; // Ring buffer full
    }
    
    // Disable interrupts to prevent corruption
    __disable_irq();
    
    // Store length (2 bytes, big-endian)
    tx_ring[tx_ring_head] = (len >> 8) & 0xFF;
    tx_ring_head = (tx_ring_head + 1) % TX_RING_SIZE;
    tx_ring[tx_ring_head] = len & 0xFF;
    tx_ring_head = (tx_ring_head + 1) % TX_RING_SIZE;
    
    // Store frame data
    for (uint16_t i = 0; i < len; i++) {
        tx_ring[tx_ring_head] = frame[i];
        tx_ring_head = (tx_ring_head + 1) % TX_RING_SIZE;
    }
    
    __enable_irq();
    
    // Increment debug counter
    debug_tx_frames++;
    
    return true;
}

void RS485_ProcessTxRx(void) {
    if (!rs485_initialized) return;
    
    // Check if we can start a new transmission
    if (!tx_busy && tx_ring_head != tx_ring_tail) {
        // Extract frame from ring buffer
        uint16_t frame_len;
        
        // Get length (2 bytes, big-endian)
        frame_len = tx_ring[tx_ring_tail] << 8;
        tx_ring_tail = (tx_ring_tail + 1) % TX_RING_SIZE;
        frame_len |= tx_ring[tx_ring_tail];
        tx_ring_tail = (tx_ring_tail + 1) % TX_RING_SIZE;
        
        if (frame_len > 0 && frame_len <= MAX_FRAME_SIZE) {
            // Copy frame to TX buffer
            for (uint16_t i = 0; i < frame_len; i++) {
                tx_buffer[i] = tx_ring[tx_ring_tail];
                tx_ring_tail = (tx_ring_tail + 1) % TX_RING_SIZE;
            }
            
            // Start transmission
            RS485_SetTransmitMode();
            tx_busy = true;
            rs485_transmitting = true;
            
            HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&RS485_UART, tx_buffer, frame_len);
            if (status != HAL_OK) {
                tx_busy = false;
                RS485_SetReceiveMode();
                error_count++;
            }
        } else {
            // Invalid frame length, skip it
            error_count++;
        }
    }
}