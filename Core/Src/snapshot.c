#include "snapshot.h"
#include "stm32f4xx_hal.h"
#include <string.h>

// Double buffer for snapshots
static snapshot_t snap_buffer_a;
static snapshot_t snap_buffer_b;
static volatile snapshot_t *snap_wr = &snap_buffer_a;
volatile const snapshot_t *snap_rd = &snap_buffer_b;

void snapshot_init(void) {
    // Initialize both buffers to zero
    memset((void*)&snap_buffer_a, 0, sizeof(snapshot_t));
    memset((void*)&snap_buffer_b, 0, sizeof(snapshot_t));
    
    // Set initial pointers
    snap_wr = &snap_buffer_a;
    snap_rd = &snap_buffer_b;
}

void snapshot_publish(const snapshot_t *s) {
    // Copy new data to write buffer
    memcpy((void*)snap_wr, s, sizeof(snapshot_t));
    
    // Memory barrier to ensure write completion
    __DMB();
    
    // Atomic pointer swap
    __disable_irq();
    volatile snapshot_t *temp = snap_wr;
    snap_wr = (volatile snapshot_t*)snap_rd;
    snap_rd = temp;
    __enable_irq();
    
    // Memory barrier to ensure pointer update visibility
    __DMB();
}