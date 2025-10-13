#include "dwt_time.h"
#include "stm32f4xx_hal.h"

static volatile bool dwt_initialized = false;
static uint32_t cpu_freq_hz = 0;
static uint32_t measure_start_cycles = 0;

void DWT_Init(void) {
    if (dwt_initialized) return;
    
    // Enable DWT
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    
    // Enable DWT cycle counter
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    
    // Reset cycle counter
    DWT->CYCCNT = 0;
    
    // Get CPU frequency from HAL
    cpu_freq_hz = HAL_RCC_GetHCLKFreq();
    
    dwt_initialized = true;
}

uint32_t DWT_GetMicros(void) {
    if (!dwt_initialized) return 0;
    
    uint32_t cycles = DWT->CYCCNT;
    return (cycles * 1000000UL) / cpu_freq_hz;
}

void DWT_DelayMicros(uint32_t us) {
    if (!dwt_initialized) {
        // Fallback to HAL delay (less accurate)
        HAL_Delay(us / 1000);
        return;
    }
    
    uint32_t start_cycles = DWT->CYCCNT;
    uint32_t delay_cycles = (us * cpu_freq_hz) / 1000000UL;
    
    while ((DWT->CYCCNT - start_cycles) < delay_cycles) {
        // Wait
    }
}

uint32_t DWT_GetCycleCount(void) {
    if (!dwt_initialized) return 0;
    return DWT->CYCCNT;
}

void DWT_StartMeasure(void) {
    if (!dwt_initialized) return;
    measure_start_cycles = DWT->CYCCNT;
}

uint32_t DWT_EndMeasure(void) {
    if (!dwt_initialized) return 0;
    
    uint32_t end_cycles = DWT->CYCCNT;
    uint32_t elapsed_cycles = end_cycles - measure_start_cycles;
    
    return (elapsed_cycles * 1000000UL) / cpu_freq_hz;
}

uint32_t DWT_GetCPUFreq(void) {
    return cpu_freq_hz;
}

bool DWT_IsInitialized(void) {
    return dwt_initialized;
}