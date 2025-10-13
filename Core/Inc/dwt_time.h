#ifndef DWT_TIME_H
#define DWT_TIME_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

// DWT-based microsecond timing functions
void DWT_Init(void);
uint32_t DWT_GetMicros(void);
void DWT_DelayMicros(uint32_t us);
uint32_t DWT_GetCycleCount(void);

// Performance measurement helpers
void DWT_StartMeasure(void);
uint32_t DWT_EndMeasure(void);    // Returns microseconds elapsed
uint32_t DWT_GetCPUFreq(void);

// Status functions
bool DWT_IsInitialized(void);

#ifdef __cplusplus
}
#endif

#endif /* DWT_TIME_H */