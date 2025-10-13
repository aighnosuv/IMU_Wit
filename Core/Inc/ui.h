#ifndef UI_H
#define UI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "snapshot.h"
#include "fastdigits.h"

// UI update rates
#define UI_UPDATE_PERIOD_MS     50      // 20Hz update rate
#define UI_DEADBAND_ACCEL       5       // milli-g deadband
#define UI_DEADBAND_GYRO        50      // deci-dps deadband  
#define UI_DEADBAND_MAG         10      // deci-µT deadband
#define UI_DEADBAND_ANGLE       10      // centi-degree deadband
#define UI_DEADBAND_TEMP        50      // centi-degree deadband

// UI functions
void UI_Init(void);
void UI_Task_20_60Hz(void);

// Display mode functions
void UI_SetDisplayMode(uint8_t mode);
uint8_t UI_GetDisplayMode(void);
void UI_ToggleDisplayMode(void);

// Status functions
uint32_t UI_GetUpdateCount(void);
uint32_t UI_GetLastUpdateTime(void);

#ifdef __cplusplus
}
#endif

#endif /* UI_H */