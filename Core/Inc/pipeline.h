#ifndef PIPELINE_H
#define PIPELINE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "snapshot.h"
#include "mpu9250.h"
#include "ak09911.h"

// Pipeline initialization
void Pipeline_Init(void);

// Pipeline steps (called in TIM2 200Hz ISR)
void Step_Acq(void);        // Acquire sensor data with ping-pong buffers
void Step_Filter(void);     // Median-3 + IIR Q15 filtering + gyro bias update
void Step_EKF(void);        // EKF predict + acc update + mag update (when available)
void Step_Euler(void);      // Convert quaternion to Euler angles
void Step_Snapshot(void);   // Scale float to int16/uint32 and publish snapshot
void Step_CommandExec(void);// Execute pending Modbus commands (non-blocking)

// Status functions
uint32_t Pipeline_GetTickCount(void);
bool Pipeline_IsSensorReady(void);
bool Pipeline_IsMagFresh(void);
void Pipeline_ClearMagFresh(void);

#ifdef __cplusplus
}
#endif

#endif /* PIPELINE_H */