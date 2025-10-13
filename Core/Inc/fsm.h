#ifndef FSM_H
#define FSM_H

#ifdef __cplusplus
extern "C" {
#endif

// System states
typedef enum {
    ST_BOOT = 0,
    ST_INIT,
    ST_SELFTEST,
    ST_CAL_GYRO,
    ST_RUN,
    ST_CAL_ACC,
    ST_CAL_MAG,
    ST_ERROR
} sys_state_t;

// Global system state
extern volatile sys_state_t g_state;

#ifdef __cplusplus
}
#endif

#endif /* FSM_H */