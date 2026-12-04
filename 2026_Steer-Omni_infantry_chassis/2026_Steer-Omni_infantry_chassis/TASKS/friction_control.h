#ifndef FRICTION_CONTROL_H
#define FRICTION_CONTROL_H
#include <stdint.h>
#include <math.h>

#define CAN_FRICTION_COMMAND_ID 0x44BU
#define CAN_FRICTION_STATUS_ID 0x44CU
#define FRICTION_PROTOCOL_VERSION 1U
#define FRICTION_LINK_TIMEOUT_MS 50U
#define FRICTION_FEEDBACK_TIMEOUT_MS 20U
#define FRICTION_TARGET_DPS 27500.0f /* actual reference SMALL_AMU_15 setpoint */
#define FRICTION_TARGET_RPM (FRICTION_TARGET_DPS/6.0f)
#define FRICTION_READY_RATIO 0.10f
#define FRICTION_READY_HOLD_MS 100U
#define FRICTION_CURRENT_LIMIT 15000.0f
#define FRICTION_SPEED_KP 20.0f
#define FRICTION_CURRENT_KP 0.7f

typedef struct {
    uint32_t tick,age_ms,feedback_count[2],feedback_age_ms[2],ready_tick;
    float rpm[2],current[2],target_rpm[2],speed_current[2],command_current[2];
    uint32_t tx_ok,tx_fail;
    uint16_t token;
    uint8_t enabled,fresh_mask,ready,ready_pending,mode;
} FrictionDebug;

typedef struct {
    uint32_t tick,age_ms,tx_ok,tx_fail,rc_generation;
    uint16_t token;
    int16_t rpm[2];
    uint8_t enabled,mode,flags,fresh,ready;
} FrictionLinkDebug;

/* Stable signed feedback is mandatory: reversed wiring cannot look ready. */
static inline void FrictionUpdateReady(FrictionDebug *f,uint32_t now)
{
    uint8_t close=f->enabled && f->fresh_mask==3U;
    for(unsigned i=0;i<2U;++i)
        if(!isfinite(f->rpm[i]) || fabsf(f->rpm[i]-f->target_rpm[i])>
            FRICTION_TARGET_RPM*FRICTION_READY_RATIO)close=0U;
    if(!close){f->ready_pending=f->ready=0U;return;}
    if(!f->ready_pending){f->ready_pending=1U;f->ready_tick=now;}
    f->ready=(uint32_t)(now-f->ready_tick)>=FRICTION_READY_HOLD_MS;
}
#endif
