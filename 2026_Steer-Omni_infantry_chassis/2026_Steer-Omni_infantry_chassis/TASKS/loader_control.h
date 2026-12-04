#ifndef LOADER_CONTROL_H
#define LOADER_CONTROL_H
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "remote_control.h"

#define LOADER_REDUCTION_RATIO 36.0f
#define LOADER_POCKETS 8.0f
#define LOADER_N_RATE_HZ 25.0f
#define LOADER_S_RATE_HZ 100.0f /* reference command, capped to 25Hz below */
#define LOADER_MAX_RATE_HZ 25.0f
#define LOADER_DIRECTION 1.0f /* reference NORMAL; verify installed feed direction */
#define LOADER_CURRENT_LIMIT 5000.0f
#define LOADER_FEEDBACK_TIMEOUT_MS 20U
#define LOADER_COMMAND_TIMEOUT_MS 20U
#define LOADER_JAM_CURRENT 1800.0f
#define LOADER_JAM_SPEED_RPM 200.0f /* reference 1200deg/s / 6 */
#define LOADER_STARTUP_MS 250U
#define LOADER_JAM_MS 80U
#define LOADER_REVERSE_MS 120U
#define LOADER_PAUSE_MS 40U
#define LOADER_FORWARD_MS 180U
#define LOADER_COOLDOWN_MS 300U
#define LOADER_MAX_ATTEMPTS 3U

enum { LOADER_NORMAL=0, LOADER_REVERSE, LOADER_PAUSE, LOADER_FORWARD,
       LOADER_COOLDOWN, LOADER_LOCKOUT };

typedef struct {
    uint32_t generation,burst_tick,jam_tick,phase_tick;
    uint32_t feedback_count,feedback_age_ms;
    float requested_rate_hz,effective_rate_hz,target_rpm,actual_rpm,actual_current;
    float speed_loop_current,command_current;
    uint8_t initialized,f_last,keyboard_enabled,enabled,feeding,fresh,friction_ready;
    uint8_t state,attempts,burst_started,jam_pending;
} LoaderControl;
extern LoaderControl loader_control;

static inline float LoaderRateToRPM(float rate)
{
    if(!isfinite(rate)||rate<=0.0f)return 0.0f;
    rate=fminf(rate,LOADER_MAX_RATE_HZ);
    return rate*60.0f*LOADER_REDUCTION_RATIO/LOADER_POCKETS;
}

static inline void LoaderResetRecovery(LoaderControl *l)
{
    l->state=LOADER_NORMAL;l->attempts=0U;
    l->burst_started=l->jam_pending=0U;
    l->burst_tick=l->jam_tick=l->phase_tick=0U;
}

/* Same hold-to-feed inputs as the reference. Keyboard permission resets on
   C, invalid input or N/S change; a held F on rearm never toggles permission. */
static inline void LoaderReadInput(LoaderControl *l,const RC_ctrl_t *rc)
{
    uint8_t f=(rc->key.v&KEY_PRESSED_OFFSET_F)!=0U;
    if(!l->initialized || l->generation!=rc->generation || !rc->active) {
        l->initialized=1U;l->generation=rc->generation;
        l->f_last=f;l->keyboard_enabled=0U;LoaderResetRecovery(l);
    } else if(rc->mode==VT03_MODE_S && f && !l->f_last)
        l->keyboard_enabled=!l->keyboard_enabled;
    l->f_last=f;l->enabled=l->feeding=0U;
    l->requested_rate_hz=l->effective_rate_hz=0.0f;
    if(!rc->active)return;
    if(rc->mode==VT03_MODE_N) {
        l->enabled=rc->custom_left!=0U;
        l->feeding=l->enabled && rc->trigger;
        if(l->feeding)l->requested_rate_hz=LOADER_N_RATE_HZ;
    } else if(rc->mode==VT03_MODE_S) {
        l->enabled=l->keyboard_enabled;
        l->feeding=l->enabled && rc->mouse.press_l;
        if(l->feeding)l->requested_rate_hz=LOADER_S_RATE_HZ;
    }
    l->effective_rate_hz=fminf(l->requested_rate_hz,LOADER_MAX_RATE_HZ);
}

static inline float LoaderRecoverTarget(LoaderControl *l,uint32_t now,
    float rpm,float current,uint8_t fresh)
{
    l->fresh=fresh;l->actual_rpm=rpm;l->actual_current=current;
    if(!l->enabled || !l->feeding || !l->friction_ready || !fresh || !isfinite(rpm) || !isfinite(current)) {
        LoaderResetRecovery(l);l->target_rpm=0.0f;return 0.0f;
    }
    float forward=LOADER_DIRECTION*LoaderRateToRPM(l->effective_rate_hz);
    if(!l->burst_started){l->burst_started=1U;l->burst_tick=now;}
    uint8_t jam=fabsf(current)>=LOADER_JAM_CURRENT && fabsf(rpm)<=LOADER_JAM_SPEED_RPM;
    switch(l->state) {
    case LOADER_NORMAL:
        if(jam && (uint32_t)(now-l->burst_tick)>=LOADER_STARTUP_MS) {
            if(!l->jam_pending){l->jam_pending=1U;l->jam_tick=now;}
            else if((uint32_t)(now-l->jam_tick)>=LOADER_JAM_MS) {
                l->jam_pending=0U;l->phase_tick=now;
                if(l->attempts<LOADER_MAX_ATTEMPTS){++l->attempts;l->state=LOADER_REVERSE;}
                else l->state=LOADER_LOCKOUT;
            }
        } else l->jam_pending=0U;
        break;
    case LOADER_REVERSE:
        if((uint32_t)(now-l->phase_tick)>=LOADER_REVERSE_MS){l->state=LOADER_PAUSE;l->phase_tick=now;}
        break;
    case LOADER_PAUSE:
        if((uint32_t)(now-l->phase_tick)>=LOADER_PAUSE_MS){l->state=LOADER_FORWARD;l->phase_tick=now;}
        break;
    case LOADER_FORWARD:
        if((uint32_t)(now-l->phase_tick)>=LOADER_FORWARD_MS){l->state=LOADER_COOLDOWN;l->phase_tick=now;}
        break;
    case LOADER_COOLDOWN:
        if((uint32_t)(now-l->phase_tick)>=LOADER_COOLDOWN_MS){l->state=LOADER_NORMAL;l->jam_pending=0U;}
        break;
    default:l->state=LOADER_LOCKOUT;break;
    }
    if(l->state==LOADER_PAUSE || l->state==LOADER_LOCKOUT)l->target_rpm=0.0f;
    else if(l->state==LOADER_REVERSE)l->target_rpm=-forward*0.25f;
    else l->target_rpm=forward;
    return l->target_rpm;
}
#endif
