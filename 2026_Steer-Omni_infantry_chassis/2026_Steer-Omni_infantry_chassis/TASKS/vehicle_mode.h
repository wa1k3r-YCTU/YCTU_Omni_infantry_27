#ifndef VEHICLE_MODE_H
#define VEHICLE_MODE_H
#include <stdint.h>
#include "reference_control.h"
#include "match_yaw.h"

#define CAN_VEHICLE_STATE_ID 0x44AU
#define CAN_VEHICLE_RECOVERY_ID 0x44DU
#define VEHICLE_RECOVERY_PROTOCOL_VERSION 3U
#define VEHICLE_RECOVERY_LOWER_FIRST 1U
#define VEHICLE_STATE_TIMEOUT_MS 100U
#define VEHICLE_STATE_PROTOCOL_VERSION 1U

enum { VEHICLE_FOLDED=0, VEHICLE_RISING=1, VEHICLE_DEPLOYED=2,
       VEHICLE_LOWERING=3, VEHICLE_FAULT=4 };
enum { VEHICLE_REQUEST_NONE=0, VEHICLE_CALIBRATION_REQUIRED=1 };

/* Zero initialization is FOLDED. Only a future calibrated motion executor
   may change state after verified arrival; a button never reports arrival. */
typedef struct {
    uint32_t generation, mouse_frame, mouse_total, request_count;
    float mouse_turn;
    uint8_t state, requested_state, blocked_reason, key_last, initialized;
} VehicleControl;

/* Inputs already passed VT03 validity/arming. Require a new press after rearm. */
static inline void VehicleUpdateRequest(VehicleControl *v, uint8_t active,
    uint32_t generation, uint8_t custom_right, uint8_t b_key,
    uint32_t frame_id, uint32_t mouse_total, uint32_t frame_dt_ms)
{
    uint8_t down = custom_right || b_key;
    if (!v->initialized || v->generation != generation || !active) {
        v->initialized=1U;v->generation=generation;v->key_last=down;
        v->mouse_frame=frame_id;v->mouse_total=mouse_total;v->mouse_turn=0.0f;
        return;
    }
    if (down && !v->key_last) {
        ++v->request_count;
        v->requested_state = v->state == VEHICLE_FOLDED ? VEHICLE_DEPLOYED : VEHICLE_FOLDED;
        /* No endpoints, limits or coordinated lift executor commissioned yet. */
        v->blocked_reason = VEHICLE_CALIBRATION_REQUIRED;
    }
    v->key_last=down;
    if (frame_id != v->mouse_frame) {
        int32_t delta=(int32_t)(mouse_total-v->mouse_total);
        uint32_t ms=frame_dt_ms;
        v->mouse_frame=frame_id;v->mouse_total=mouse_total;
        if (!ms || ms>100U) v->mouse_turn=0.0f;
        else {
            /* Preserve the existing 0.05deg/mouse-unit and 0.5rad/s span.
               Convert that angular input to the existing wheel spin span. */
            float rate=(float)delta*0.05f*(1000.0f/(float)ms);
            v->mouse_turn=fminf(fmaxf(rate*(CONTROL_SPIN_TARGET/(0.5f*57.295779513f)),
                -CONTROL_SPIN_TARGET),CONTROL_SPIN_TARGET);
        }
    }
}

static inline uint8_t VehicleYawAllowed(const VehicleControl *v)
{
    return v->state == VEHICLE_DEPLOYED;
}

/* Return 0 for states in which chassis motion is unavailable.
   Folded motion does not depend on a Yaw motor or its uncalibrated encoder. */
static inline uint8_t VehicleResolveDrive(const VehicleControl *v, uint8_t active,
    uint8_t stick_mode, int16_t right_stick, uint8_t yaw_fresh,
    float yaw_degrees, float deployed_spin, float *angle, float *spin)
{
    *angle=0.0f;*spin=0.0f;
    if (!active) return 0U;
    if (v->state == VEHICLE_FOLDED && yaw_fresh && MATCH_YAW_CALIBRATED) {
        *spin=stick_mode ? (float)ControlStick(right_stick)*(CONTROL_SPIN_TARGET/660.0f)
                         : v->mouse_turn;
        return 1U;
    }
    if (v->state == VEHICLE_DEPLOYED && yaw_fresh) {
        *angle=yaw_degrees;*spin=deployed_spin;
        return 1U;
    }
    return 0U;
}
#endif
