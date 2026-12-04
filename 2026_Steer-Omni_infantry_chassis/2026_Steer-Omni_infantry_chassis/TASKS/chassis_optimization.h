#ifndef CHASSIS_OPTIMIZATION_H
#define CHASSIS_OPTIMIZATION_H
#include <stdint.h>
#include <math.h>
#include "reference_control.h"
#include "power_limit_math_reference.h"

#define CHASSIS_GEAR_RATIO CONTROL_GEAR_RATIO
#define CHASSIS_RADIUS_M (CONTROL_WHEEL_RADIUS_MM*0.001f)
#define CHASSIS_ARM_M (CONTROL_ARM_MM*0.001f) /* approximate user measurement 0.200..0.210m */
#define CHASSIS_RPM_TO_MPS (6.28318530718f*CHASSIS_RADIUS_M/(60.0f*CHASSIS_GEAR_RATIO))
#define CHASSIS_POWER_DEFAULT_W 60.0f
#define CHASSIS_POWER_CURRENT_COEF 1.23e-7f
#define CHASSIS_POWER_SPEED_COEF 1.453e-7f
#define CHASSIS_POWER_IDLE_W 4.081f
/* Reference output torque coefficient adapted to this gearbox and raw RPM.
   Model coefficients require measured input-power calibration on this vehicle. */
#define CHASSIS_POWER_MECH_COEF ((20.0f/16384.0f)*0.3f/CHASSIS_GEAR_RATIO/9.549296586f)

typedef struct {
    uint32_t status_tick,power_tick;
    float limit_w,measured_w,buffer_j;
    uint8_t status_seen,power_seen;
} ChassisRefereePower;
void ChassisGetRefereePower(ChassisRefereePower *out);

typedef struct {
    uint32_t tick_ms;
    float dt_s,input_forward_rpm,input_right_rpm,ramp_forward_rpm,ramp_right_rpm;
    float spin_rpm,translation_scale,spin_scale,wheel_scale;
    float wheel_target_rpm[4],wheel_actual_rpm[4],pid_current[4],applied_current[4];
    float body_vx_mps,body_right_mps,body_spin_radps;
    float power_target_w,power_budget_w,estimated_requested_w,estimated_applied_w;
    float referee_measured_w,buffer_j,power_ratio;
    uint8_t feedback_mask,status_fresh,power_fresh,saturated_mask;
} ChassisOptimizationDebug;
extern volatile ChassisOptimizationDebug chassis_debug;
void ChassisOptimizationStep(float dt);

static inline float ChassisModelPower(float current,float rpm)
{
    return CHASSIS_POWER_CURRENT_COEF*current*current+
           CHASSIS_POWER_MECH_COEF*rpm*current+
           CHASSIS_POWER_SPEED_COEF*rpm*rpm+CHASSIS_POWER_IDLE_W;
}

/* Per-wheel allocation using the reference quadratic solve. Regeneration is
   never credited against another wheel's consumption. This estimates power;
   fixed speed/idle losses can remain above budget even at zero current. */
static inline void ChassisLimitPower(const float request[4],const float rpm[4],
    uint8_t fresh_mask,float budget,float out[4],float *requested,float *applied)
{
    float p[4];*requested=0.0f;*applied=0.0f;
    for(unsigned i=0;i<4U;++i) {
        out[i]=(fresh_mask&(1U<<i)) && isfinite(request[i]) && isfinite(rpm[i]) ?
            fminf(16000.0f,fmaxf(-16000.0f,request[i])) : 0.0f;
        p[i]=(fresh_mask&(1U<<i)) && isfinite(rpm[i]) ?
             fmaxf(0.0f,ChassisModelPower(out[i],rpm[i])) : 0.0f;
        *requested+=p[i];
    }
    if(!isfinite(budget)||budget<0.0f)budget=0.0f;
    float ratio=*requested>budget && *requested>0.0f ? budget / *requested : 1.0f;
    for(unsigned i=0;i<4U;++i) {
        if(ratio<1.0f && p[i]>0.0f)
            out[i]=PowerLimitCurrent(out[i],CHASSIS_POWER_CURRENT_COEF,
                CHASSIS_POWER_MECH_COEF*rpm[i],
                CHASSIS_POWER_SPEED_COEF*rpm[i]*rpm[i]+CHASSIS_POWER_IDLE_W-p[i]*ratio);
        if((fresh_mask&(1U<<i)) && isfinite(rpm[i]))
            *applied+=fmaxf(0.0f,ChassisModelPower(out[i],rpm[i]));
    }
}
#endif
