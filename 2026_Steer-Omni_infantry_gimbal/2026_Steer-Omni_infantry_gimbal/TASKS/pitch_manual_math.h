#ifndef PITCH_MANUAL_MATH_H
#define PITCH_MANUAL_MATH_H
#include "../../../control_config.h"
#include <math.h>
#include <stdint.h>
#include "pitch_horizontal_calibration.h"

/* Angle target -> angle P -> IMU Y rate PI -> MIT torque, all SI units.
   These are bounded initial gains for DM4310P, not GM6020 raw-current gains. */
/* Horizontal is calibrated separately; mechanical endpoints remain unknown. */

typedef struct {
    float previous_position,command_velocity,integral_nm,velocity_target,torque_raw;
    float command_ff_nm,position_target,position,rate_filtered;
    float horizontal_goal,home_origin,home_elapsed;
    uint8_t initialized,moving,limited,homing;
} PitchManualMath;

static inline float PitchManualClamp(float value,float bound)
{
    return fminf(bound,fmaxf(-bound,value));
}

static inline float PitchManualWrap(float angle)
{
    const float pi=3.14159265358979323846f,two_pi=6.28318530717958647692f;
    if(angle>pi)angle-=two_pi;
    if(angle< -pi)angle+=two_pi;
    return angle;
}

/* World-horizontal is an IMU mounting calibration, independent of the lower
   joint and the Pitch joint encoder. Keep the closest continuous IMU branch. */
static inline void PitchManualStart(PitchManualMath *s,float tilt,float rate,float encoder)
{
    *s=(PitchManualMath){0};s->initialized=1U;
    s->previous_position=s->position=s->position_target=tilt;s->rate_filtered=rate;
    (void)encoder; /* Historical joint reference is diagnostic only. */
    s->horizontal_goal=tilt+PitchManualWrap(PITCH_HORIZONTAL_IMU_RAD-tilt);
    s->home_origin=tilt;s->home_elapsed=0.0f;
    s->homing=PITCH_HORIZONTAL_CALIBRATED &&
        fabsf(s->horizontal_goal-tilt)>PITCH_HORIZONTAL_ARRIVAL_RAD;
}

static inline float PitchManualInputSpeed(int16_t stick)
{
    if(stick>660)stick=660;
    if(stick< -660)stick=-660;
    if(stick>=-10 && stick<=10)stick=0;
    return (float)stick*(PITCH_MANUAL_RC_SPEED/660.0f);
}

/* position is the verified IMU gravity tilt; velocity is robot-frame gyro Y.
   First enable captures the current pose, never assumes that pose is level. */
static inline float PitchManualMathStepMode(PitchManualMath *s,float requested,
                                       float position,float velocity,float dt,uint8_t mouse)
{
    dt=fminf(.020f,fmaxf(0.0f,dt));
    if(!s->initialized) {
        *s=(PitchManualMath){0};s->initialized=1U;s->previous_position=position;
        s->position=s->position_target=position;s->rate_filtered=velocity;
    } else {
        s->position+=PitchManualWrap(position-s->previous_position);
        s->previous_position=position;
    }
    requested=PitchManualClamp(requested,mouse?PITCH_MOUSE_RATE_RAD_S:PITCH_MANUAL_RC_SPEED);
    /* Any deliberate stick input takes over; neutral automatically returns
       along a bounded trajectory rather than applying a position step. */
    if(requested!=0.0f)s->homing=0U;
    s->moving=requested!=0.0f;
    if(s->homing) {
        /* Quintic trajectory: zero target velocity/acceleration at both ends.
           The schedule finishes in one second; motor arrival is measured, not
           inferred from homing==0. Existing torque/rate bounds remain active. */
        float duration=PITCH_HORIZONTAL_RETURN_TIME_S;
        s->home_elapsed=fminf(duration,s->home_elapsed+dt);
        float u=s->home_elapsed/duration;
        if(duration-s->home_elapsed<0.00001f)u=1.0f;
        float blend=u*u*u*(10.0f+u*(-15.0f+6.0f*u));
        s->position_target=s->home_origin+(s->horizontal_goal-s->home_origin)*blend;
        s->command_velocity=0.0f;
        if(u>=1.0f) {s->position_target=s->horizontal_goal;s->homing=0U;}
    } else {
        s->command_velocity+=PitchManualClamp(requested-s->command_velocity,(mouse?PITCH_MOUSE_ACCEL:PITCH_MANUAL_ACCEL)*dt);
        /* Manual trajectory retains the user's acceleration and anti-windup. */
        float increment=s->command_velocity*dt;
        float error=s->position_target-s->position;
        if(!((s->limited && s->torque_raw>0.0f && increment>0.0f && error>0.0f) ||
             (s->limited && s->torque_raw<0.0f && increment<0.0f && error<0.0f)))
            s->position_target+=increment;
    }
#if PITCH_MANUAL_LIMITS_CALIBRATED
    float low=s->horizontal_goal+(PITCH_MANUAL_MIN_RAD-PITCH_HORIZONTAL_IMU_RAD);
    float high=s->horizontal_goal+(PITCH_MANUAL_MAX_RAD-PITCH_HORIZONTAL_IMU_RAD);
    s->position_target=fminf(high,fmaxf(low,s->position_target));
    if((s->position_target>=high && s->command_velocity>0) ||
       (s->position_target<=low && s->command_velocity<0))s->command_velocity=0;
#endif
    float error=s->position_target-s->position;
    s->velocity_target=PitchManualClamp((mouse?PITCH_MOUSE_ANGLE_KP:PITCH_MANUAL_ANGLE_KP)*error+
                                       (mouse?PITCH_MOUSE_RATE_FEEDFORWARD*s->command_velocity:0.0f),
                                       PITCH_MANUAL_CORRECTION_SPEED);
    float alpha=dt*PITCH_MANUAL_RATE_FILTER_RAD_S/(1.0f+dt*PITCH_MANUAL_RATE_FILTER_RAD_S);
    s->rate_filtered+=alpha*(velocity-s->rate_filtered);
    float speed_error=s->velocity_target-s->rate_filtered;
    float proportional=(mouse?PITCH_MOUSE_SPEED_KP:PITCH_MANUAL_SPEED_KP)*speed_error;
    float delta=(mouse?PITCH_MOUSE_SPEED_KI:PITCH_MANUAL_SPEED_KI)*speed_error*dt;
    float candidate=PitchManualClamp(s->integral_nm+delta,PITCH_MANUAL_TORQUE_LIMIT);
    float total=proportional+candidate;
    s->limited=fabsf(total)>PITCH_MANUAL_TORQUE_LIMIT;
    if(!((total>PITCH_MANUAL_TORQUE_LIMIT && delta>0.0f) ||
         (total< -PITCH_MANUAL_TORQUE_LIMIT && delta<0.0f)))s->integral_nm=candidate;
    /* No command-dependent torque boost or boost-to-I transfer on centering. */
    s->command_ff_nm=0.0f;s->torque_raw=proportional+s->integral_nm;
    return PitchManualClamp(s->torque_raw,PITCH_MANUAL_TORQUE_LIMIT);
}
static inline float PitchManualMathStep(PitchManualMath *s,float requested,
                                       float position,float velocity,float dt)
{return PitchManualMathStepMode(s,requested,position,velocity,dt,0U);}
#endif
