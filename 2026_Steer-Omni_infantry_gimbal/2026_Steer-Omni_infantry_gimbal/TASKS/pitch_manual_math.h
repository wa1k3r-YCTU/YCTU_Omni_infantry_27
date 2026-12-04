#ifndef PITCH_MANUAL_MATH_H
#define PITCH_MANUAL_MATH_H
#include <math.h>
#include <stdint.h>
#include "pitch_horizontal_calibration.h"

/* Angle target -> angle P -> IMU Y rate PI -> MIT torque, all SI units.
   These are bounded initial gains for DM4310P, not GM6020 raw-current gains. */
#define PITCH_MANUAL_ANGLE_KP 35.00f    //角度环 P：角度偏差转换为目标角速度
#define PITCH_MANUAL_SPEED_KP 0.85f    //速度环 P：对速度误差立即给力
#define PITCH_MANUAL_SPEED_KI 0.10f    //速度环 I：逐渐建立承载力矩
#define PITCH_MANUAL_RC_SPEED (60.0f*0.01745329251994f)    //满杆时目标角度的变化速度
#define PITCH_MANUAL_CORRECTION_SPEED (270.0f*0.01745329251994f)    //角度环输出的最大目标速度
#define PITCH_MANUAL_ACCEL (90.0f*0.01745329251994f)    //摇杆速度指令的加减速斜坡
#define PITCH_MANUAL_TORQUE_LIMIT 2.00f    //最终请求扭矩限幅
#define PITCH_MANUAL_RATE_FILTER_RAD_S 94.2477796077f /* 15 Hz */    //陀螺仪速度反馈低通
/* Horizontal is calibrated separately; mechanical endpoints remain unknown. */
#define PITCH_MANUAL_LIMITS_CALIBRATED 0U
#define PITCH_MANUAL_MIN_RAD 0.0f
#define PITCH_MANUAL_MAX_RAD 0.0f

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
static inline float PitchManualMathStep(PitchManualMath *s,float requested,
                                       float position,float velocity,float dt)
{
    dt=fminf(.020f,fmaxf(0.0f,dt));
    if(!s->initialized) {
        *s=(PitchManualMath){0};s->initialized=1U;s->previous_position=position;
        s->position=s->position_target=position;s->rate_filtered=velocity;
    } else {
        s->position+=PitchManualWrap(position-s->previous_position);
        s->previous_position=position;
    }
    requested=PitchManualClamp(requested,PITCH_MANUAL_RC_SPEED);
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
        s->command_velocity+=PitchManualClamp(requested-s->command_velocity,PITCH_MANUAL_ACCEL*dt);
        /* Manual trajectory retains the user's acceleration and anti-windup. */
        float increment=s->command_velocity*dt;
        float error=s->position_target-s->position;
        if(!((s->limited && s->torque_raw>0.0f && increment>0.0f && error>0.0f) ||
             (s->limited && s->torque_raw<0.0f && increment<0.0f && error<0.0f)))
            s->position_target+=increment;
    }
#if PITCH_MANUAL_LIMITS_CALIBRATED
    s->position_target=fminf(PITCH_MANUAL_MAX_RAD,fmaxf(PITCH_MANUAL_MIN_RAD,s->position_target));
#endif
    float error=s->position_target-s->position;
    s->velocity_target=PitchManualClamp(PITCH_MANUAL_ANGLE_KP*error,
                                       PITCH_MANUAL_CORRECTION_SPEED);
    float alpha=dt*PITCH_MANUAL_RATE_FILTER_RAD_S/(1.0f+dt*PITCH_MANUAL_RATE_FILTER_RAD_S);
    s->rate_filtered+=alpha*(velocity-s->rate_filtered);
    float speed_error=s->velocity_target-s->rate_filtered;
    float proportional=PITCH_MANUAL_SPEED_KP*speed_error;
    float delta=PITCH_MANUAL_SPEED_KI*speed_error*dt;
    float candidate=PitchManualClamp(s->integral_nm+delta,PITCH_MANUAL_TORQUE_LIMIT);
    float total=proportional+candidate;
    s->limited=fabsf(total)>PITCH_MANUAL_TORQUE_LIMIT;
    if(!((total>PITCH_MANUAL_TORQUE_LIMIT && delta>0.0f) ||
         (total< -PITCH_MANUAL_TORQUE_LIMIT && delta<0.0f)))s->integral_nm=candidate;
    /* No command-dependent torque boost or boost-to-I transfer on centering. */
    s->command_ff_nm=0.0f;s->torque_raw=proportional+s->integral_nm;
    return PitchManualClamp(s->torque_raw,PITCH_MANUAL_TORQUE_LIMIT);
}
#endif
