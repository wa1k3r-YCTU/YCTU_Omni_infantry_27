#ifndef LIFT_POSITION_CONTROL_H
#define LIFT_POSITION_CONTROL_H
#include "../../../control_config.h"
#include <math.h>
#include <stdint.h>
#include "pitch_manual_math.h"

/* Provisional endpoints read passively on 2026-12-04. No motor zero command.
   These are output-joint radians, NOT IMU tilt or rotor-shaft radians. */
/* Preserve the user's separately tuned lift motion gains and torque cap.
   A one-second SETPOINT trajectory does not guarantee physical arrival. */

/* V25: physical damping during travel, then a stiffer joint-position hold.
   Torque remains bounded by the user's LIFT_TORQUE_LIMIT_NM above.
   Kd uses filtered measured joint speed, not differentiated setpoints. */

/* Pitch manual control may resume near the raised endpoint independently of
   the world-level error. It never resumes solely because one second elapsed. */

typedef struct {
    float target,trajectory_velocity,rate,integral,velocity_target,torque;
    float origin,goal,elapsed;
    float hold_blend,position_error,proportional_nm,damping_nm,torque_raw;
    uint8_t initialized,hold_active;
} LiftPositionControl;

static inline float LiftClamp(float x,float bound)
{return fminf(bound,fmaxf(-bound,x));}

/* Output torque has an independent explicit limit. Do not use MIT Kp to
   bypass that limit. Gains here have NOT yet been validated on the linkage. */
static inline float LiftPositionStep(LiftPositionControl *s,float goal,float p,float v,float dt)
{
    dt=fminf(.020f,fmaxf(0.0f,dt));
    if(!s->initialized || s->goal!=goal) {
        *s=(LiftPositionControl){0};s->target=s->origin=p;s->goal=goal;
        s->rate=v;s->initialized=1U;
    }
    /* Quintic trajectory, zero endpoint velocity/acceleration. Its duration is
       nominal; arrival uses the actual encoder, rate and world-level feedback. */
    s->elapsed=fminf(LIFT_RETURN_TIME_S,s->elapsed+dt);
    float u=s->elapsed/LIFT_RETURN_TIME_S;
    if(LIFT_RETURN_TIME_S-s->elapsed<.00001f)u=1.0f;
    float blend=u*u*u*(10.0f+u*(-15.0f+6.0f*u));
    s->target=s->origin+(s->goal-s->origin)*blend;
    s->trajectory_velocity=(s->goal-s->origin)*30.0f*u*u*(1.0f-u)*(1.0f-u)/LIFT_RETURN_TIME_S;
    float alpha=dt*LIFT_RATE_FILTER/(1.0f+dt*LIFT_RATE_FILTER);
    s->rate+=alpha*(v-s->rate);
    s->position_error=goal-p;
    /* Latch hold only after trajectory completion AND physical proximity.
       A later push must correct toward the SAME goal, not capture the push
       as a new target or re-start the trajectory and lock the upper joint. */
    if(s->elapsed>=LIFT_RETURN_TIME_S-.00001f &&
       fabsf(s->position_error)<=LIFT_HOLD_ENTRY_RAD && fabsf(s->rate)<=LIFT_HOLD_ENTRY_RATE)
        s->hold_active=1U;
    if(s->hold_active)s->hold_blend=fminf(1.0f,s->hold_blend+dt/LIFT_HOLD_BLEND_TIME_S);
    float blend_hold=s->hold_blend;
    s->velocity_target=LiftClamp(LIFT_ANGLE_KP*(s->target-p),LIFT_CORRECTION_SPEED);
    float e=s->velocity_target-s->rate;
    float move_proportional=LIFT_SPEED_KP*s->velocity_target;
    float move_damping=-(LIFT_SPEED_KP+LIFT_MOVE_KD_NM_PER_RAD_S)*s->rate;
    float hold_proportional=LIFT_HOLD_KP_NM_PER_RAD*s->position_error;
    float hold_damping=-LIFT_HOLD_KD_NM_PER_RAD_S*s->rate;
    s->proportional_nm=(1.0f-blend_hold)*move_proportional+blend_hold*hold_proportional;
    s->damping_nm=(1.0f-blend_hold)*move_damping+blend_hold*hold_damping;
    float delta=((1.0f-blend_hold)*LIFT_SPEED_KI*e+
                 blend_hold*LIFT_HOLD_KI_NM_PER_RAD_S*s->position_error)*dt;
    float candidate=LiftClamp(s->integral+delta,LIFT_TORQUE_LIMIT_NM);
    float total=s->proportional_nm+s->damping_nm+candidate;
    if(!((total>LIFT_TORQUE_LIMIT_NM && delta>0) ||
         (total<-LIFT_TORQUE_LIMIT_NM && delta<0)))s->integral=candidate;
    s->torque_raw=s->proportional_nm+s->damping_nm+s->integral;
    s->torque=LiftClamp(s->torque_raw,LIFT_TORQUE_LIMIT_NM);
    return s->torque;
}
#endif
