#ifndef YAW_TORQUE_CONTROL_H
#define YAW_TORQUE_CONTROL_H
#include "../../../control_config.h"
#include <math.h>
typedef struct {float integral,rate,torque;unsigned initialized,mode;} YawTorqueControl;
static inline float YawTorqueClamp(float x,float limit){return fminf(limit,fmaxf(-limit,x));}
static inline float YawTorqueStep(YawTorqueControl *s,float target,float measured,float dt)
{
 dt=fminf(.020f,fmaxf(0.0f,dt));
 if(!s->initialized || s->mode!=1U){*s=(YawTorqueControl){0};s->rate=measured;s->initialized=1;s->mode=1U;}
 float a=dt*YAW_RATE_FILTER_RAD_S/(1.0f+dt*YAW_RATE_FILTER_RAD_S);
 s->rate+=a*(measured-s->rate);
 float e=target-s->rate,delta=YAW_SPEED_KI*e*dt;
 float candidate=YawTorqueClamp(s->integral+delta,YAW_TORQUE_LIMIT_NM);
 float total=YAW_SPEED_KP*e+candidate;
 if(!((total>YAW_TORQUE_LIMIT_NM && delta>0) || (total<-YAW_TORQUE_LIMIT_NM && delta<0)))s->integral=candidate;
 s->torque=YawTorqueClamp(YAW_SPEED_KP*e+s->integral,YAW_TORQUE_LIMIT_NM);
 return s->torque;
}
/* Folded joint hold is independent of the +/-5deg pre-lift arrival allowance. */
static inline float YawFoldedHoldStep(YawTorqueControl *s,float relative,float measured,float dt)
{
 dt=fminf(.020f,fmaxf(0.0f,dt));
 if(!s->initialized || s->mode!=2U){*s=(YawTorqueControl){0};s->rate=measured;s->initialized=1;s->mode=2U;}
 float a=dt*YAW_RATE_FILTER_RAD_S/(1.0f+dt*YAW_RATE_FILTER_RAD_S);
 s->rate+=a*(measured-s->rate);
 float error=atan2f(sinf(relative),cosf(relative));
 float delta=-YAW_FOLDED_HOLD_KI_NM_PER_RAD_S*error*dt;
 float candidate=YawTorqueClamp(s->integral+delta,YAW_FOLDED_INTEGRAL_LIMIT_NM);
 float pd=-YAW_FOLDED_HOLD_KP_NM_PER_RAD*error-YAW_FOLDED_HOLD_KD_NM_PER_RAD_S*s->rate;
 if(!((pd+candidate>YAW_FOLDED_TORQUE_LIMIT_NM && delta>0.0f) ||
      (pd+candidate<-YAW_FOLDED_TORQUE_LIMIT_NM && delta<0.0f)))s->integral=candidate;
 s->torque=YawTorqueClamp(pd+s->integral,YAW_FOLDED_TORQUE_LIMIT_NM);
 return s->torque;
}
#endif
