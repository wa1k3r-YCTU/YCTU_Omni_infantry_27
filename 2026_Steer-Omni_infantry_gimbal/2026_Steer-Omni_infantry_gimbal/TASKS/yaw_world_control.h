#ifndef YAW_WORLD_CONTROL_H
#define YAW_WORLD_CONTROL_H
#include "../../../control_config.h"
#include <stdint.h>
#include <math.h>
typedef struct {float target,requested,rate,error,limit;uint32_t active;float angle_kp;} YawWorldControl;
static inline float YawWorldWrap(float x){return atan2f(sinf(x),cosf(x));}
static inline float YawWorldClamp(float x,float limit){return fminf(limit,fmaxf(-limit,x));}
static inline float YawWorldStep(YawWorldControl *s,uint8_t active,float heading,float request,float body,float dt)
{
 if(!active || !isfinite(heading)||!isfinite(request)||!isfinite(body)){
  *s=(YawWorldControl){0};return 0;
 }
 if(!s->active){s->target=heading;s->active=1U;}
 dt=fminf(.020f,fmaxf(0.0f,dt));
 s->limit=fmaxf(0.0f,MATCH_YAW_MAX_RATE-fabsf(body));
 s->requested=YawWorldClamp(request,s->limit);
 s->target=YawWorldWrap(s->target+s->requested*dt);
 float kp=s->angle_kp>0.0f?s->angle_kp:YAW_WORLD_ANGLE_KP;
 float lead=kp>0.0f?s->limit/kp:0.0f;
 s->error=YawWorldClamp(YawWorldWrap(s->target-heading),lead);
 s->target=YawWorldWrap(heading+s->error);
 s->rate=YawWorldClamp(s->requested+kp*s->error,s->limit);
 return s->rate;
}
#endif
