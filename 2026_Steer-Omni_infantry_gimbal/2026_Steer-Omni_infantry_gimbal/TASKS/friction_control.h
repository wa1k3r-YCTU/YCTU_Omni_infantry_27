#ifndef FRICTION_CONTROL_H
#define FRICTION_CONTROL_H
#include "../../../control_config.h"
#include <stdint.h>
#include <math.h>

#define CAN_FRICTION_COMMAND_ID 0x44BU
#define CAN_FRICTION_STATUS_ID 0x44CU

typedef struct {
    uint32_t tick,age_ms,feedback_count[2],feedback_age_ms[2],ready_tick;
    float rpm[2],current[2],target_rpm[2],speed_current[2],command_current[2];
    uint32_t tx_ok,tx_fail;
    uint16_t token;
    uint8_t enabled,fresh_mask,ready,ready_pending,mode;
    uint32_t boost_mask,boost_fault_mask,boost_attempts[2];
    float acceleration_rpm_s[2];
} FrictionDebug;

typedef struct {
    uint32_t tick,age_ms,tx_ok,tx_fail,rc_generation;
    uint16_t token;
    int16_t rpm[2];
    uint8_t enabled,mode,flags,fresh,ready;
} FrictionLinkDebug;


/* Bounded acceleration assist; the C620 already has its own current loop.
   Status/freshness, signed speed readiness and the original current cap remain. */
typedef struct {
    uint32_t sample_tick,qualify_tick,boost_tick,last_boost_tick,attempts;
    float previous_rpm,acceleration;
    uint8_t initialized,qualified,boosting,fault,has_boost;
} FrictionBoostControl;

static inline float FrictionBoostStep(FrictionBoostControl *s,uint32_t now,
 uint8_t requested,uint8_t healthy,float target,float rpm,float normal)
{
 if(!requested){
  uint32_t last=s->last_boost_tick;uint8_t has=s->has_boost;
  *s=(FrictionBoostControl){0};s->last_boost_tick=last;s->has_boost=has;return 0.0f;
 }
 if(!healthy || !isfinite(rpm) || !isfinite(target) || !isfinite(normal)){
  s->initialized=s->qualified=s->boosting=0U;return 0.0f;
 }
 if(s->fault)return 0.0f;
 float sign=target<0.0f?-1.0f:1.0f,actual=rpm*sign,goal=fabsf(target);
 normal=fminf(FRICTION_CURRENT_LIMIT,fmaxf(-FRICTION_CURRENT_LIMIT,normal));
 if(!FRICTION_BOOST_ENABLE || goal<1.0f)return normal;
 if(!s->initialized){s->initialized=1U;s->previous_rpm=actual;s->sample_tick=now;s->acceleration=0;return normal;}
 uint32_t ms=now-s->sample_tick;
 if(ms>=FRICTION_BOOST_SAMPLE_MS){
  s->acceleration=(actual-s->previous_rpm)*1000.0f/(float)ms;
  s->previous_rpm=actual;s->sample_tick=now;
 }
 if(s->boosting){
  if(actual>=goal*(1.0f-FRICTION_READY_RATIO))s->boosting=0U;
  else if(now-s->boost_tick>=FRICTION_BOOST_MAX_MS){
   s->boosting=0U;
   if(actual<goal*FRICTION_BOOST_FAIL_SPEED_RATIO){s->fault=1U;return 0.0f;}
  }
  if(s->boosting)return sign*FRICTION_CURRENT_LIMIT;
 }
 uint8_t deficient=actual>=-300.0f && actual<goal*FRICTION_BOOST_SPEED_RATIO &&
     s->acceleration<FRICTION_BOOST_MIN_ACCEL_RPM_S;
 if(!deficient){s->qualified=0U;return normal;}
 if(!s->qualified){s->qualified=1U;s->qualify_tick=now;}
 if(now-s->qualify_tick<FRICTION_BOOST_QUALIFY_MS)return normal;
 if(s->has_boost && now-s->last_boost_tick<FRICTION_BOOST_COOLDOWN_MS)return normal;
 if(s->attempts>=FRICTION_BOOST_MAX_ATTEMPTS){s->fault=1U;return 0.0f;}
 s->boosting=s->has_boost=1U;s->boost_tick=s->last_boost_tick=now;
 s->qualified=0U;++s->attempts;return sign*FRICTION_CURRENT_LIMIT;
}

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
