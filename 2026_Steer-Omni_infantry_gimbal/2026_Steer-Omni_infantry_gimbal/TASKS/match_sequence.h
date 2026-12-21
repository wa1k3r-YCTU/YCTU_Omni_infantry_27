#ifndef MATCH_SEQUENCE_H
#define MATCH_SEQUENCE_H
#include <stdint.h>
#include <math.h>
enum {MATCH_WAIT=0,MATCH_ALIGN=1,MATCH_LIFT=2,MATCH_READY=3};
typedef struct {uint32_t stage,since;uint8_t stable,initialized,desired;} MatchSequence;
/* Angle alignment must settle before the lower joint is allowed to move.
   Loss of peer/feedback always cancels permission, even during a transition. */
static inline uint8_t MatchSequenceStep(MatchSequence *s,uint32_t now,uint8_t desired,
 uint8_t healthy,uint8_t yaw_ready,uint8_t body_stopped,uint8_t level_ready)
{
 if(!s->initialized || s->desired!=desired || !healthy){
  s->initialized=1;s->desired=desired;s->stage=MATCH_ALIGN;s->stable=0;
 }
 if(!healthy)return 0;
 if(s->stage==MATCH_LIFT || s->stage==MATCH_READY) {
  if(!yaw_ready || !body_stopped){s->stage=MATCH_ALIGN;s->stable=0;return 0;}
  return 1;
 }
 if(yaw_ready && body_stopped && level_ready){
  if(!s->stable){s->stable=1;s->since=now;}
  if(now-s->since>=200U){s->stage=MATCH_LIFT;return 1;}
 }else s->stable=0;
 return 0;
}
#endif
