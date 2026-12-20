#ifndef CHASSIS_IMU_FEEDBACK_H
#define CHASSIS_IMU_FEEDBACK_H
#include <stdint.h>
#include <math.h>
#include "../../../control_config.h"
typedef struct {
    uint32_t count,tick,valid;
    float gyro[3],rate;
} ChassisImuFeedback;
static inline uint8_t ChassisImuFresh(const ChassisImuFeedback *s,uint32_t now)
{
    return s->valid && s->count>=CHASSIS_IMU_WARMUP_SAMPLES &&
        (uint32_t)(now-s->tick)<CHASSIS_IMU_TIMEOUT_MS && isfinite(s->rate) &&
        fabsf(s->rate)<=CHASSIS_IMU_MAX_RATE_RAD_S;
}
static inline void ChassisImuUpdate(ChassisImuFeedback *s,const float gyro[3],uint32_t now)
{
    if(CHASSIS_IMU_RATE_AXIS>2U || !isfinite(gyro[0]) || !isfinite(gyro[1]) || !isfinite(gyro[2]) ||
       fabsf(gyro[CHASSIS_IMU_RATE_AXIS])>CHASSIS_IMU_MAX_RATE_RAD_S) {
        s->valid=0U;s->count=0U;return;
    }
    uint8_t restart=!s->count || (uint32_t)(now-s->tick)>=CHASSIS_IMU_TIMEOUT_MS;
    float rate=CHASSIS_IMU_RATE_SIGN*gyro[CHASSIS_IMU_RATE_AXIS];
    float dt=fminf(.020f,(now-s->tick)*.001f);
    float alpha=dt*CHASSIS_IMU_RATE_FILTER_RAD_S/(1.0f+dt*CHASSIS_IMU_RATE_FILTER_RAD_S);
    if(restart){s->count=0U;s->rate=rate;}
    else s->rate+=alpha*(rate-s->rate);
    for(unsigned i=0;i<3U;++i)s->gyro[i]=gyro[i];
    if(s->count<0xFFFFFFFFU)++s->count;
    s->tick=now;s->valid=s->count>=CHASSIS_IMU_WARMUP_SAMPLES;
}
/* Published only on a NEW gyro SPI sample; snapshot and timestamp are atomic. */
ChassisImuFeedback ChassisImuRead(void);
#endif
