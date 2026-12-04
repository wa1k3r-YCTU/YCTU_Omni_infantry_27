#ifndef PITCH_IMU_FEEDBACK_H
#define PITCH_IMU_FEEDBACK_H
#include <stdint.h>
#include <math.h>

/* Robot-frame Y polarity verified by passive SWD capture 2026-12-03.
   Units: radians and radians/second. The board must remain fixed to the head. */
typedef struct {
    uint32_t count,tick,valid;
    float tilt,rate,projection;
} PitchImuFeedback;

static inline PitchImuFeedback PitchImuMake(const float q[4],float rate,
                                           uint32_t count,uint32_t tick)
{
    PitchImuFeedback f={0};f.count=count;f.tick=tick;f.rate=rate;
    float norm=q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3];
    if(!isfinite(norm) || norm<.8f || norm>1.2f || !isfinite(rate))return f;
    float gx=2.0f*(q[1]*q[3]-q[0]*q[2])/norm;
    float gz=(q[0]*q[0]-q[1]*q[1]-q[2]*q[2]+q[3]*q[3])/norm;
    f.projection=gx*gx+gz*gz;
    /* Gravity projection retains pitch direction through the Euler +/-90 fold.
       A board rolled nearly 90 degrees is outside this verified mounting. */
    if(f.projection<.25f || !isfinite(f.projection))return f;
    f.tilt=atan2f(-gx,gz);f.valid=count>=1000U && isfinite(f.tilt);
    return f;
}

/* Published after each AHRS update, copied atomically by the consumer. */
PitchImuFeedback PitchImuRead(void);
#endif
