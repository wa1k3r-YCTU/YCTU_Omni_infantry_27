#ifndef REFERENCE_CONTROL_H
#define REFERENCE_CONTROL_H
#include <math.h>
#include <stdint.h>
/* Vehicle command units, not copied geometry or physical m/s.
   Reference: basic_framework/application/chassis/chassis_math.h and tuning. */
#define CONTROL_STICK_DEADBAND 10
/* Measured geometry; all speed goals remain rotor RPM for the existing PID. */
#define CONTROL_GEAR_RATIO (268.0f/17.0f)
#define CONTROL_WHEEL_RADIUS_MM 70.0f
#define CONTROL_ARM_MM 205.0f
/* Reference X-wheel body speed -> this vehicle's radial wheel-pair speed. */
#define CONTROL_REFERENCE_TO_RPM (CONTROL_GEAR_RATIO/(19.0f*CONTROL_WHEEL_RADIUS_MM))
#define CONTROL_INPUT_LIMIT (330000.0f*CONTROL_REFERENCE_TO_RPM)
#define CONTROL_STICK_GAIN (CONTROL_INPUT_LIMIT/660.0f)
#define CONTROL_KEY_SPEED (165000.0f*CONTROL_REFERENCE_TO_RPM)
#define CONTROL_REMOTE_FULL_RPM (660.0f*CONTROL_STICK_GAIN)
#define CONTROL_ACCEL (CONTROL_REMOTE_FULL_RPM / 0.6f)
#define CONTROL_DECEL (2.0f * CONTROL_ACCEL)
/* User setting: one revolution per 2 seconds; retain the 0.8s rate ramp. */
#define CONTROL_SPIN_PERIOD_S 2.0f
#define CONTROL_SPIN_TARGET (60.0f*CONTROL_GEAR_RATIO*CONTROL_ARM_MM/(CONTROL_SPIN_PERIOD_S*CONTROL_WHEEL_RADIUS_MM))
#define CONTROL_SPIN_SLEW (CONTROL_SPIN_TARGET / 0.8f)
#define CONTROL_TRANSLATION_SHARE 0.70f
#define CONTROL_WHEEL_LIMIT (4500.0f*CONTROL_GEAR_RATIO/19.0f*77.5f/CONTROL_WHEEL_RADIUS_MM)
#define CONTROL_Q_BIT (1U << 6)
typedef struct { uint8_t spin, q_last; uint32_t generation; } ControlKeyboard;
static inline int16_t ControlStick(int16_t v)
{
    if (v > 660) v = 660;
    if (v < -660) v = -660;
    return v >= -CONTROL_STICK_DEADBAND && v <= CONTROL_STICK_DEADBAND ? 0 : v;
}
static inline uint8_t ControlDialSpin(int16_t dial)
{
    return dial > 400 || dial < -400;
}
static inline uint8_t ControlKeySpin(ControlKeyboard *s, uint16_t keys,
                                    uint32_t generation)
{
    uint8_t down=(keys&CONTROL_Q_BIT)!=0U;
    if(s->generation!=generation) {
        s->generation=generation;s->spin=0U;s->q_last=down;
    } else {
        if(down && !s->q_last)s->spin=!s->spin;
        s->q_last=down;
    }
    return s->spin;
}
static inline float ControlDt(uint32_t now,uint32_t previous)
{
    float dt=(now-previous)*0.001f;
    return dt>0.020f?0.020f:dt;
}
static inline void ControlRotate(float x,float y,float degrees,float *out_x,float *out_y)
{
    float a=degrees*0.01745329251994f,c=cosf(a),s=sinf(a);
    *out_x=x*c+y*s;*out_y=-x*s+y*c;
}
static inline float ControlSlew(float current,float target,float rate,float dt)
{
    return current+fminf(fmaxf(target-current,-rate*dt),rate*dt);
}
/* Preserve the verified reference command gain at a nominal 1ms step.
   Bound target lead by output capability so slow motors cannot accumulate
   minutes of unexecuted angle reference. This is an adaptation for DM speed MIT. */
static inline float ControlYawTarget(float target,float measured,float delta_deg,
                                     float max_rate_rad_s,float angle_kp)
{
    float error=target+delta_deg-measured;
    float lead=angle_kp>0.0f?max_rate_rad_s/angle_kp:0.0f;
    if(!isfinite(error))return measured;
    error=fmodf(error+180.0f,360.0f);
    if(error<0.0f)error+=360.0f;
    error-=180.0f;
    return measured+fminf(fmaxf(error,-lead),lead);
}

/* Wheels at front/right/back/left of the 315deg body reference, in ID1/2/4/5 order.
   Lateral wheel signs corrected from vehicle test; motor-coordinate reversal is separate.
   Per-wheel signs require suspended-wheel verification; do not copy reference motor flags. */
static inline void ControlWheelComponents(float forward,float right,float spin,
                                          float translation[4],float rotation[4])
{
    translation[0]=-right;translation[1]=-forward;
    translation[2]=right;translation[3]=forward;
    for(unsigned i=0U;i<4U;++i)rotation[i]=spin;
}

#endif
