#ifndef PITCH_MANUAL_CONTROL_H
#define PITCH_MANUAL_CONTROL_H
#include "pitch_manual_math.h"
#include "pitch_imu_feedback.h"

enum {PM_NONE=0,PM_FC=1,PM_FD=2,PM_TORQUE=3};
enum {PM_STOP_NONE=0,PM_STOP_INPUT=1,PM_STOP_FEEDBACK=2,PM_STOP_FAULT=3,PM_STOP_TX=4,PM_STOP_IMU=5};
typedef struct {
    uint32_t count,tick;
    float position,velocity,torque;
    uint8_t status,mos,rotor;
} PitchManualFeedback;
typedef struct {
    uint32_t magic,tick,feedback_tick,feedback_count,generation,tx_ok,tx_fail,rx_rejected;
    float position,velocity,feedback_torque,target,torque,integral_nm,command_velocity;
    int16_t stick;
    uint8_t phase,action,stop,rc_active,mode,limits_calibrated;
    float angle_target,angle_actual,gyro_rate,imu_tilt;
    uint32_t imu_tick,imu_count,imu_valid;
    float horizontal_encoder,horizontal_goal;
    uint32_t homing;
} PitchManualDebug;
typedef struct {
    uint32_t tick,feedback_tick;
    float position,velocity,target,torque,feedback_torque,integral_nm,previous_position;
    int16_t stick;
    uint8_t phase,status,action,stop;
    float angle_target;
} PitchManualTraceSample;
#define PITCH_MANUAL_TRACE_CAPACITY 1024U
typedef struct {
    uint32_t write,count,generation,active,trigger_tick,last_sample,was_moving,triggered;
    PitchManualTraceSample sample[PITCH_MANUAL_TRACE_CAPACITY];
} PitchManualTrace;
extern volatile PitchManualDebug pitch_manual_debug;
extern volatile PitchManualTrace pitch_manual_trace;
void PitchManualReceive(uint32_t now,const uint8_t data[8]);
void PitchManualService(uint8_t active,uint8_t mode,int16_t stick,uint32_t generation);
void PitchManualLog(void);
void PitchManualRequireLevel(uint8_t required);
void PitchManualRecoveryHold(uint8_t required);

#ifdef PITCH_MANUAL_IMPLEMENTATION
#include <string.h>
#include <stdio.h>
volatile PitchManualDebug pitch_manual_debug;
volatile PitchManualTrace pitch_manual_trace;
static volatile PitchManualFeedback pitch_manual_feedback;
static uint8_t pitch_level_required;
static uint8_t pitch_recovery_hold;
void PitchManualRequireLevel(uint8_t required){pitch_level_required=required;}
/* 升起态断电恢复：4340先到位，上端暂保持重新使能时的关节角，不抢先回水平。 */
void PitchManualRecoveryHold(uint8_t required){pitch_recovery_hold=required;}

void PitchManualReceive(uint32_t now,const uint8_t d[8])
{
    /* Only CAN2 standard data DLC8 / Master0x11 reaches this function. */
    if((d[0]&15U)!=DM_PITCH_4310_CAN_ID) {++pitch_manual_debug.rx_rejected;return;}
    /* A register reply must never be mistaken for a fresh motion/enable reply. */
    if(d[0]==DM_PITCH_4310_CAN_ID && d[1]==0U &&
       (d[2]==0x33U || d[2]==0x55U || d[2]==0xAAU))return;
    uint16_t p=((uint16_t)d[1]<<8)|d[2];
    uint16_t v=((uint16_t)d[3]<<4)|(d[4]>>4);
    uint16_t t=((uint16_t)(d[4]&15U)<<8)|d[5];
    pitch_manual_feedback.position=p*(25.0f/65535.0f)-12.5f;
    pitch_manual_feedback.velocity=v*(60.0f/4095.0f)-30.0f;
    pitch_manual_feedback.torque=t*(20.0f/4095.0f)-10.0f;
    pitch_manual_feedback.status=d[0]>>4;pitch_manual_feedback.mos=d[6];
    pitch_manual_feedback.rotor=d[7];pitch_manual_feedback.tick=now;
    ++pitch_manual_feedback.count;
}

static uint8_t PitchManualSend(uint8_t action,float torque)
{
    HAL_StatusTypeDef result;
    if(action==PM_FC)result=DM_EnableMotor(&hcan2,DM_PITCH_4310_CAN_ID);
    else if(action==PM_FD)result=DM_DisableMotor(&hcan2,DM_PITCH_4310_CAN_ID);
    else result=DM4310_MIT_CtrlMotor(&hcan2,DM_PITCH_4310_CAN_ID,0,0,0,0,torque);
    if(result==HAL_OK)++pitch_manual_debug.tx_ok;else ++pitch_manual_debug.tx_fail;
    return result==HAL_OK;
}

static void PitchManualRecord(uint32_t now,const PitchManualFeedback *fb,
                             const PitchManualMath *math,int16_t stick,
                             uint8_t phase,uint8_t action,uint8_t stop,float torque)
{
    uint8_t moving=PitchManualInputSpeed(stick)!=0.0f;
    if(action==PM_FC && !pitch_manual_trace.active) {
        pitch_manual_trace.write=pitch_manual_trace.count=0;
        ++pitch_manual_trace.generation;pitch_manual_trace.active=1;
        pitch_manual_trace.was_moving=pitch_manual_trace.triggered=0;
        pitch_manual_trace.last_sample=now-8U;
    }
    if(action==PM_TORQUE && moving && !pitch_manual_trace.active) {
        pitch_manual_trace.write=pitch_manual_trace.count=0;
        ++pitch_manual_trace.generation;pitch_manual_trace.active=1;
        pitch_manual_trace.triggered=0;pitch_manual_trace.last_sample=now-8U;
    }
    if(!pitch_manual_trace.active)return;
    if(action==PM_TORQUE) {
        if(moving)pitch_manual_trace.triggered=0;
        else if(pitch_manual_trace.was_moving) {
            pitch_manual_trace.trigger_tick=now;pitch_manual_trace.triggered=1;
        }
        pitch_manual_trace.was_moving=moving;
    }
    if(now-pitch_manual_trace.last_sample>=8U || action==PM_FD) {
        PitchManualTraceSample t={0};t.tick=now;t.feedback_tick=fb->tick;
        t.position=fb->position;t.velocity=math->rate_filtered;t.target=math->velocity_target;
        t.torque=torque;t.feedback_torque=fb->torque;t.integral_nm=math->integral_nm;
        t.previous_position=math->position;t.angle_target=math->position_target;t.stick=stick;
        t.phase=phase;t.status=fb->status;t.action=action;t.stop=stop;
        pitch_manual_trace.sample[pitch_manual_trace.write]=t;
        pitch_manual_trace.write=(pitch_manual_trace.write+1U)%PITCH_MANUAL_TRACE_CAPACITY;
        if(pitch_manual_trace.count<PITCH_MANUAL_TRACE_CAPACITY)++pitch_manual_trace.count;
        pitch_manual_trace.last_sample=now;
    }
    if(action==PM_FD || (pitch_manual_trace.triggered &&
       now-pitch_manual_trace.trigger_tick>=1200U))pitch_manual_trace.active=0;
}

void PitchManualService(uint8_t active,uint8_t mode,int16_t stick,uint32_t generation)
{
    static PitchManualMath math;
    static uint32_t last_step,first_fc,last_fc,baseline,last_fd,last_generation,last_recovery;
    static uint8_t phase,stop,last_action,last_level,last_hold,tx_deferred;
    uint32_t now=HAL_GetTick();if(now-last_step<4U)return;
    float dt=fminf(.020f,(now-last_step)*.001f);last_step=now;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    PitchManualFeedback fb=pitch_manual_feedback;__set_PRIMASK(irq);
    PitchImuFeedback imu=PitchImuRead();
    now=HAL_GetTick(); /* Snapshot timestamps cannot be newer than this clock. */
    uint8_t imu_ready=imu.valid && now-imu.tick<=20U;
    uint8_t allowed=active && (mode==VT03_MODE_N || mode==VT03_MODE_S);
    uint8_t action=PM_NONE;float torque=0;
    if(pitch_level_required || pitch_recovery_hold)stick=0;
    if(!allowed) {phase=0;stop=PM_STOP_INPUT;math=(PitchManualMath){0};action=PM_FD;}
    else {
        if(last_generation!=generation) {
            phase=0;stop=PM_STOP_NONE;math=(PitchManualMath){0};
        }
        uint8_t fresh=fb.count && now-fb.tick<100U;
        /* A motor power outage is recoverable in an unchanged valid N mode.
           Clear stale controller state, retry FC, then wait for a NEW enabled
           feedback before applying torque or starting the horizontal trajectory.
           Never issue fault-clear commands to an actively faulting driver. */
        if(phase==3 && now-last_recovery>=200U && imu_ready &&
           (!fresh || fb.status<=1U)) {
            last_recovery=now;phase=0;stop=PM_STOP_NONE;math=(PitchManualMath){0};
        }
        if(fresh && (fb.status>1U || !isfinite(fb.position) || !isfinite(fb.velocity))) {
            phase=3;stop=PM_STOP_FAULT;
        }
        if(phase==0 && !imu_ready) {stop=PM_STOP_IMU;action=PM_FD;}
        else if(phase==0) {
            first_fc=last_fc=now;baseline=fb.count;phase=1;stop=PM_STOP_NONE;action=PM_FC;
        } else if(phase==1) {
            if(fresh && fb.status==1U && fb.count!=baseline &&
               (int32_t)(fb.tick-first_fc)>0)phase=2;
            else if(now-last_fc>=24U){last_fc=now;action=PM_FC;}
        }
        if(phase==2) {
            if(!fresh || fb.status!=1U){phase=3;stop=PM_STOP_FEEDBACK;}
            else if(!imu_ready){phase=3;stop=PM_STOP_IMU;}
            else {
                action=PM_TORQUE;
                if(pitch_recovery_hold){
                    /* 此阶段保持相对关节位置，使用电机速度，避免IMU水平环抵消连杆运动。
                     * 单独坐标初始化，退出时清积分并重新从当前IMU姿态规划回水平。
                     */
                    if(!math.initialized || !last_hold){
                        math=(PitchManualMath){0};math.initialized=1U;
                        math.previous_position=math.position=math.position_target=fb.position;
                        math.horizontal_goal=fb.position;math.rate_filtered=fb.velocity;
                    }
                    torque=PitchManualMathStep(&math,0.0f,fb.position,fb.velocity,dt);
                }else{
                    if(!math.initialized || last_hold || (pitch_level_required && !last_level))
                        PitchManualStart(&math,imu.tilt,imu.rate,fb.position);
                    torque=PitchManualMathStepMode(&math,mode==VT03_MODE_S?
                        (float)stick*(PITCH_MOUSE_RATE_RAD_S/660.0f):PitchManualInputSpeed(stick),
                        imu.tilt,imu.rate,dt,(uint8_t)(mode==VT03_MODE_S && !pitch_level_required));
                }
            }
        }
        if(phase==3){action=PM_FD;math=(PitchManualMath){0};torque=0;}
    }
    last_generation=generation;last_level=pitch_level_required;last_hold=pitch_recovery_hold;
    if(action!=PM_NONE && (action!=PM_FD || last_action!=PM_FD || now-last_fd>=20U)) {
        if(action==PM_FD)last_fd=now;
        if(!PitchManualSend(action,torque)) {
            if(action==PM_TORQUE && ++tx_deferred<MOTOR_TX_MAX_DEFERRED_CYCLES){
                action=PM_NONE; /* Preserve the loop through a single mailbox collision. */
            }else{phase=3;stop=PM_STOP_TX;math=(PitchManualMath){0};torque=0;action=PM_FD;}
        }else tx_deferred=0U;
    }
    last_action=action;
    pitch_manual_debug.magic=0x504D0024U;pitch_manual_debug.tick=now;
    pitch_manual_debug.feedback_tick=fb.tick;pitch_manual_debug.feedback_count=fb.count;
    pitch_manual_debug.generation=generation;pitch_manual_debug.position=fb.position;
    pitch_manual_debug.velocity=fb.velocity;pitch_manual_debug.feedback_torque=fb.torque;
    pitch_manual_debug.target=math.velocity_target;pitch_manual_debug.torque=torque;
    pitch_manual_debug.integral_nm=math.integral_nm;
    pitch_manual_debug.command_velocity=math.command_velocity;pitch_manual_debug.stick=stick;
    pitch_manual_debug.phase=phase;pitch_manual_debug.action=action;
    pitch_manual_debug.stop=stop;pitch_manual_debug.rc_active=active;pitch_manual_debug.mode=mode;
    pitch_manual_debug.limits_calibrated=PITCH_MANUAL_LIMITS_CALIBRATED;
    pitch_manual_debug.angle_target=math.position_target;pitch_manual_debug.angle_actual=math.position;
    pitch_manual_debug.gyro_rate=pitch_recovery_hold?imu.rate:math.rate_filtered;
    pitch_manual_debug.imu_tilt=imu.tilt;
    pitch_manual_debug.imu_tick=imu.tick;pitch_manual_debug.imu_count=imu.count;
    pitch_manual_debug.imu_valid=imu_ready;
    pitch_manual_debug.horizontal_encoder=PITCH_HORIZONTAL_ENCODER_RAD;
    pitch_manual_debug.horizontal_goal=math.horizontal_goal;
    pitch_manual_debug.homing=math.homing;
    PitchManualRecord(now,&fb,&math,stick,phase,action,stop,torque);
}

void PitchManualLog(void)
{
    static uint32_t last;
    static char text[384];
    uint32_t now=HAL_GetTick();
    if(now-last<200U || huart1.gState!=HAL_UART_STATE_READY)return;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    PitchManualDebug d=pitch_manual_debug;__set_PRIMASK(irq);
    int n=snprintf(text,sizeof(text),"[PITCH_WORLD_LEVEL_V24] t=%lu rc=%u mode=%u phase=%u action=%u stop=%u stick=%d p_mrad=%ld v_mrad_s=%ld target=%ld torque_mNm=%ld load_mNm=%ld fb_mNm=%ld fb=%lu age=%lu tx=%lu/%lu limits=%u trace=%lu/%lu angle=%ld/%ld gyro=%ld imu=%lu/%lu home=%lu/%ld\r\n",
        (unsigned long)d.tick,d.rc_active,d.mode,d.phase,d.action,d.stop,d.stick,
        (long)(d.position*1000),(long)(d.velocity*1000),(long)(d.target*1000),
        (long)(d.torque*1000),(long)(d.integral_nm*1000),(long)(d.feedback_torque*1000),
        (unsigned long)d.feedback_count,(unsigned long)(d.tick-d.feedback_tick),
        (unsigned long)d.tx_ok,(unsigned long)d.tx_fail,d.limits_calibrated,
        (unsigned long)pitch_manual_trace.generation,(unsigned long)pitch_manual_trace.active,
        (long)(d.angle_target*1000),(long)(d.angle_actual*1000),(long)(d.gyro_rate*1000),
        (unsigned long)(d.tick-d.imu_tick),(unsigned long)d.imu_valid,
        (unsigned long)d.homing,(long)(d.horizontal_goal*1000));
    if(n>0 && (unsigned)n<sizeof(text) &&
       HAL_UART_Transmit_DMA(&huart1,(uint8_t*)text,(uint16_t)n)==HAL_OK)last=now;
}
#endif
#endif
