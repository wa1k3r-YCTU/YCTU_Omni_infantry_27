#ifndef LIFT_RECOVERY_H
#define LIFT_RECOVERY_H
#include "lift_probe.h"
#include "pitch_manual_control.h"
#include "lift_position_control.h"
#include "vehicle_mode.h"
#include "match_sequence.h"

typedef struct {
    uint32_t magic,tick,desired,state,recovering,request_count,memory_valid,memory_error;
    uint32_t memory_sequence,feedback_ready,pitch_ready,arriving,tx_ok,tx_fail;
    float goal,position,trajectory,velocity_target,torque,integral,level_error;
    uint32_t pitch_unlocked,arrival_blockers,hold_active,trajectory_done,pitch_release_blockers;
    float hold_blend,position_error,proportional_nm,damping_nm,torque_raw;
    uint32_t sequence_stage,alignment_ready;float command_goal;
} LiftRecoveryDebug;
/* Bit masks explain a withheld arrival / Pitch release in passive telemetry. */
enum {LR_BLOCK_INPUT=1U,LR_BLOCK_LOWER=2U,LR_BLOCK_PITCH=4U,LR_BLOCK_TRAJECTORY=8U,
      LR_BLOCK_POSITION=16U,LR_BLOCK_SPEED=32U,LR_BLOCK_DWELL=64U};
extern volatile LiftRecoveryDebug lift_recovery_debug;
void LiftRecoveryService(uint8_t active,uint8_t mode,uint8_t right,uint8_t b,uint32_t generation);
float LiftRecoveryTorque(uint32_t now);
uint8_t LiftRecoveryRequested(void);
void LiftRecoverySendState(void);
void LiftRecoveryLog(void);

#ifdef LIFT_RECOVERY_IMPLEMENTATION
#include "lift_mode_memory.h"
volatile LiftRecoveryDebug lift_recovery_debug;
static LiftModeMemory lift_memory;
static LiftPositionControl lift_position;
static uint8_t lift_initialized,lift_key_last,lift_recovering=1U,lift_requested,lift_desired;
static uint32_t lift_generation,lift_arrival_tick,lift_last_torque_tick,lift_last_switch;
static uint8_t lift_arriving;
static uint8_t lift_pitch_unlocked,lift_pitch_arriving;
static uint32_t lift_pitch_arrival_tick;
static MatchSequence match_sequence;
static float match_hold_position;
static uint8_t match_hold_captured,match_was_moving;
/* 仅升起态启动/电机掉电恢复使用：下端到位 -> 上端回水平 -> 恢复整车控制。 */
static uint8_t lift_restore_deployed,lift_restore_lower_ready,lift_restore_level_stable;
static uint32_t lift_restore_level_tick,lift_restore_window_tick;
static uint8_t lift_restore_window_pending;

uint8_t LiftRecoveryRequested(void){return lift_requested;}

void LiftRecoveryService(uint8_t active,uint8_t mode,uint8_t right,uint8_t b,uint32_t generation)
{
    uint32_t now=HAL_GetTick();uint8_t down=right || b;
    if(!lift_initialized) {
        LiftMemoryLoad(&lift_memory);lift_initialized=1U;
        lift_desired=lift_memory.mode; /* Empty journal defaults FOLDED. */
        lift_restore_deployed=lift_desired==VEHICLE_DEPLOYED;
        lift_key_last=down;lift_generation=generation;
    }
    lift_requested=active && (mode==VT03_MODE_N || mode==VT03_MODE_S);
    if(!lift_requested || generation!=lift_generation)lift_key_last=down;
    else if(down && !lift_key_last && now-lift_last_switch>=200U) {
        uint8_t next=lift_desired==VEHICLE_FOLDED?VEHICLE_DEPLOYED:VEHICLE_FOLDED;
        /* Commit intention BEFORE motion. Do not infer intention from a fallen link. */
        if(LiftMemorySave(&lift_memory,next)) {
            lift_desired=next;++lift_recovery_debug.request_count;
            lift_recovering=1U;lift_position=(LiftPositionControl){0};
            lift_pitch_unlocked=lift_pitch_arriving=lift_arriving=0U;
            match_sequence=(MatchSequence){0};match_hold_captured=0U;
            lift_restore_deployed=lift_restore_lower_ready=lift_restore_level_stable=0U;
        }
        lift_last_switch=now;
    }
    lift_key_last=down;lift_generation=generation;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    LiftProbeDebug fb=lift_probe_debug;PitchManualDebug pitch=pitch_manual_debug;
    __set_PRIMASK(irq);now=HAL_GetTick();
    uint8_t feedback=fb.config_ready && fb.ranges_valid && fb.feedback_count &&
        now-fb.feedback_tick<100U && fb.status==1U && fb.phase==LP_ENABLED &&
        isfinite(fb.position) && isfinite(fb.velocity);
    uint8_t upper=pitch.phase==2U && pitch.imu_valid &&
        pitch.feedback_count && now-pitch.feedback_tick<100U && now-pitch.imu_tick<=20U;
    if(!lift_requested || !feedback || !upper) {
        if(lift_desired==VEHICLE_DEPLOYED)lift_restore_deployed=1U;
        lift_restore_lower_ready=lift_restore_level_stable=lift_restore_window_pending=0U;
        lift_recovering=1U;lift_arriving=0U;lift_position=(LiftPositionControl){0};
        lift_pitch_unlocked=lift_pitch_arriving=0U;
        match_sequence=(MatchSequence){0};match_hold_captured=0U;
        lift_recovery_debug.torque=lift_recovery_debug.integral=0.0f;
        lift_recovery_debug.velocity_target=0.0f;lift_recovery_debug.trajectory=fb.position;
    }
    float goal=lift_desired==VEHICLE_FOLDED?LIFT_FOLDED_RAD:LIFT_DEPLOYED_RAD;
    float level_error=PitchManualWrap(PITCH_HORIZONTAL_IMU_RAD-pitch.imu_tilt);
    if(!match_hold_captured && feedback){match_hold_position=fb.position;match_hold_captured=1U;}
    uint8_t move_ready=1U;
    if(lift_recovering){
        move_ready=MatchSequenceStep(&match_sequence,now,(uint8_t)lift_desired,
            lift_requested && feedback && upper,
            lift_restore_deployed || CAN_match_yaw_ready(),CAN_match_body_stopped(),
            lift_restore_deployed ||
            (fabsf(level_error)<=LIFT_LEVEL_ARRIVAL_RAD && fabsf(pitch.gyro_rate)<=LIFT_LEVEL_ARRIVAL_RATE));
    }else match_sequence.stage=MATCH_READY;
    if(!move_ready && match_was_moving && feedback){
        match_hold_position=fb.position;lift_position=(LiftPositionControl){0};
    }
    match_was_moving=move_ready;
    float command_goal=move_ready?goal:match_hold_position;
    uint8_t trajectory_done=move_ready && lift_position.initialized && lift_position.goal==goal &&
        lift_position.elapsed>=LIFT_RETURN_TIME_S-.00001f;
    uint32_t base_blockers=(!lift_requested?LR_BLOCK_INPUT:0U) |
        (!feedback?LR_BLOCK_LOWER:0U) | (!upper?LR_BLOCK_PITCH:0U) |
        (!trajectory_done?LR_BLOCK_TRAJECTORY:0U);
    uint32_t arrival_blockers=base_blockers |
        (fabsf(fb.position-goal)>LIFT_ARRIVAL_RAD?LR_BLOCK_POSITION:0U) |
        (fabsf(fb.velocity)>LIFT_ARRIVAL_RATE?LR_BLOCK_SPEED:0U);
    /* 恢复升起态时，下端稳定到位后才释放Pitch关节保持，开始世界水平轨迹。
     * 此前不把Pitch水平误差作为4340运动前置条件，避免相互等待。
     */
    if(lift_recovering && !arrival_blockers) {
        if(!lift_arriving){lift_arriving=1U;lift_arrival_tick=now;}
        if(now-lift_arrival_tick>=LIFT_ARRIVAL_DWELL_MS){
            if(lift_restore_deployed){ /* World-level release uses its own +/-5deg window below. */ }
            else if(lift_desired==VEHICLE_DEPLOYED || fabsf(level_error)<=LIFT_LEVEL_ARRIVAL_RAD)
                lift_recovering=0U;
        }
    } else lift_arriving=0U;
    /* Recovery never homes Yaw. Only the actual lower-joint angle opens the
       world-level loop, even if the link fell behind, in front, or beyond fold. */
    if(lift_restore_deployed && !lift_restore_lower_ready){
        uint8_t in_window=move_ready && feedback && upper &&
            fabsf(fb.position-LIFT_RESTORE_LEVEL_CENTER_RAD)<=LIFT_RESTORE_LEVEL_WINDOW_RAD;
        if(in_window){
            if(!lift_restore_window_pending){lift_restore_window_pending=1U;lift_restore_window_tick=now;}
            if(now-lift_restore_window_tick>=LIFT_RESTORE_LEVEL_DWELL_MS)lift_restore_lower_ready=1U;
        }else lift_restore_window_pending=0U;
    }
    if(lift_restore_deployed && lift_restore_lower_ready){
        uint8_t level_ready=move_ready && !arrival_blockers && upper && !pitch.homing &&
            fabsf(level_error)<=LIFT_LEVEL_ARRIVAL_RAD && fabsf(pitch.gyro_rate)<=LIFT_LEVEL_ARRIVAL_RATE;
        if(level_ready){
            if(!lift_restore_level_stable){lift_restore_level_stable=1U;lift_restore_level_tick=now;}
            if(now-lift_restore_level_tick>=LIFT_ARRIVAL_DWELL_MS){
                lift_restore_deployed=0U;lift_recovering=0U;
            }
        }else lift_restore_level_stable=0U;
    }
    if(lift_recovering && !arrival_blockers)arrival_blockers|=LR_BLOCK_DWELL;
    uint32_t release_blockers=base_blockers |
        (lift_restore_deployed?LR_BLOCK_PITCH:0U) |
        (fabsf(fb.position-goal)>LIFT_PITCH_RELEASE_RAD?LR_BLOCK_POSITION:0U) |
        (fabsf(fb.velocity)>LIFT_PITCH_RELEASE_RATE?LR_BLOCK_SPEED:0U);
    if(lift_desired==VEHICLE_FOLDED) {
        lift_pitch_unlocked=lift_pitch_arriving=0U;
    } else if(!lift_pitch_unlocked && !release_blockers) {
        if(!lift_pitch_arriving){lift_pitch_arriving=1U;lift_pitch_arrival_tick=now;}
        if(now-lift_pitch_arrival_tick>=LIFT_PITCH_RELEASE_DWELL_MS)lift_pitch_unlocked=1U;
    } else if(release_blockers)lift_pitch_arriving=0U;
    if(!lift_pitch_unlocked && !release_blockers)release_blockers|=LR_BLOCK_DWELL;
    /* Once raised, a mechanical disturbance is corrected by the hold loop.
       It must not restart homing or repeatedly seize the Pitch controls. */
    PitchManualRecoveryHold(lift_restore_deployed && !lift_restore_lower_ready);
    /* Releasing the joint hold starts a NEW level trajectory at current IMU tilt. */
    PitchManualRequireLevel(!lift_pitch_unlocked || lift_desired==VEHICLE_FOLDED);
    irq=__get_PRIMASK();__disable_irq();
    lift_recovery_debug.tick=now;lift_recovery_debug.desired=lift_desired;
    lift_recovery_debug.recovering=lift_recovering;
    lift_recovery_debug.state=lift_recovering ?
        (lift_desired==VEHICLE_DEPLOYED?VEHICLE_RISING:VEHICLE_LOWERING):lift_desired;
    lift_recovery_debug.feedback_ready=feedback;lift_recovery_debug.pitch_ready=upper;
    lift_recovery_debug.memory_valid=lift_memory.valid;lift_recovery_debug.memory_error=lift_memory.error;
    lift_recovery_debug.memory_sequence=lift_memory.sequence;lift_recovery_debug.arriving=lift_arriving;
    lift_recovery_debug.goal=goal;lift_recovery_debug.position=fb.position;
    lift_recovery_debug.level_error=level_error;
    lift_recovery_debug.pitch_unlocked=lift_pitch_unlocked;
    lift_recovery_debug.arrival_blockers=arrival_blockers;
    lift_recovery_debug.pitch_release_blockers=release_blockers;
    lift_recovery_debug.trajectory_done=trajectory_done;
    lift_recovery_debug.hold_active=lift_position.hold_active;
    lift_recovery_debug.hold_blend=lift_position.hold_blend;
    lift_recovery_debug.position_error=goal-fb.position;
    lift_recovery_debug.proportional_nm=lift_position.proportional_nm;
    lift_recovery_debug.damping_nm=lift_position.damping_nm;
    lift_recovery_debug.torque_raw=lift_position.torque_raw;
    lift_recovery_debug.sequence_stage=match_sequence.stage;
    lift_recovery_debug.alignment_ready=move_ready;
    lift_recovery_debug.command_goal=command_goal;
    lift_recovery_debug.magic=0x4C520026U;
    __set_PRIMASK(irq);
}

float LiftRecoveryTorque(uint32_t now)
{
    float dt=lift_last_torque_tick?fminf(.020f,(now-lift_last_torque_tick)*.001f):.004f;
    lift_last_torque_tick=now;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    LiftProbeDebug fb=lift_probe_debug;PitchManualDebug pitch=pitch_manual_debug;
    __set_PRIMASK(irq);now=HAL_GetTick();
    if(!lift_requested || !fb.ranges_valid || !fb.config_ready || !fb.feedback_count ||
       now-fb.feedback_tick>=100U || fb.status!=1U || pitch.phase!=2U ||
       !pitch.imu_valid || now-pitch.feedback_tick>=100U || now-pitch.imu_tick>20U ||
       !isfinite(fb.position) || !isfinite(fb.velocity)) {
        lift_position=(LiftPositionControl){0};lift_recovery_debug.torque=0;return 0;
    }
    float torque=LiftPositionStep(&lift_position,lift_recovery_debug.command_goal,fb.position,fb.velocity,dt);
    lift_recovery_debug.trajectory=lift_position.target;
    lift_recovery_debug.velocity_target=lift_position.velocity_target;
    lift_recovery_debug.torque=torque;lift_recovery_debug.integral=lift_position.integral;
    return torque;
}

void LiftRecoverySendState(void)
{
    static uint32_t last,last_state=0xFFFFFFFFU;uint32_t now=HAL_GetTick();
    if(now-last<20U && last_state==lift_recovery_debug.state)return;
    CAN_TxHeaderTypeDef h={0};uint32_t box;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    LiftRecoveryDebug snapshot=lift_recovery_debug;
    uint8_t restore_flags=lift_restore_deployed?VEHICLE_RECOVERY_LOWER_FIRST:0U;
    __set_PRIMASK(irq);
    uint8_t state=snapshot.magic==0x4C520026U?(uint8_t)snapshot.state:VEHICLE_FAULT;
    uint8_t d[5]={VEHICLE_RECOVERY_PROTOCOL_VERSION,state,
        (uint8_t)snapshot.desired,(uint8_t)snapshot.memory_error,
        (uint8_t)(state==VEHICLE_RISING?restore_flags:0U)};
    h.StdId=CAN_VEHICLE_RECOVERY_ID;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=5U;
    irq=__get_PRIMASK();__disable_irq();
    if(HAL_CAN_AddTxMessage(&hcan1,&h,d,&box)==HAL_OK){last=now;last_state=snapshot.state;++lift_recovery_debug.tx_ok;}
    else ++lift_recovery_debug.tx_fail;
    __set_PRIMASK(irq);
}

void LiftRecoveryLog(void)
{
    static uint32_t last;static char text[384];uint32_t now=HAL_GetTick();
    if(now-last<500U || huart1.gState!=HAL_UART_STATE_READY)return;
    uint32_t irq=__get_PRIMASK();__disable_irq();LiftRecoveryDebug d=lift_recovery_debug;__set_PRIMASK(irq);
    int n=snprintf(text,sizeof(text),"[MATCH_SEQUENCE_V26] t=%lu desired=%lu state=%lu recover=%lu ready=%lu/%lu goal=%ld p=%ld traj=%ld rate=%ld T=%ld I=%ld level=%ld memory=%lu/%lu/%lu pitch=%lu block=%lx/%lx done=%lu hold=%lu/%ld P=%ld D=%ld raw=%ld\r\n",
        (unsigned long)d.tick,(unsigned long)d.desired,(unsigned long)d.state,(unsigned long)d.recovering,
        (unsigned long)d.feedback_ready,(unsigned long)d.pitch_ready,(long)(d.goal*1000),
        (long)(d.position*1000),(long)(d.trajectory*1000),(long)(d.velocity_target*1000),
        (long)(d.torque*1000),(long)(d.integral*1000),(long)(d.level_error*1000),
        (unsigned long)d.memory_valid,(unsigned long)d.memory_error,(unsigned long)d.memory_sequence,
        (unsigned long)d.pitch_unlocked,(unsigned long)d.arrival_blockers,(unsigned long)d.pitch_release_blockers,
        (unsigned long)d.trajectory_done,(unsigned long)d.hold_active,(long)(d.hold_blend*1000),
        (long)(d.proportional_nm*1000),(long)(d.damping_nm*1000),(long)(d.torque_raw*1000));
    if(n>0 && (unsigned)n<sizeof(text) && HAL_UART_Transmit_DMA(&huart1,(uint8_t*)text,(uint16_t)n)==HAL_OK)last=now;
}
#endif
#endif
