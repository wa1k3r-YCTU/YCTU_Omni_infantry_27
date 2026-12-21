#ifndef LIFT_PROBE_H
#define LIFT_PROBE_H
#include <stdint.h>
#include <math.h>

/* DM-J4340P-2EC manual V1.2 pp12-20. Read-only register protocol,
   plus the N-mode enable/torque transport used by the lift recovery executor. */
enum {LP_NONE=0,LP_QUERY=1,LP_FC=2,LP_FD=3,LP_ZERO=4,LP_TORQUE=5};
enum {LP_IDLE=0,LP_WAIT_ENABLE=1,LP_ENABLED=2,LP_STOPPED=3,LP_ZEROED=4};
enum {LP_OK=0,LP_NOT_REQUESTED=1,LP_CONFIG_MISSING=2,LP_CONFIG_MISMATCH=3,
      LP_DRIVER_FAULT=4,LP_FEEDBACK_LOST=5,LP_TX_FAILED=6};
typedef struct {
    uint32_t magic,tick,feedback_tick,feedback_count,register_count,rx_rejected;
    uint32_t tx_ok,tx_fail,enable_tx_ok,disable_tx_ok,zero_tx_ok,query_tx_ok;
    uint32_t enable_confirmed,config_seen,config_ready,requested,action,phase,wait_reason;
    float position,velocity,torque,pmax,vmax,tmax,p_m,xout,vbus,gear_ratio;
    uint32_t master_id,can_id,ctrl_mode,baud_code,timeout,status,mos_temp,rotor_temp;
    uint32_t raw_p,raw_v,raw_t,last_rid,last_register_tick,ranges_valid,firmware_version;
    float requested_torque;uint32_t torque_tx_ok;
} LiftProbeDebug;
extern volatile LiftProbeDebug lift_probe_debug;
uint8_t LiftProbeReceive(uint32_t now,const uint8_t data[8]);
void LiftProbeService(uint8_t active,uint8_t mode,uint8_t right_held);
void LiftProbeLog(void);
float LiftRecoveryTorque(uint32_t now);

#ifdef LIFT_PROBE_IMPLEMENTATION
#include <string.h>
#include <stdio.h>
volatile LiftProbeDebug lift_probe_debug;
/* Core configuration first, then diagnostics. Each read has its own pending
   request and timestamp; a register reply must never refresh motion freshness. */
static const uint8_t lift_probe_rids[]={0x07,0x08,0x0A,0x23,0x15,0x16,0x17,
                                       0x09,0x14,0x3C,0x50,0x51,0x0E};
#define LIFT_PROBE_REGISTER_COUNT 13U
#define LIFT_PROBE_CONFIG_MASK 0x7FU
static volatile uint32_t lift_probe_pending[LIFT_PROBE_REGISTER_COUNT];
static volatile uint32_t lift_probe_request_tick[LIFT_PROBE_REGISTER_COUNT];
static volatile uint32_t lift_probe_reply_tick[LIFT_PROBE_REGISTER_COUNT];

static int LiftProbeIndex(uint8_t rid)
{
    for(unsigned i=0;i<LIFT_PROBE_REGISTER_COUNT;++i)if(lift_probe_rids[i]==rid)return (int)i;
    return -1;
}

uint8_t LiftProbeReceive(uint32_t now,const uint8_t d[8])
{
    if((d[0]&15U)!=(DM_LINK_4340_CAN_ID&15U)){++lift_probe_debug.rx_rejected;return 0;}
    if(d[0]==DM_LINK_4340_CAN_ID && d[1]==0U &&
       (d[2]==0x33U || d[2]==0x55U || d[2]==0xAAU)) {
        int index=LiftProbeIndex(d[3]);
        if(d[2]!=0x33U || index<0 || !lift_probe_pending[index] ||
           now-lift_probe_request_tick[index]>=500U){++lift_probe_debug.rx_rejected;return 0;}
        lift_probe_pending[index]=0;
        uint32_t u=(uint32_t)d[4]|((uint32_t)d[5]<<8)|((uint32_t)d[6]<<16)|((uint32_t)d[7]<<24);
        float f;memcpy(&f,&u,sizeof(f));
        uint8_t valid=1U;
        switch(d[3]) {
        case 0x07:lift_probe_debug.master_id=u;break;
        case 0x08:lift_probe_debug.can_id=u;break;
        case 0x0A:lift_probe_debug.ctrl_mode=u;break;
        case 0x23:lift_probe_debug.baud_code=u;break;
        case 0x15:valid=isfinite(f)&&f>0.0f&&f<=10000.0f;if(valid)lift_probe_debug.pmax=f;break;
        case 0x16:valid=isfinite(f)&&f>0.0f&&f<=10000.0f;if(valid)lift_probe_debug.vmax=f;break;
        case 0x17:valid=isfinite(f)&&f>0.0f&&f<=10000.0f;if(valid)lift_probe_debug.tmax=f;break;
        case 0x09:lift_probe_debug.timeout=u;break;
        case 0x14:valid=isfinite(f)&&f>0.0f;if(valid)lift_probe_debug.gear_ratio=f;break;
        case 0x3C:valid=isfinite(f)&&f>=0.0f;if(valid)lift_probe_debug.vbus=f;break;
        case 0x50:valid=isfinite(f);if(valid)lift_probe_debug.p_m=f;break;
        case 0x51:valid=isfinite(f);if(valid)lift_probe_debug.xout=f;break;
        case 0x0E:lift_probe_debug.firmware_version=u;break;
        default:valid=0;break;
        }
        if(!valid){lift_probe_debug.config_seen&=~(1U<<index);lift_probe_debug.ranges_valid=0U;
            ++lift_probe_debug.rx_rejected;return 0;}
        lift_probe_reply_tick[index]=now;lift_probe_debug.config_seen|=1U<<index;
        lift_probe_debug.last_rid=d[3];lift_probe_debug.last_register_tick=now;
        ++lift_probe_debug.register_count;return 0;
    }
    uint16_t p=((uint16_t)d[1]<<8)|d[2];
    uint16_t v=((uint16_t)d[3]<<4)|(d[4]>>4);
    uint16_t t=((uint16_t)(d[4]&15U)<<8)|d[5];
    lift_probe_debug.raw_p=p;lift_probe_debug.raw_v=v;lift_probe_debug.raw_t=t;
    lift_probe_debug.status=d[0]>>4;lift_probe_debug.mos_temp=d[6];lift_probe_debug.rotor_temp=d[7];
    lift_probe_debug.ranges_valid=(lift_probe_debug.config_seen&0x70U)==0x70U;
    if(lift_probe_debug.ranges_valid) {
        lift_probe_debug.position=p*(2.0f*lift_probe_debug.pmax/65535.0f)-lift_probe_debug.pmax;
        lift_probe_debug.velocity=v*(2.0f*lift_probe_debug.vmax/4095.0f)-lift_probe_debug.vmax;
        lift_probe_debug.torque=t*(2.0f*lift_probe_debug.tmax/4095.0f)-lift_probe_debug.tmax;
    }
    lift_probe_debug.feedback_tick=now;++lift_probe_debug.feedback_count;return 1;
}

static uint8_t LiftProbeSend(uint8_t action,uint8_t query_index)
{
    HAL_StatusTypeDef result;
    if(action==LP_QUERY) {
        uint8_t d[4]={DM_LINK_4340_CAN_ID,0,0x33,lift_probe_rids[query_index]};
        CAN_TxHeaderTypeDef h={0};uint32_t box;
        h.StdId=0x7FFU;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=4U;
        uint32_t irq=__get_PRIMASK();__disable_irq();
        result=HAL_CAN_AddTxMessage(&hcan2,&h,d,&box);
        if(result==HAL_OK) {
            lift_probe_pending[query_index]=1U;lift_probe_request_tick[query_index]=HAL_GetTick();
            ++lift_probe_debug.query_tx_ok;
        }
        __set_PRIMASK(irq);
    } else if(action==LP_FC) {
        result=DM_EnableMotor(&hcan2,DM_LINK_4340_CAN_ID);
        if(result==HAL_OK)++lift_probe_debug.enable_tx_ok;
    } else if(action==LP_FD) {
        uint16_t id=DM_LINK_4340_CAN_ID;
        if(lift_probe_debug.ctrl_mode>=2U && lift_probe_debug.ctrl_mode<=4U)
            id+=(uint16_t)((lift_probe_debug.ctrl_mode-1U)*0x100U);
        result=DM_DisableMotor(&hcan2,id);
        if(result==HAL_OK)++lift_probe_debug.disable_tx_ok;
    } else if(action==LP_TORQUE) {
        /* The protocol scale is the driver's READ-BACK TMAX, not the 6Nm
           application cap. Position/velocity/gains are zero in torque mode. */
        float torque=LiftRecoveryTorque(HAL_GetTick());
        float range=lift_probe_debug.tmax;
        if(!isfinite(range) || range<=0.0f)return 0U;
        torque=fminf(range,fmaxf(-range,torque));
        float scaled=(torque+range)*(4095.0f/(2.0f*range));
        /* Round toward zero torque so negative quantization cannot exceed
           the requested application torque magnitude. */
        uint16_t t=(uint16_t)(torque<0.0f?ceilf(scaled):floorf(scaled));
        uint8_t d[8]={0x7F,0xFF,0x7F,0xF0,0,0,(uint8_t)(t>>8),(uint8_t)t};
        CAN_TxHeaderTypeDef h={0};uint32_t box;
        h.StdId=DM_LINK_4340_CAN_ID;h.IDE=CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=8U;
        uint32_t irq=__get_PRIMASK();__disable_irq();
        result=HAL_CAN_AddTxMessage(&hcan2,&h,d,&box);__set_PRIMASK(irq);
        lift_probe_debug.requested_torque=torque;
        if(result==HAL_OK)++lift_probe_debug.torque_tx_ok;
    } else {
        /* Zero in every symmetric P/V/T range maps to the same integer midpoint.
           All gains are zero. This checks enabled feedback, NOT load support. */
        result=DM4340_MIT_CtrlMotor(&hcan2,DM_LINK_4340_CAN_ID,0,0,0,0,0);
        if(result==HAL_OK)++lift_probe_debug.zero_tx_ok;
    }
    if(result==HAL_OK)++lift_probe_debug.tx_ok;else ++lift_probe_debug.tx_fail;
    lift_probe_debug.action=action;return result==HAL_OK;
}

void LiftProbeService(uint8_t active,uint8_t mode,uint8_t right_held)
{
    static uint32_t last_step,last_query,last_fc,last_zero,last_fd,first_fc,baseline;
    static uint8_t query_index,phase,last_requested,tx_deferred;
    static uint32_t last_motor_feedback_count,last_motor_feedback_tick;
    uint32_t now=HAL_GetTick();if(now-last_step<4U)return;last_step=now;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    LiftProbeDebug d=lift_probe_debug;now=HAL_GetTick();
    /* Configuration does not change just because a diagnostic read is late.
       Cache validated values while NORMAL status feedback remains live.
       On an actual feedback outage, invalidate before accepting re-enable;
       a power-cycled driver must have its configuration read again. */
    uint8_t live=d.feedback_count && now-d.feedback_tick<100U;
    uint8_t outage=(phase==LP_ENABLED && live && d.status==0U) ||
        (last_motor_feedback_count &&
        ((!live) || (d.feedback_count!=last_motor_feedback_count &&
         d.feedback_tick-last_motor_feedback_tick>=100U)));
    if(outage) {
        lift_probe_debug.config_seen=0U;lift_probe_debug.ranges_valid=0U;
        d.config_seen=0U;d.ranges_valid=0U;
        for(unsigned i=0;i<LIFT_PROBE_REGISTER_COUNT;++i)lift_probe_pending[i]=0U;
        query_index=0U;last_motor_feedback_count=0U;last_motor_feedback_tick=0U;
    }
    if(live) {last_motor_feedback_count=d.feedback_count;last_motor_feedback_tick=d.feedback_tick;}
    __set_PRIMASK(irq);
    now=HAL_GetTick(); /* A copied interrupt timestamp must not appear in the future. */
    uint8_t seen=(d.config_seen&LIFT_PROBE_CONFIG_MASK)==LIFT_PROBE_CONFIG_MASK;
    uint8_t config=seen && d.master_id==DM_LINK_4340_MASTER_ID && d.can_id==DM_LINK_4340_CAN_ID &&
                   d.ctrl_mode==1U && d.baud_code==4U;
    uint8_t requested=active && (mode==VT03_MODE_N || mode==VT03_MODE_S) && right_held;
    uint8_t fresh=d.feedback_count && now-d.feedback_tick<100U;
    uint8_t reason=LP_OK;
    if(!requested)reason=LP_NOT_REQUESTED;
    else if(!seen)reason=LP_CONFIG_MISSING;
    else if(!config)reason=LP_CONFIG_MISMATCH;
    else if(fresh && d.status>1U)reason=LP_DRIVER_FAULT;
    if(!requested || reason!=LP_OK){phase=LP_IDLE;tx_deferred=0U;}
    if(requested && !last_requested)phase=LP_IDLE;
    if(requested && reason==LP_OK) {
        if(phase==LP_IDLE || phase==LP_STOPPED) {
            /* Clear any previous MIT command while disabled, BEFORE FC. */
            if(LiftProbeSend(LP_ZERO,0))phase=LP_ZEROED;
            else reason=LP_TX_FAILED;
        } else if(phase==LP_ZEROED) {
            if(LiftProbeSend(LP_FC,0)) {
                first_fc=last_fc=now;baseline=d.feedback_count;phase=LP_WAIT_ENABLE;
            } else reason=LP_TX_FAILED;
        } else if(phase==LP_WAIT_ENABLE) {
            if(fresh && d.status==1U && d.feedback_count!=baseline &&
               (int32_t)(d.feedback_tick-first_fc)>0) {
                phase=LP_ENABLED;++lift_probe_debug.enable_confirmed;
            } else if(now-last_fc>=100U) {
                if(LiftProbeSend(LP_FC,0))last_fc=now;else reason=LP_TX_FAILED;
            }
        }
        if(phase==LP_ENABLED) {
            if(!fresh || d.status!=1U){reason=LP_FEEDBACK_LOST;phase=LP_STOPPED;}
            else if(now-last_zero>=4U) {
                if(!LiftProbeSend(LP_TORQUE,0)){
                    if(++tx_deferred>=MOTOR_TX_MAX_DEFERRED_CYCLES){reason=LP_TX_FAILED;phase=LP_STOPPED;}
                }else tx_deferred=0U;
                last_zero=now;
            }
        }
    }
    /* At rest, FD also solicits normal status feedback according to manual p12.
       Never use undocumented CC queries, write/clear/zero/store commands. */
    if(!requested || reason!=LP_OK) {
        lift_probe_debug.requested_torque=0.0f;
        if((!requested && last_requested) || phase==LP_STOPPED || now-last_fd>=20U)
            {LiftProbeSend(LP_FD,0);last_fd=now;}
    }
    /* One configuration/diagnostic read per 50ms, low bus load, independent of
       remote mode. The first seven reads establish mode/ID/quantization. */
    if(now-last_query>=50U) {
        if(LiftProbeSend(LP_QUERY,query_index))query_index=(query_index+1U)%LIFT_PROBE_REGISTER_COUNT;
        last_query=now;
    }
    lift_probe_debug.magic=0x4C500024U;lift_probe_debug.tick=now;
    lift_probe_debug.config_ready=config;lift_probe_debug.requested=requested;
    lift_probe_debug.phase=phase;lift_probe_debug.wait_reason=reason;last_requested=requested;
}

void LiftProbeLog(void)
{
    static uint32_t last;static char text[384];
    uint32_t now=HAL_GetTick();if(now-last<500U || huart1.gState!=HAL_UART_STATE_READY)return;
    uint32_t irq=__get_PRIMASK();__disable_irq();LiftProbeDebug d=lift_probe_debug;__set_PRIMASK(irq);
    int n=snprintf(text,sizeof(text),"[LIFT_4340_V24] t=%lu req=%lu phase=%lu wait=%lu cfg=%lu/%lx id=%lx/%lx mode=%lu baud=%lu fb=%lu age=%lu status=%lx p=%ld v=%ld T=%ld ranges=%ld/%ld/%ld V=%ld pm=%ld xo=%ld fc=%lu confirm=%lu fd=%lu zero=%lu read=%lu tx=%lu/%lu\r\n",
       (unsigned long)d.tick,(unsigned long)d.requested,(unsigned long)d.phase,(unsigned long)d.wait_reason,
       (unsigned long)d.config_ready,(unsigned long)d.config_seen,(unsigned long)d.can_id,(unsigned long)d.master_id,
       (unsigned long)d.ctrl_mode,(unsigned long)d.baud_code,(unsigned long)d.feedback_count,
       (unsigned long)(d.tick-d.feedback_tick),(unsigned long)d.status,(long)(d.position*1000),
       (long)(d.velocity*1000),(long)(d.torque*1000),(long)(d.pmax*1000),(long)(d.vmax*1000),
       (long)(d.tmax*1000),(long)(d.vbus*1000),(long)(d.p_m*1000),(long)(d.xout*1000),
       (unsigned long)d.enable_tx_ok,(unsigned long)d.enable_confirmed,(unsigned long)d.disable_tx_ok,
       (unsigned long)d.zero_tx_ok,(unsigned long)d.query_tx_ok,(unsigned long)d.tx_ok,(unsigned long)d.tx_fail);
    if(n>0 && (unsigned)n<sizeof(text) && HAL_UART_Transmit_DMA(&huart1,(uint8_t*)text,(uint16_t)n)==HAL_OK)last=now;
}
#endif
#endif
