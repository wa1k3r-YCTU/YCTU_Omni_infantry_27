#ifndef YAW_POSITION_FEEDBACK_H
#define YAW_POSITION_FEEDBACK_H

#include <math.h>
#include <stdint.h>
#include <string.h>

/* 普通16位POS按计数解回绕；启动/断线恢复只用0x50 p_m建立一次绝对基准。
 * 基准建立后使用普通高频反馈，不再强制寄存器每100ms回复，也不再持续查询。
 * 电机重新上电、C板单独重启或普通反馈中断后，重新读取p_m建立基准。
 * 0x51是另一只输出轴编码器的坐标，本次不混用，也不写零点/电机参数。
 */
#define YAW_POSITION_QUERY_MS 8U
#define YAW_POSITION_REPLY_MS 40U
#define YAW_POSITION_TIMEOUT_MS 100U
#define YAW_POSITION_REGISTER 0x50U

typedef struct {
    uint32_t tick, request_tick, query_count, reply_count;
    uint32_t rejected_count, tx_fail_count, reset_count;
    float full_rad, single_rad;
    uint8_t valid, pending, queried;
    uint8_t raw_seen;
    uint16_t last_raw;
    uint32_t raw_tick;
    double phase_rad; /* 有界双精度相位，避免逐帧float相加造成长期误差。 */
} YawPositionFeedback;

static inline void YawPositionInvalidate(volatile YawPositionFeedback *p)
{
    p->valid=0U;
    p->pending=0U;
    p->raw_seen=0U;
    ++p->reset_count;
}

static inline uint8_t YawPositionFresh(const volatile YawPositionFeedback *p, uint32_t now)
{
    return p->valid && p->raw_seen && (uint32_t)(now-p->raw_tick)<YAW_POSITION_TIMEOUT_MS;
}

/* uint16报文字段的回绕周期是65536个计数；不要当作机械2π，也不要猜25rad。
 * 每计数仍按协议25/65535 rad换算。正常帧间转角须小于半个报文量程；
 * 本车速度限制及100ms失联判据满足这一条件，超时则重新读取精确位置。
 */
static inline void YawPositionObserve(volatile YawPositionFeedback *p,
    uint32_t now, uint16_t raw)
{
    if(p->raw_seen && (uint32_t)(now-p->raw_tick)>=YAW_POSITION_TIMEOUT_MS)
        YawPositionInvalidate(p);
    if(p->raw_seen && p->valid){
        int32_t delta=(int32_t)raw-(int32_t)p->last_raw;
        if(delta>32767)delta-=65536;
        else if(delta< -32768)delta+=65536;
        double phase=p->phase_rad+(double)delta*(25.0/65535.0);
        while(phase>3.14159265358979323846)phase-=6.28318530717958647692;
        while(phase< -3.14159265358979323846)phase+=6.28318530717958647692;
        p->phase_rad=phase;p->single_rad=(float)phase;p->tick=now;
    }
    p->last_raw=raw;p->raw_tick=now;p->raw_seen=1U;
}

static inline uint8_t YawPositionQueryDue(const volatile YawPositionFeedback *p, uint32_t now)
{
    if(YawPositionFresh(p,now))return 0U;
    if(p->pending && (uint32_t)(now-p->request_tick)<YAW_POSITION_REPLY_MS)return 0U;
    return !p->queried || (uint32_t)(now-p->request_tick)>=YAW_POSITION_QUERY_MS;
}

/* 必须先登记请求、再发送，且两步处于同一临界区，避免立即回复时被误丢。 */
static inline void YawPositionBeginQuery(volatile YawPositionFeedback *p, uint32_t now)
{
    p->request_tick=now;p->pending=1U;p->queried=1U;++p->query_count;
}

static inline void YawPositionTxFailed(volatile YawPositionFeedback *p)
{
    p->pending=0U;++p->tx_fail_count;
}

/* 返回1表示寄存器报文，含拒收报文；不可再当作MIT状态帧解析。
 * 参数帧D0=电机ID，不是ERR|ID；混解会把电机误判成失能。
 */
static inline uint8_t YawPositionReceive(volatile YawPositionFeedback *p,
    uint32_t now, uint16_t motor_id, const uint8_t d[8])
{
    if(d[0]!=(uint8_t)motor_id || d[1]!=(uint8_t)(motor_id>>8) ||
       (d[2]!=0x33U && d[2]!=0x55U && d[2]!=0xAAU))return 0U;
    if(d[2]!=0x33U || d[3]!=YAW_POSITION_REGISTER || !p->pending ||
       (uint32_t)(now-p->request_tick)>=YAW_POSITION_REPLY_MS){
        ++p->rejected_count;return 1U;
    }
    p->pending=0U;
    uint32_t bits=(uint32_t)d[4]|((uint32_t)d[5]<<8)|((uint32_t)d[6]<<16)|((uint32_t)d[7]<<24);
    float full;memcpy(&full,&bits,sizeof(full));
    if(!isfinite(full)){p->valid=0U;++p->rejected_count;return 1U;}
    p->full_rad=full;
    p->single_rad=atan2f(sinf(full),cosf(full));
    p->phase_rad=(double)p->single_rad;
    p->tick=now;p->valid=1U;++p->reply_count;
    return 1U;
}

#endif
