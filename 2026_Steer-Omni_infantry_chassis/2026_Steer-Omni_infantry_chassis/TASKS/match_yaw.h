#ifndef MATCH_YAW_H
#define MATCH_YAW_H
#include "../../../control_config.h"
#include <math.h>
#include <stdint.h>
typedef struct {
 uint32_t tick,folded,world_valid;
 float requested_world,world_command,world_rate,body_rate,relative_target,rate_residual,fold_error,torque_limit;
} YawStabilityDebug;
static inline float MatchYawWrap(float x)
{return atan2f(sinf(x),cosf(x));}
static inline float MatchYawHomeRate(float relative)
{
 float error=MatchYawWrap(relative);
 /* 进入允许方位范围就减速保持，不继续追求严格零误差。 */
 if(fabsf(error)<=MATCH_YAW_HOME_TOL)return 0.0f;
 return fminf(MATCH_YAW_HOME_SPEED,fmaxf(-MATCH_YAW_HOME_SPEED,-MATCH_YAW_HOME_KP*error));
}
static inline float MatchYawCompensate(float world_rate,float body_rate)
{return fminf(MATCH_YAW_MAX_RATE,fmaxf(-MATCH_YAW_MAX_RATE,world_rate-body_rate));}
/* 给反向补偿预留速度空间，让同/反陀螺方向的摇杆指令都以世界速度叠加。
 * 若底盘本身已超电机转速能力，只能尽力补偿，不能保证世界稳定。
 */
static inline float MatchYawWorldLimit(float body_rate)
{return fmaxf(0.0f,MATCH_YAW_MAX_RATE-fabsf(body_rate));}
#endif
