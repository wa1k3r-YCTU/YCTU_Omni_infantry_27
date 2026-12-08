#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "pid.h"
#include "CAN_receive.h"
#include "INS_task.h"

//***************pid参数定义*************//
//摩擦轮参数
#define SHOOT_KP FRICTION_SPEED_KP
#define SHOOT_KI 0.0f
#define SHOOT_KD 0.0f
#define SHOOT_MAX_OUT FRICTION_CURRENT_LIMIT
#define SHOOT_MAX_IOUT 10000.0f
//yaw4010角度环参数
#define YAW_DM_ANGLE_KP              (YAW_WORLD_ANGLE_KP*0.01745329251994f)
#define YAW_DM_ANGLE_KI              0.0f
#define YAW_DM_ANGLE_KD              0.0f
#define YAW_DM_ANGLE_MAX_RATE_RAD_S  (CAN_YAW_RATE_MAX_MRAD_S * 0.001f)
#define YAW_DM_ANGLE_MAX_IOUT        0.1f
/* Manual Yaw rate is centralized in control_config.h. */
//4310p_pitch速度环参数
//4310p_pitch角度环参数

//***********************************//

//***************pid结构体定义*************//
 //pid gimbal
	
	PidTypeDef yawDM4310AnglePID;

extern 	PidTypeDef M3508_speedPID[2];
//***********************************//
extern INS_Struct_t INS_date;
void GIMBAL_INIT(void);
void GIMBAL_ZEFR_PID(void);//云台无力
void SHOOT_ZEFR_PID(void);//射击无力
void GIMBAL_ANG_PID(void);//云台 YAW ang控制（陀螺仪）
extern FrictionDebug friction_debug;
void FrictionService(void);
void SHOOT_NORM_PID(void);//射击启动
#endif

