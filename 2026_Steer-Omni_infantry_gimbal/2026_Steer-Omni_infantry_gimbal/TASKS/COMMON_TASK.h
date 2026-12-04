#ifndef COMMON_TASK_H
#define COMMON_TASK_H

#include "stdbool.h"
#include "stdint.h"


typedef enum
{
  MODE_ZERO_FORCE = 0, 
  MODE_RC_CONTROL,     //Ò£¿ØÆ÷»òPC¿ØÖÆ
	MODE_RC_FOLLOW,
	MODE_RC_KEY,
	MODE_RC_LOCK,
	MODE_RC_SMALL_GRYO,
	MODE_RC_SHAKE,
	MODE_RC_GIMBAL,
} MODE_RC;
typedef enum
{
  Chassis_Follow,
  Chassis_Spin,
  Chassis_Tune,
  Chassis_OFF,
  Chassis_Mode_Num
} Chassis_Mode_Enum;

typedef enum
{
SmallFu,
BigFu,
}Dafu_Mode_Enum;

typedef struct
{
	Chassis_Mode_Enum Chassis_Mode;
	Chassis_Mode_Enum LastChassis_Mode;
	bool Small_Buff_Flag;
	bool Big_Buff_Flag;
	uint8_t Gimbal_Mode;
	bool Dafu_Mode;
	bool Aim_Mode;
	int16_t Vx;
	int16_t Vy;
	bool Chassis_Lost;
	bool Gimbal_Lost;
	union
	{
		float Speed;
		int8_t initial_speed[4];
	} Shoot;
	
} Comm_Typedef_Info;




extern Comm_Typedef_Info Comm_Info;
#endif