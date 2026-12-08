#include "pid_cal.h"
#include "../../../control_config.h"
#include "struct_typedef.h"
#include "pid.h"
#include "CAN_receive.h"
#include "ins_task.h"
#include "remote_control.h"
#include "judge_analysis_app.h"
#include "math.h"
#include "power_control.h"



PidTypeDef M3508_speedPID[4];
PidTypeDef M6020_speedPID[2];
PidTypeDef M6020_anglePID[2];
PidTypeDef M2006_speedPID;
PidTypeDef Pid_Vw_A;
PidTypeDef Pid_Vw_V;
extern PidTypeDef buffer_pid;
//***********底盘变量*****************//
static const fp32 M3508_speedPID_parameters[3]={CHASSIS_WHEEL_SPEED_KP,CHASSIS_WHEEL_SPEED_KI,CHASSIS_WHEEL_SPEED_KD};           //底盘轮电机速度p i d参数  
static const fp32 M6020_speedPID_parameters[3]=LEGACY_STEER_SPEED_PID; 
static const fp32 M6020_anglePID_parameters[3]=LEGACY_STEER_ANGLE_PID; 
static const fp32 Chassis_Follow_A_PID_parameters[3]=LEGACY_FOLLOW_ANGLE_PID; 
static const fp32 Chassis_Follow_V_PID_parameters[3]=LEGACY_FOLLOW_SPEED_PID; 
static const fp32 Chassis_Spin_V_PID_parameters[3]=LEGACY_SPIN_SPEED_PID;   
static const fp32 M2006_speedPID_parameters[3]={LOADER_SPEED_KP,LOADER_SPEED_KI,LOADER_SPEED_KD};              //底盘拨弹电机速度p i d参数 
extern fp32 BufferPID_parameters[3];
//*************************************//



	
//****************底盘MODE*******************//
void M3508_Travel_init(void)//pid初始化
{
	            
	       PID_init(&M3508_speedPID[0],0,M3508_speedPID_parameters,WHEEL_SPEED_MAX_OUT,WHEEL_SPEED_MAX_IOUT);           
	       PID_init(&M3508_speedPID[1],0,M3508_speedPID_parameters,WHEEL_SPEED_MAX_OUT,WHEEL_SPEED_MAX_IOUT);
           PID_init(&M3508_speedPID[2],0,M3508_speedPID_parameters,WHEEL_SPEED_MAX_OUT,WHEEL_SPEED_MAX_IOUT);
           PID_init(&M3508_speedPID[3],0,M3508_speedPID_parameters,WHEEL_SPEED_MAX_OUT,WHEEL_SPEED_MAX_IOUT);	            
	      
}
void M6020_Steer_init(void)//pid初始化
{
	            
	       PID_init(&M6020_speedPID[0],0,M6020_speedPID_parameters,16000,2000);           
	       PID_init(&M6020_speedPID[1],0,M6020_speedPID_parameters,16000,2000);	            
	       PID_init(&M6020_anglePID[0],0,M6020_anglePID_parameters,2000,1000);	   
	       PID_init(&M6020_anglePID[1],0,M6020_anglePID_parameters,2000,1000);
}
void M2006_Shoot_init(void)//pid初始化
{         
	       PID_init(&M2006_speedPID,0,M2006_speedPID_parameters,5000.0f,5000.0f);           
}
void Chassis_BufferPower_init(void)//pid初始化
{        
	       PID_init(&buffer_pid,0,BufferPID_parameters,60,0);                   
}
void Chassis_Follow_init(void)//pid初始化
{       
	       PID_init(&Pid_Vw_A,0,Chassis_Follow_A_PID_parameters,1000,200);           
	       PID_init(&Pid_Vw_V,0,Chassis_Follow_V_PID_parameters,5000,800);	            
}
 PidTypeDef Pid_Spin_V;	
void Chassis_Spin_init(void)//pid初始化
{       
	       PID_init(&Pid_Spin_V,0,Chassis_Spin_V_PID_parameters,16000,2000);                    
}
void CHASSIS_ZEFR_PID(void)//底盘无力
{               
				CAN_cmd_omni(0,0,0,0);
}








