/*
          _____                    _____                    _____                    _____                    _____                    _____                    _____          
         /\    \                  /\    \                  /\    \                  /\    \                  /\    \                  /\    \                  /\    \         
        /::\    \                /::\____\                /::\    \                /::\    \                /::\    \                /::\    \                /::\    \        
       /::::\    \              /:::/    /               /::::\    \              /::::\    \              /::::\    \               \:::\    \              /::::\    \       
      /::::::\    \            /:::/    /               /::::::\    \            /::::::\    \            /::::::\    \               \:::\    \            /::::::\    \      
     /:::/\:::\    \          /:::/    /               /:::/\:::\    \          /:::/\:::\    \          /:::/\:::\    \               \:::\    \          /:::/\:::\    \     
    /:::/  \:::\    \        /:::/____/               /:::/__\:::\    \        /:::/__\:::\    \        /:::/__\:::\    \               \:::\    \        /:::/__\:::\    \    
   /:::/    \:::\    \      /::::\    \              /::::\   \:::\    \       \:::\   \:::\    \       \:::\   \:::\    \              /::::\    \       \:::\   \:::\    \   
  /:::/    / \:::\    \    /::::::\    \   _____    /::::::\   \:::\    \    ___\:::\   \:::\    \    ___\:::\   \:::\    \    ____    /::::::\    \    ___\:::\   \:::\    \  
 /:::/    /   \:::\    \  /:::/\:::\    \ /\    \  /:::/\:::\   \:::\    \  /\   \:::\   \:::\    \  /\   \:::\   \:::\    \  /\   \  /:::/\:::\    \  /\   \:::\   \:::\    \ 
/:::/____/     \:::\____\/:::/  \:::\    /::\____\/:::/  \:::\   \:::\____\/::\   \:::\   \:::\____\/::\   \:::\   \:::\____\/::\   \/:::/  \:::\____\/::\   \:::\   \:::\____\
\:::\    \      \::/    /\::/    \:::\  /:::/    /\::/    \:::\  /:::/    /\:::\   \:::\   \::/    /\:::\   \:::\   \::/    /\:::\  /:::/    \::/    /\:::\   \:::\   \::/    /
 \:::\    \      \/____/  \/____/ \:::\/:::/    /  \/____/ \:::\/:::/    /  \:::\   \:::\   \/____/  \:::\   \:::\   \/____/  \:::\/:::/    / \/____/  \:::\   \:::\   \/____/ 
  \:::\    \                       \::::::/    /            \::::::/    /    \:::\   \:::\    \       \:::\   \:::\    \       \::::::/    /            \:::\   \:::\    \     
   \:::\    \                       \::::/    /              \::::/    /      \:::\   \:::\____\       \:::\   \:::\____\       \::::/____/              \:::\   \:::\____\    
    \:::\    \                      /:::/    /               /:::/    /        \:::\  /:::/    /        \:::\  /:::/    /        \:::\    \               \:::\  /:::/    /    
     \:::\    \                    /:::/    /               /:::/    /          \:::\/:::/    /          \:::\/:::/    /          \:::\    \               \:::\/:::/    /     
      \:::\    \                  /:::/    /               /:::/    /            \::::::/    /            \::::::/    /            \:::\    \               \::::::/    /      
       \:::\____\                /:::/    /               /:::/    /              \::::/    /              \::::/    /              \:::\____\               \::::/    /       
        \::/    /                \::/    /                \::/    /                \::/    /                \::/    /                \::/    /                \::/    /        
         \/____/                  \/____/                  \/____/                  \/____/                  \/____/                  \/____/                  \/____/         
                                                                                                                                                                               
*/
#include "CHASSIS_TASK.h"
#include "cmsis_os.h"
#include "bsp_can.h"
#include "CAN_receive.h"
#include "struct_typedef.h"
#include "pid.h"
#include "remote_control.h"
#include "INS_task.h"
#include "math.h"
#include "judge_analysis_app.h"
#include "pid_cal.h"
#include "ramp.h"
#include "COMMON_TASK.h"
#include "math.h"
#include "arm_math.h"
#include "lpf.h"
#include "steer_improvement.h"
#define R 0.12
#define R_travel 0.55
Chassis_Info_Typedef Chassis_Info;
 fp32 vx_set,vy_set,vw_set,vx_s,vy_s;
 fp32 thate,thate1;
 fp32 s[4]; 
 fp32 angle_follow;
 fp32 speed_turn;
 fp32 speed_gory;
 fp32 wheel_speed,gyro_speed,safe=0;
 int  key_g_long_state = 0,g_flag=0,mode_c=0;
 double changespeed;
 extern uint8_t GYRO;
extern RC_ctrl_t rc_ctrl;
extern uint8_t mode_rc;
extern INS_Struct_t INS_date;
uint16_t pwr_t;
extern 	PidTypeDef M3508_speedPID[2];
extern 	PidTypeDef M6020_speedPID[2];
extern 	PidTypeDef M6020_anglePID[2];
PidTypeDef Pid_Vw_A;
PidTypeDef Pid_Vw_V;
PidTypeDef Pid_Spin_V;	
LowPassFilter1p_Info_TypeDef LPF_Current[2][2];

 void CHASSIS_TASK(void const * argument)
 {	
	 
	  Chassis_Init();
	 while(1)
	 {
     Chassis_Taget_Update();
	  
	   osDelay(1);
	 }
 }

 void Chassis_Init()
 { 
	 
	 Chassis_Info.Tune.zero[0] = -188.39;
	 Chassis_Info.Tune.zero[1] = 90.0f;
	 Chassis_Info.Tune.Adjust_Angle[LEFT]  = 0;
   Chassis_Info.Tune.Adjust_Angle[RIGHT] = 0;
	 Chassis_Info.TextAngle = 40000;//机械零点	 
	 M3508_Travel_init();
	 M6020_Steer_init();	 
	 
 }
 void Chassis_Taget_Update()
 { 
//	 Chassis_Info.Raw.Vx = f_Ramp_Calc(Chassis_Info.Raw.Vx, Comm_Info.Vx * 10, 15);
//   Chassis_Info.Raw.Vy = f_Ramp_Calc(Chassis_Info.Raw.Vy, Comm_Info.Vy * 10, 15);
	if(rc_ctrl.rc.s[0]==3&&rc_ctrl.rc.s[1]==2) 
	{  rc_deadband_limit(rc_ctrl .rc .ch[0], Chassis_Info.Raw.Vx , 25);
     rc_deadband_limit(rc_ctrl .rc .ch[1], Chassis_Info.Raw.Vy , 25);
//		 Chassis_Info.Raw.Vx = f_Ramp_Calc(Chassis_Info.Raw.Vx, rc_ctrl.rc.ch[0] * 10, 15);
//     Chassis_Info.Raw.Vy = f_Ramp_Calc(Chassis_Info.Raw.Vy, rc_ctrl.rc.ch[1] * 10, 15);
	}
	else { Chassis_Info.Raw.Vx=0; Chassis_Info.Raw.Vy=0;}
//	 Chassis_Info.MidAngle =  (MG4010.encoder-Chassis_Info.TextAngle)*0.005493247882810;
		 Chassis_Info.MidAngle = 0 ;
	  if (Chassis_Info.MidAngle > 180)
        Chassis_Info.MidAngle -= 360;
    if (Chassis_Info.MidAngle < -180)
        Chassis_Info.MidAngle += 360;
  Chassis_Info.Transform.COS = arm_cos_f32((Chassis_Info.MidAngle * DegreesToRadians));
  Chassis_Info.Transform.SIN = arm_sin_f32((Chassis_Info.MidAngle * DegreesToRadians));
	Chassis_Info.Target.Vx = (Chassis_Info.Raw.Vy * Chassis_Info.Transform.SIN + Chassis_Info.Raw.Vx * Chassis_Info.Transform.COS);
  Chassis_Info.Target.Vy = (Chassis_Info.Raw.Vy * Chassis_Info.Transform.COS - Chassis_Info.Raw.Vx * Chassis_Info.Transform.SIN);//旋转矩阵，将云台坐标系映射至底盘坐标系
    
		
	  switch (Comm_Info.Chassis_Mode)
    {
			 case Chassis_Follow:
        if (Chassis_Info.MidAngle > 90)
            Chassis_Info.MidAngle -= 180;
        if (Chassis_Info.MidAngle < -90)
            Chassis_Info.MidAngle += 180;
        Chassis_Info.Target.Gimbal_Angle = f_Ramp_Calc(Chassis_Info.Target.Gimbal_Angle, Chassis_Info.MidAngle, 15);
        PID_calc(&Pid_Vw_A, Chassis_Info.Target.Gimbal_Angle,0);
        PID_calc(&Pid_Vw_V, MG4010.speed_rpm,Pid_Vw_A.out);
        if (fabs(Pid_Vw_V.out) >= 10.f)
            Chassis_Info.Target.Vw = Pid_Vw_V.out;
        else
            Chassis_Info.Target.Vw = Pid_Vw_V.out * 0.01;
        break;
	      case Chassis_Spin:
//        if (Comm_Info.LastChassis_Mode != Comm_Info.Chassis_Mode)
//            Chassis_Info.Mode_Grab++;
//        int k = -1;
//        k = powf(k, Chassis_Info.Mode_Grab);
//反小陀螺
        Chassis_Info.Target.Vw =  -PID_calc(&Pid_Spin_V, (*(INS_date.yaw_gyro_spd)),750.f + 20 * JudgementData.robot_status_t.robot_level);
        break;
	         default:
        Chassis_Info.Target.Vw = 0;
        Chassis_Info.Target.Vx = 0;
        Chassis_Info.Target.Vy = 0;
        Chassis_Info.Raw.Vw = 0;
        Chassis_Info.Raw.Vx = 0;
        Chassis_Info.Raw.Vy = 0;
        break;
    }
		   Chassis_Info.Target.Angle[LEFT]  = atan2f(Chassis_Info.Target.Vy + Chassis_Info.Target.Vw * R ,
                                                 Chassis_Info.Target.Vx) * RadiansToDegrees;
		   Chassis_Info.Target.Angle[RIGHT] = atan2f(Chassis_Info.Target.Vy - Chassis_Info.Target.Vw * R,
                                                 Chassis_Info.Target.Vx) * RadiansToDegrees;		  
 
     for (int i = 0; i < 2; i++)
    {
      Chassis_Info.Abs.Input[i] = Chassis_Info.Target.Angle[i];
      if (Chassis_Info.Target.Vx || Chassis_Info.Target.Vy)
          Chassis_Info.Abs.Measure[i] = -motor_chassis_6020[i].ang_6020 - Chassis_Info.Tune.zero[i] ;
      else
          Chassis_Info.Abs.Measure[i] = -motor_chassis_6020[i].ang_6020 - Chassis_Info.Tune.zero[i]-90 ;
    }
     for (int i = 0; i < 2; i++)
    {
      if (Chassis_Info.Abs.Input[i] > 180.f)
          Chassis_Info.Abs.Input[i] -= 360.f;
      else if (Chassis_Info.Abs.Input[i] < -180.f)
          Chassis_Info.Abs.Input[i] += 360.f;
    }
		 for (int i = 0; i < 2; i++)
    {
        if (Chassis_Info.Abs.Measure[i] > 180.f)
            Chassis_Info.Abs.Measure[i] -= 360.f;
        else if (Chassis_Info.Abs.Measure[i] < -180.f)
            Chassis_Info.Abs.Measure[i] += 360.f;
        Chassis_Info.Target.Error[i] = Chassis_Info.Abs.Input[i] - Chassis_Info.Abs.Measure[i];
    }
		  for (int i = 0; i < 2; i++)
    {
        Chassis_Info.Abs.Error[i] = Chassis_Info.Abs.Input[i] - Chassis_Info.Abs.Measure[i];

        if (Chassis_Info.Abs.Error[i] > 180.f)
            Chassis_Info.Abs.Error[i] -= 360;
        else if (Chassis_Info.Abs.Error[i] < -180.f)
            Chassis_Info.Abs.Error[i] += 360;
    }
if (1)
{
    for (int i = 0; i < 2; i++)
    {  
        if (Chassis_Info.Target.Vx || Chassis_Info.Target.Vy)
        { 
            // 计算目标轮速（带防打舵衰减）
            fp32 target_wheel_rpm_left = 5.0f * (-sqrtf(powf(Chassis_Info.Target.Vx, 2.f) + 
                                                      powf(Chassis_Info.Target.Vy + Chassis_Info.Target.Vw * 0.3, 2.f)));
            fp32 target_wheel_rpm_right = 5.0f * (-sqrtf(powf(Chassis_Info.Target.Vx, 2.f) + 
                                                       powf(Chassis_Info.Target.Vy - Chassis_Info.Target.Vw * 0.3, 2.f)));
            if (fabsf(Chassis_Info.Abs.Error[i]) < 90.f) {
                // 情况一：误差小于90°，正常转向
                PID_calc(&M6020_anglePID[i], Chassis_Info.Abs.Error[i], 0);
                PID_calc(&M6020_speedPID[i], motor_chassis_6020[i].speed_rpm, M6020_anglePID[i].out);
                PID_calc(&M3508_speedPID[i], motor_chassis_3508[i].speed_rpm, Chassis_Info.Target.Wheelrpm[i]);
            } 
                       if (fabsf(Chassis_Info.Abs.Error[i]) < 90.f) {
                // 情况一：误差小于90°，正常转向
                PID_calc(&M6020_anglePID[i], Chassis_Info.Abs.Error[i], 0);
                PID_calc(&M6020_speedPID[i], motor_chassis_6020[i].speed_rpm, M6020_anglePID[i].out);
                PID_calc(&M3508_speedPID[i], motor_chassis_3508[i].speed_rpm, Chassis_Info.Target.Wheelrpm[i]);
            } else if (fabsf(Chassis_Info.Abs.Error[i]) >= 90.f) {
                // 情况二：误差大于等于90°，就近转向
                if (Chassis_Info.Target.Angle[i] >= 0) {
                    PID_calc(&M6020_anglePID[i], Chassis_Info.Target.Error[i] - 180, 0);
                    PID_calc(&M6020_speedPID[i], motor_chassis_6020[i].speed_rpm, M6020_anglePID[i].out);
                    PID_calc(&M3508_speedPID[i], motor_chassis_3508[i].speed_rpm, -Chassis_Info.Target.Wheelrpm[i]);
                } else {
                    PID_calc(&M6020_anglePID[i], Chassis_Info.Target.Error[i] + 180, 0);
                    PID_calc(&M6020_speedPID[i], motor_chassis_6020[i].speed_rpm, M6020_anglePID[i].out);
                    PID_calc(&M3508_speedPID[i], motor_chassis_3508[i].speed_rpm, -Chassis_Info.Target.Wheelrpm[i]);
                }
            }
           if (fabsf(Chassis_Info.Abs.Error[i])) {
                // 情况二：误差大于等于90°，就近转向+防打舵处理
                if (Chassis_Info.Target.Angle[i] >= 0) {
                    fp32 adjusted_error    =   Chassis_Info.Target.Error[i] - 180;
                    target_wheel_rpm_left  =   AntiSteer_SpeedAttenuation(adjusted_error, -target_wheel_rpm_left);
                    target_wheel_rpm_right =   AntiSteer_SpeedAttenuation(adjusted_error, -target_wheel_rpm_right);
                } else {
                    fp32 adjusted_error = Chassis_Info.Target.Error[i] + 180;
                    target_wheel_rpm_left =  AntiSteer_SpeedAttenuation(adjusted_error, -target_wheel_rpm_left);
                    target_wheel_rpm_right = AntiSteer_SpeedAttenuation(adjusted_error, -target_wheel_rpm_right);
                }
            } else {
                // 情况一：误差小于90°，正常转向+防打舵处理
                target_wheel_rpm_left =  AntiSteer_SpeedAttenuation(Chassis_Info.Abs.Error[i], target_wheel_rpm_left);
                target_wheel_rpm_right = AntiSteer_SpeedAttenuation(Chassis_Info.Abs.Error[i], target_wheel_rpm_right);
            }
            
            // 更新目标转速
            Chassis_Info.Target.Wheelrpm[0] = target_wheel_rpm_left;
            Chassis_Info.Target.Wheelrpm[1] = target_wheel_rpm_right;
            
        }
        else
        {
            // 无速度输入时，保持位置
            PID_calc(&M6020_anglePID[i], Chassis_Info.Abs.Error[i], 0);  
            PID_calc(&M6020_speedPID[i], motor_chassis_6020[i].speed_rpm, M6020_anglePID[i].out); 
            PID_calc(&M3508_speedPID[i], motor_chassis_3508[i].speed_rpm, 0);
            Chassis_Info.Target.Wheelrpm[0] = 0;
            Chassis_Info.Target.Wheelrpm[1] = 0;
        }
    }
    
    // CAN发送（保持不变）
    if(rc_ctrl.rc.s[0]==3&&rc_ctrl.rc.s[1]==2) 
    {
        CAN_cmd_chassis_steer (M6020_speedPID[0].out, M6020_speedPID[1].out);
        CAN_cmd_chassis_travel(M3508_speedPID[0].out, M3508_speedPID[1].out);
    }
    else
    {
        CAN_cmd_chassis_steer (0, 0);
        CAN_cmd_chassis_travel(0, 0);
    }
}

}
 

 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
 
