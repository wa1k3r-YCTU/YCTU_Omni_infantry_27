#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

/* Reverse all four wheel motor coordinates relative to the original mapping.
   Keep raw encoder RPM and current signs unchanged for negative feedback. */
#define CHASSIS_WHEEL_MOTOR_DIRECTION (-1.0f)


#include "struct_typedef.h"
#include "pid.h"

#define DegreesToRadians 0.01745329251f
#define RadiansToDegrees 57.295779513f


#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }

typedef enum
{
  LEFT,
	RIGHT,
} CHASSISMOTOR_ENUM;		
//底盘跟随模式参数
#define WHEEL_FOLLOW_KP 0.3f
#define WHEEL_FOLLOW_KI 0.0f
#define WHEEL_FOLLOW_KD 0.0f
#define WHEEL_FOLLOW_MAX_OUT 3000.0f
#define WHEEL_FOLLOW_MAX_IOUT 0.0f

#define WHEEL_FOLLOW1_KP 0.3f
#define WHEEL_FOLLOW1_KI 0.0f
#define WHEEL_FOLLOW1_KD 0.0f
#define WHEEL_FOLLOW1_MAX_OUT 3000.0f
#define WHEEL_FOLLOW1_MAX_IOUT 0.0f

#define WH_LEVEL1		2500.f
#define WH_LEVEL2		2700.f
#define WH_LEVEL3		2900.f
#define WH_LEVEL4		3100.f
#define WH_LEVEL5		3300.f
#define WH_LEVEL6		3500.f
#define WH_LEVEL7		3700.f
#define WH_LEVEL8		3900.f
#define WH_LEVEL9		4200.f
#define WH_LEVEL10	    4500.f

#define TURN_LEVEL1		2500.f
#define TURN_LEVEL2		2600.f
#define TURN_LEVEL3		2800.f
#define TURN_LEVEL4		3000.f
#define TURN_LEVEL5		3200.f
#define TURN_LEVEL6		3300.f
#define TURN_LEVEL7		3400.f
#define TURN_LEVEL8		3500.f
#define TURN_LEVEL9		3600.f
#define TURN_LEVEL10	3800.f
#define CHASSIS_RC_DEADLINE 10


typedef struct
{
    float theta;
    float Power_Max;
    float MidAngle;
	  float Last_MidAngle;
    int TextAngle;
	  int Mode_Grab;
	  uint8_t  Last_Mode;
    struct
    {
        float Vx;
        float Vy;
        float Vw;
		    float Angle[4];
    } Raw;
    struct
    {
        float Vx;
        float Vy;
        float Vw;
			  float Vw_spin;
		   	float Vw_follow;
        float Wheelrpm[4];
        float Angle[2];
        float Error[2];
        float Gimbal_Angle;
	      float Spin_V;
    } Target;
    struct
    {
        float Measure[4];
        float Input[4];
        float Error[4];
    } Abs;

    struct
    {
        int16_t Wheelrpm[4];
        int16_t Angle[4];
    } Output;

    struct
    {
        uint8_t Grab[4];
        uint8_t Last_State[4];
        uint8_t State[4];
        float Angle[2];
        float Adjust_Angle[2];
        float Record1[4];
        float Record2[4];
        float zero[2];
    } Tune;
    struct
    {
        float COS;
        float SIN;
    } Transform;
    struct
    {
        float Cos[2];
        float Sin[2];
        float K_angle[4];
	    float Force;
    } Slope;
    struct
    {
        float Last_Target[4];
        float Err[4];
        float Output[4];
        float Resistance[4];
    } Forward;
} Chassis_Info_Typedef;



void Chassis_Init(void);
void Chassis_Taget_Update(void);
void Chassis_Cmd(void);




















void TURN_ON(fp32);
extern void chassis_power_control();
extern void CHASSIS_TASK(void const * argument);

#endif

