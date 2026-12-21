#include "GIMBAL_TASK.h"
#include "reference_control.h"
#include "yaw_world_control.h"
#include "cmsis_os.h"
#include "bsp_can.h"
#include "CAN_receive.h"
#include "struct_typedef.h"
#include "pid.h"
#include "smc.h"
#include "remote_control.h"
#include "INS_task.h"
#include "usart.h"
#include "math.h"
#include "stdio.h"
#include "user_lib.h"
#include "pid_cal.h"
#define PITCH_MANUAL_IMPLEMENTATION
#include "pitch_manual_control.h"
#define LIFT_PROBE_IMPLEMENTATION
#include "lift_probe.h"
#define LIFT_RECOVERY_IMPLEMENTATION
#include "lift_recovery.h"
#include <stdlib.h>   
static RC_ctrl_t task_rc;

PidTypeDef M3508_speedPID[2];
static PidTypeDef friction_current_pid[2];
FrictionDebug friction_debug;
extern  DJI_MotorFeedbackTypeDef motor_shoot_3508[2];
extern Chassis_dataTypeDef Chassis_data_rx;
//***********云台变量*****************//
extern Gimbal_controlTypeDef Gimbal_controltx;
int16_t set_i=0;
int32_t set_sp=0;
extern fp32  yawset,pitchset,angleset;
static const fp32 gimbal_yawDM4310Angle_PID_parameters[3] = {YAW_DM_ANGLE_KP, YAW_DM_ANGLE_KI, YAW_DM_ANGLE_KD};
//***********************************//

//***********枪口变量*****************//
//***********************************//



float angleset=360;
static float yaw_rate_target;
static float yaw_stick_feedforward;
YawWorldControl yaw_world_control;

fp32 Last_angle=360;//开机启动last要和now一样
//****************底盘MODE*******************//
void GIMBAL_INIT(void)//pid初始化
{	       
         osDelay(1000);
         angleset = INS_date.ol_Angle[0];
	       Last_angle= INS_date.ol_Angle[0];
	       INS_date.yaw_gyro_spd   = (fp32*)get_gyro_data_point() + 2;  //  yaw   对应 Z 轴
         INS_date.pitch_gyro_spd = (fp32*)get_gyro_data_point() + 1;  //  pitch 对应 Y 轴
           PID_init(&yawDM4310AnglePID, 0, gimbal_yawDM4310Angle_PID_parameters,
                    YAW_DM_ANGLE_MAX_RATE_RAD_S, YAW_DM_ANGLE_MAX_IOUT);	            
 
}

void GIMBAL_ZEFR_PID(void)
{
    yaw_rate_target = 0.0f;
    yaw_stick_feedforward = 0.0f;
}
void SHOOT_ZEFR_PID(void)
{
    for(unsigned i=0;i<2U;++i){PID_clear(&M3508_speedPID[i]);PID_clear(&friction_current_pid[i]);}
    friction_debug.ready=friction_debug.ready_pending=0U;
    CAN_cmd_gimbal_shoot(0,0);
}

void FrictionService(void)
{
    static uint8_t initialized;
    static uint32_t status_tick;
    static uint16_t last_token;
    static FrictionBoostControl boost[2];
    CAN_FrictionFeedback feedback;
    uint32_t now=HAL_GetTick(),age;
    uint16_t token;uint8_t mode;
    uint8_t enabled=CAN_get_friction_command(&token,&mode,&age);
    if(!initialized) {
        static const fp32 speed_parameters[3]={FRICTION_SPEED_KP,0.0f,0.0f};
        static const fp32 current_parameters[3]={FRICTION_CURRENT_KP,0.0f,0.0f};
        for(unsigned i=0;i<2U;++i) {
            PID_init(&M3508_speedPID[i],0,speed_parameters,FRICTION_CURRENT_LIMIT,10000.0f);
            PID_init(&friction_current_pid[i],0,current_parameters,FRICTION_CURRENT_LIMIT,10000.0f);
        }
        initialized=1U;
    }
    CAN_get_friction_feedback(&feedback);
    if(token!=last_token){friction_debug.ready=friction_debug.ready_pending=0U;last_token=token;}
    friction_debug.tick=now;friction_debug.age_ms=age;
    friction_debug.token=token;friction_debug.mode=mode;
    friction_debug.enabled=enabled;friction_debug.fresh_mask=feedback.fresh_mask;
    friction_debug.boost_mask=friction_debug.boost_fault_mask=0U;
    for(unsigned i=0;i<2U;++i) {
        friction_debug.rpm[i]=feedback.rpm[i];friction_debug.current[i]=feedback.current[i];
        friction_debug.feedback_count[i]=feedback.count[i];friction_debug.feedback_age_ms[i]=feedback.age_ms[i];
        friction_debug.target_rpm[i]=enabled ? (i==0U?-FRICTION_TARGET_RPM:FRICTION_TARGET_RPM):0.0f;
        if(enabled && feedback.fresh_mask==3U) {
            PID_calc(&M3508_speedPID[i],feedback.rpm[i]*6.0f,friction_debug.target_rpm[i]*6.0f);
            PID_calc(&friction_current_pid[i],feedback.current[i],M3508_speedPID[i].out);
            friction_debug.speed_current[i]=M3508_speedPID[i].out;
            friction_debug.command_current[i]=friction_current_pid[i].out;
        } else {
            PID_clear(&M3508_speedPID[i]);PID_clear(&friction_current_pid[i]);
            friction_debug.speed_current[i]=friction_debug.command_current[i]=0.0f;
        }
        friction_debug.command_current[i]=FrictionBoostStep(&boost[i],now,enabled,
            (uint8_t)(feedback.fresh_mask==3U),friction_debug.target_rpm[i],feedback.rpm[i],
            friction_debug.command_current[i]);
        if(boost[i].boosting)friction_debug.boost_mask|=1U<<i;
        if(boost[i].fault)friction_debug.boost_fault_mask|=1U<<i;
        friction_debug.boost_attempts[i]=boost[i].attempts;
        friction_debug.acceleration_rpm_s[i]=boost[i].acceleration;
    }
    if(friction_debug.boost_fault_mask){
        friction_debug.enabled=0U;friction_debug.boost_mask=0U;
        for(unsigned i=0;i<2U;++i){friction_debug.command_current[i]=0.0f;
            boost[i].boosting=0U;boost[i].fault=1U;}
        friction_debug.boost_fault_mask=3U;
    }
    FrictionUpdateReady(&friction_debug,now);
    CAN_cmd_gimbal_shoot(friction_debug.command_current[0],friction_debug.command_current[1]);
    if(now-status_tick>=10U) {
        CAN_send_friction_status(friction_debug.enabled,friction_debug.ready,
            friction_debug.fresh_mask,token,(int16_t)feedback.rpm[0],(int16_t)feedback.rpm[1]);
        status_tick=now;
    }
}


void GIMBAL_ANG_PID(void)
{
    yaw_rate_target=yaw_world_control.rate;
}
/* Compatibility entry: every invocation still passes permission/freshness gates. */
void SHOOT_NORM_PID(void) {FrictionService();}

void Handle_Angle360_PID_Over_Zero0(float *last, float *now,float *out)
{
    if(*last-*now>355)
	 {
	   *out=*out-360;
	 }
	 else if(*last-*now<-355)
	 {
		 *out=*out+360;
	 }
     *last=*now;
}
void GIMBAL_TASK(void const * argument)
{
    uint32_t yaw_mouse_frame=0U,yaw_mouse_tick=0U;
    float yaw_mouse_rate=0.0f;
    uint32_t yaw_send_tick;
    uint32_t previous_generation = 0U;
    uint32_t mouse_total = 0U;
    uint32_t pitch_mouse_total=0U,pitch_mouse_frame=0U,pitch_mouse_generation=0U;
    int16_t pitch_mouse_stick=0;
    uint32_t pitch_mouse_tick=0U;
    uint32_t control_tick;

    GIMBAL_INIT();
    yaw_send_tick = HAL_GetTick();
    control_tick=yaw_send_tick;
    while(1)
    {
        // 判断当前模式（以你实际定义为准）
        uint8_t current_mode = 0;
        uint32_t now=HAL_GetTick();
        float dt=ControlDt(now,control_tick);
        control_tick=now;
        remote_control_read(&task_rc);
        /* Gimbal owns persistent lift intention; lower feedback never guesses mode. */
        LiftRecoveryService(task_rc.active,task_rc.mode,task_rc.custom_right,
            (task_rc.key.v & KEY_PRESSED_OFFSET_B)!=0U,task_rc.generation);
        if(!task_rc.active || pitch_mouse_generation!=task_rc.generation){
            pitch_mouse_total=task_rc.mouse_total_y;pitch_mouse_stick=0;
            pitch_mouse_generation=task_rc.generation;pitch_mouse_frame=task_rc.frame_id;
        }
        if(pitch_mouse_frame!=task_rc.frame_id){
            int32_t delta=(int32_t)(task_rc.mouse_total_y-pitch_mouse_total);
            float speed=task_rc.frame_dt_ms?(float)delta*PITCH_MOUSE_DEG_PER_COUNT*1000.0f/task_rc.frame_dt_ms:0;
            pitch_mouse_stick=(int16_t)PitchManualClamp(speed*(660.0f/(PITCH_MOUSE_RATE_RAD_S*57.2957795131f)),660.0f);
            pitch_mouse_total=task_rc.mouse_total_y;pitch_mouse_frame=task_rc.frame_id;pitch_mouse_tick=now;
        }
        if(now-pitch_mouse_tick>=CONTROL_MOUSE_TIMEOUT_MS)pitch_mouse_stick=0;
        PitchManualService(task_rc.active,task_rc.mode,task_rc.mode==VT03_MODE_N?task_rc.rc.ch[3]:pitch_mouse_stick,task_rc.generation);
        LiftProbeService(task_rc.active,task_rc.mode,LiftRecoveryRequested());
        if (task_rc.active && CAN_vehicle_deployed())
        {
            current_mode = 2U;
            if (task_rc.mode == VT03_MODE_N)
            {
                if (ControlDialSpin(task_rc.rc.ch[4])) current_mode = 3U;
            }
        }

        /* Physical world heading is independent of spin mode and legacy display angles. */
        uint8_t yaw_ready=CAN_yaw_motor_enabled();
        /* Restore the proven heading path. No new IMU validity gate on manual Yaw. */
        float yaw_heading=INS_date.ol_Angle[0]*0.01745329251994f;
        if(!task_rc.active || previous_generation!=task_rc.generation){
            yaw_world_control=(YawWorldControl){0};
            previous_generation=task_rc.generation;
            mouse_total=task_rc.mouse_total_x;yaw_mouse_frame=task_rc.frame_id;
            yaw_mouse_rate=0.0f;yaw_mouse_tick=now;
        }
        if(yaw_mouse_frame!=task_rc.frame_id){
            int32_t delta=(int32_t)(task_rc.mouse_total_x-mouse_total);
            yaw_mouse_rate=task_rc.frame_dt_ms?-(float)delta*YAW_MOUSE_DEG_PER_COUNT*.01745329251994f*
                1000.0f/task_rc.frame_dt_ms:0.0f;
            mouse_total=task_rc.mouse_total_x;yaw_mouse_frame=task_rc.frame_id;yaw_mouse_tick=now;
        }
        if((uint32_t)(now-yaw_mouse_tick)>=CONTROL_MOUSE_TIMEOUT_MS)yaw_mouse_rate=0.0f;
        /* Do not recapture heading when spin starts/stops, or when the stick centers. */
        switch(current_mode)
        {
            case 1:
            case 2:
            case 3:
                if(yaw_ready){
                    int16_t stick=task_rc.mode==VT03_MODE_N?ControlStick(task_rc.rc.ch[2]):0;
                    yaw_stick_feedforward=task_rc.mode==VT03_MODE_N?
                        -(float)stick*(YAW_MANUAL_RATE_RAD_S/660.0f):yaw_mouse_rate;
                    yaw_world_control.angle_kp=task_rc.mode==VT03_MODE_S?YAW_MOUSE_ANGLE_KP:YAW_WORLD_ANGLE_KP;
                    YawWorldStep(&yaw_world_control,1U,yaw_heading,yaw_stick_feedforward,
                        CAN_yaw_body_rate_rad_s(),dt);
                    angleset=yaw_world_control.target*57.2957795131f;
                    Last_angle=INS_date.ol_Angle[0];
                    GIMBAL_ANG_PID();
                }else{
                    YawWorldStep(&yaw_world_control,0U,0,0,0,dt);
                    GIMBAL_ZEFR_PID();
                }
                Gimbal_controltx.vx = task_rc.mode == VT03_MODE_N ? ControlStick(task_rc.rc.ch[0]) * CONTROL_STICK_GAIN : 0;
                Gimbal_controltx.vy = task_rc.mode == VT03_MODE_N ? ControlStick(task_rc.rc.ch[1]) * CONTROL_STICK_GAIN : 0;
                Gimbal_controltx.mode = current_mode;
                break;
            default:
                YawWorldStep(&yaw_world_control,0U,0,0,0,dt);
                GIMBAL_ZEFR_PID();
                Gimbal_controltx.vx = 0;
                Gimbal_controltx.vy = 0;
                Gimbal_controltx.mode = 0;
                break;
        }
        // 统一处理角度跨零
        if (HAL_GetTick() - yaw_send_tick >= YAW_COMMAND_PERIOD_MS)
        {
            uint8_t valid_rate = (yaw_rate_target >= -YAW_DM_ANGLE_MAX_RATE_RAD_S &&
                                  yaw_rate_target <= YAW_DM_ANGLE_MAX_RATE_RAD_S);
            yaw_send_tick = HAL_GetTick();
            /* Enable REQUEST must not require already-enabled FEEDBACK: circular wait.
               Target stays zero until fresh enabled feedback permits motion above. */
            CAN_send_yaw_target(remote_control_active() && CAN_vehicle_deployed() && current_mode != 0U && valid_rate,
                                valid_rate ? (int16_t)(yaw_rate_target * 1000.0f) : 0);
        }
	  osDelay(1);
	}
 }
