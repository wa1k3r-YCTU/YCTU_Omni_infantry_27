/* _____                    _______                    _____                    _____                    _______                    _____          
        /\    \                  /::\    \                  /\    \                  /\    \                  /::\    \                  /\    \         
       /::\    \                /::::\    \                /::\____\                /::\____\                /::::\    \                /::\____\        
      /::::\    \              /::::::\    \              /::::|   |               /::::|   |               /::::::\    \              /::::|   |        
     /::::::\    \            /::::::::\    \            /:::::|   |              /:::::|   |              /::::::::\    \            /:::::|   |        
    /:::/\:::\    \          /:::/~~\:::\    \          /::::::|   |             /::::::|   |             /:::/~~\:::\    \          /::::::|   |        
   /:::/  \:::\    \        /:::/    \:::\    \        /:::/|::|   |            /:::/|::|   |            /:::/    \:::\    \        /:::/|::|   |        
  /:::/    \:::\    \      /:::/    / \:::\    \      /:::/ |::|   |           /:::/ |::|   |           /:::/    / \:::\    \      /:::/ |::|   |        
 /:::/    / \:::\    \    /:::/____/   \:::\____\   /:::/  |::|___|______    /:::/  |::|___|______   /:::/____/   \:::\____\   /:::/  |::|   | _____  
/:::/    /   \:::\    \  |:::|    |     |:::|    | /:::/   |::::::::\    \  /:::/   |::::::::\    \ |:::|    |     |:::|    | /:::/   |::|   |/\    \ 
/:::/____/     \:::\____\|:::|____|     |:::|    |/:::/    |:::::::::\____\/:::/    |:::::::::\____\|:::|____|     |:::|    |/:: /    |::|   /::\____\
\:::\    \      \::/    / \:::\    \   /:::/    / \::/    / ~~~~~/:::/    /\::/    / ~~~~~/:::/    / \:::\    \   /:::/    / \::/    /|::|  /:::/    /
 \:::\    \      \/____/   \:::\    \ /:::/    /   \/____/      /:::/    /  \/____/      /:::/    /   \:::\    \ /:::/    /   \/____/ |::| /:::/    / 
  \:::\    \                \:::\    /:::/    /                /:::/    /               /:::/    /     \:::\    /:::/    /            |::|/:::/    /  
   \:::\    \                \:::\__/:::/    /                /:::/    /               /:::/    /       \:::\__/:::/    /             |::::::/    /   
    \:::\    \                \::::::::/    /                /:::/    /               /:::/    /         \::::::::/    /              |:::::/    /    
     \:::\    \                \::::::/    /                /:::/    /               /:::/    /           \::::::/    /               |::::/    /     
      \:::\    \                \::::/    /                /:::/    /               /:::/    /             \::::/    /                /:::/    /      
       \:::\____\                \::/____/                /:::/    /               /:::/    /               \::/____/                /:::/    /        
        \::/    /                 ~~                     /:::/    /               /:::/    /                 ~~                     /:::/    /        
         \/____/                                         \/____/                  \/____/                                           \/____/         
                                                                                                                                                    
*/                                                                                                                                                    
#include "COMMON_TASK.h"
#include "bsp_led.h"
#include "cmsis_os.h"
#include "usart.h"
#include "INS_task.h"
#include "judge_analysis_app.h"
#include "communication.h"
#include "CAN_receive.h"
#include "judge_analysis_app.h"
#include "pid.h"
#include "chassis_task.h"
#include "pid_cal.h"
#include "remote_control.h"
#include "loader_control.h"
LoaderControl loader_control;
static PidTypeDef loader_current_pid;
static CAN_LoaderFeedback loader_feedback;

extern INS_Struct_t INS_date;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern JudgementDataTypedef JudgementData;
static RC_ctrl_t shoot_rc;

SuperCap_tx_t SuperCap_tx;
int shoot_speed;
Comm_Typedef_Info Comm_Info;    
extern PidTypeDef Pid_Vw_A;
extern PidTypeDef Pid_Vw_V,Pid_Spin_V;
extern PidTypeDef M3508_speedPID[4];
extern Chassis_Info_Typedef Chassis_Info;

// ========== 拨弹全局变量 ==========
extern motor_measure_t motor_trigger_2006;
extern PidTypeDef M2006_speedPID;                           // 2006拨弹电机PID结构体
float target_2006_speed = 0;                                // 2006最终的目标转速
// ==================================
    
uint8_t heat_redundancy = 30;
float shoot_speedset;
float shoot_frequency = LOADER_MAX_RATE_HZ; /* Hz, no longer a raw RPM command */
    
uint32_t COMMON_loop_start_time;
uint32_t COMMON_execution_time;
int16_t time_COMMON_TASK;   

// ================= 函数声明 =================
void shoot_heat_control(void);
void shoot_speed_control(void);
void Shoot_KeyMouse_Ctrl(void);
void Shoot_Pidcal(void);
void Shoot_Cmd(void);

// ===========================================
// 主任务循环
// ===========================================
void COMMON_TASK(void const * argument)
{
     static const fp32 loader_current_parameters[3]={0.7f,0.0f,0.0f};
     M2006_Shoot_init();
     PID_init(&loader_current_pid,0,loader_current_parameters,5000.0f,5000.0f);
    while(1)
    {
        receive_led_update(0xFF0000FFU);
        
        // ------------------------------------
        // 拨弹控制核心逻辑 
        // ------------------------------------
        Shoot_KeyMouse_Ctrl(); // 1. 目标更新：解析按键/鼠标，过热量锁，得出目标转速
        Shoot_Pidcal();        // 2. 闭环控制：根据目标转速计算 PID
        Shoot_Cmd();           // 3. 指令下发：发送CAN报文驱动拨弹电机
        // ------------------------------------

        Yaw_Diagnostic_Service();
        
        if(time_COMMON_TASK % 3 == 0)
        { 
            CAN_send_judgedata(
                JudgementData.robot_status_t.robot_id,
                JudgementData.robot_status_t.robot_level, 
                JudgementData.robot_status_t.shooter_barrel_heat_limit,
                JudgementData.power_heat_data_t.shooter_17_heat1,
                (uint16_t)(JudgementData.shoot_data_t.initial_speed * 10) 
            );
        }
        
        if(time_COMMON_TASK % 4 == 0)
        {
            CAN_send_chassisdata(Pid_Vw_V.out, Pid_Spin_V.out);
        }
        
        SuperCap_tx.SuperCap_mode = SuperCapON;
        SuperCap_tx.feedbackRefereeEnergyBuffer = JudgementData.power_heat_data_t.buffer_energy;
        SuperCap_tx.feedbackRefereePowerLimit = JudgementData.robot_status_t.chassis_power_limit;
        CAN_cmd_supercap(SuperCap_tx.SuperCap_mode, SuperCap_tx.feedbackRefereeEnergyBuffer, SuperCap_tx.feedbackRefereePowerLimit);
        
        time_COMMON_TASK = (time_COMMON_TASK + 1) % 12;
        COMMON_execution_time = osKernelSysTick() - COMMON_loop_start_time; 
        osDelay(1);
    }
}

// ===========================================
// 1. 拨弹按键与鼠标控制逻辑 (目标解算)
// ===========================================
void Shoot_KeyMouse_Ctrl(void)
{
    remote_control_read(&shoot_rc);
    LoaderReadInput(&loader_control,&shoot_rc);
    CAN_service_friction();
    loader_control.friction_ready=CAN_friction_ready();
    CAN_get_loader_feedback(&loader_feedback);
    loader_control.feedback_count=loader_feedback.count;
    loader_control.feedback_age_ms=loader_feedback.age_ms;
    target_2006_speed=LoaderRecoverTarget(&loader_control,HAL_GetTick(),
        loader_feedback.rpm,loader_feedback.current,loader_feedback.fresh);
}

void Shoot_Pidcal(void)
{
    if(!remote_control_active() || get_remote_control_point()->generation!=shoot_rc.generation ||
       !loader_control.enabled || !loader_control.friction_ready || !loader_feedback.fresh)
    {
        target_2006_speed=0.0f;
        PID_clear(&M2006_speedPID);PID_clear(&loader_current_pid);
        loader_control.speed_loop_current=loader_control.command_current=0.0f;
        return;
    }
    /* Reference speed loop uses deg/s; raw target and telemetry remain rpm. */
    PID_calc(&M2006_speedPID,loader_feedback.rpm*6.0f,target_2006_speed*6.0f);
    PID_calc(&loader_current_pid,loader_feedback.current,M2006_speedPID.out);
    loader_control.speed_loop_current=M2006_speedPID.out;
    loader_control.command_current=loader_current_pid.out;
}

void Shoot_Cmd(void)
{
    uint8_t allowed=remote_control_active() && get_remote_control_point()->generation==shoot_rc.generation &&
                    loader_control.enabled && loader_control.friction_ready && loader_feedback.fresh;
    CAN_cmd_trigger_2006(allowed ? loader_control.command_current : 0);
}
/* Compatibility functions retained for old declarations; no old 6000rpm
   dial-trigger or ineffective heat-control branch remains in active use. */
void shoot_heat_control(void) {shoot_speedset=target_2006_speed;}
void shoot_speed_control(void) {}
