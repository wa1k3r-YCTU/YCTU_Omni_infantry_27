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
#include "reference_control.h"
#include "vehicle_mode.h"
#include "chassis_optimization.h"
VehicleControl vehicle_control;
#include "chassis_math_reference.h"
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
#include "arm_math.h"
#include "lpf.h"

// ==========================================================
// 全局变量与静态变量
// ==========================================================
Chassis_Info_Typedef Chassis_Info;
fp32 vx_set, vy_set, vw_set, vx_s, vy_s;
extern fp32 k3508;
extern fp32 k6020;	

static RC_ctrl_t task_rc;
extern uint8_t mode_rc;
extern INS_Struct_t INS_date;
uint16_t pwr_t;
extern Gimbal_controlTypeDef Gimbal_control_rx;
extern volatile uint32_t gimbal_control_tick;
extern volatile uint8_t gimbal_control_seen;

extern PidTypeDef M3508_speedPID[4];
extern PidTypeDef M6020_speedPID[2];
extern PidTypeDef M6020_anglePID[2];
extern PidTypeDef Pid_Vw_A;
extern PidTypeDef Pid_Vw_V;
extern PidTypeDef Pid_Spin_V;   
LowPassFilter1p_Info_TypeDef LPF_Current[2][2];

/* Physical order: 315deg(front),45deg(right),135deg(rear),225deg(left). */

// ==========================================================
// 内部函数声明
// ==========================================================
void Chassis_Init(void);
static void Clear_Chassis_PID(void);
void Chassis_Taget_Update(void);
void Chassis_PidCal(void);
void Chassis_Cmd(void);
void Chassis_KeyMouse_Ctrl(void); // <--- 新增的键鼠控制函数声明

// ==========================================================
// 1. 底盘任务主循环
// ==========================================================
void CHASSIS_TASK(void const * argument)
{    
    Chassis_Init();
    while(1)
    {
        Chassis_Taget_Update();  
        Chassis_PidCal();  
        ChassisOptimizationStep(chassis_debug.dt_s);
        //chassis_power_control();      
        CAN_service_yaw(); /* Give the due Yaw command first access to CAN2. */
        Chassis_Cmd();
        CAN_service_vehicle();
           
        osDelay(1);
    }
}

// ==========================================================
// 底盘初始化
// ==========================================================
void Chassis_Init()
{ 
    osDelay(1000);
    Chassis_Info.Tune.zero[0] = -78.2f;
    Chassis_Info.Tune.zero[1] = -285.7f;
    Chassis_Info.Tune.Adjust_Angle[LEFT]  = 0;
    Chassis_Info.Tune.Adjust_Angle[RIGHT] = 0;
    
    M3508_Travel_init();
    /* Fixed wheels do not use steering control. */     
	  Chassis_BufferPower_init();
    Chassis_Follow_init();
    Chassis_Spin_init();
    
    Chassis_Info.Last_Mode = 0xFF;   
    INS_date.yaw_gyro_spd   = (fp32*)get_gyro_data_point() + 2;  
    INS_date.pitch_gyro_spd = (fp32*)get_gyro_data_point() + 1;  
}

static void Clear_Chassis_PID(void)
{
    PID_clear(&M3508_speedPID[0]);
    PID_clear(&M3508_speedPID[1]);
    PID_clear(&M3508_speedPID[2]);
    PID_clear(&M3508_speedPID[3]);
    PID_clear(&M6020_speedPID[0]);
    PID_clear(&M6020_speedPID[1]);
    PID_clear(&M6020_anglePID[0]);
    PID_clear(&M6020_anglePID[1]);
    PID_clear(&Pid_Vw_A);
    PID_clear(&Pid_Vw_V);
    PID_clear(&Pid_Spin_V);
}

// ==========================================================
// 全局变量定义 (需要在头文件或别的.c文件里用 extern uint8_t Auto_shoot; extern uint8_t Pitch_state; 声明以便调用)
// ==========================================================
uint8_t Auto_shoot = 0; 
uint8_t Pitch_state = 0; // 新增：0为低头(正常)，1为抬头
extern uint8_t FIRE;

// ==========================================================
// 【新增】操作手键鼠模式控制函数 (状态机解耦)
// 包含：WASD平移、F/C/B键状态切换、Shift加速/Ctrl减速、按键冲突急停、右键检测、V键摩擦轮
// ==========================================================
void Chassis_KeyMouse_Ctrl(void)
{
    static uint8_t v_key_last;
    static uint32_t previous_generation;
    static ControlKeyboard reference_keyboard;
    if(vehicle_control.state!=VEHICLE_DEPLOYED)reference_keyboard.spin=0U;
    /* B/custom-right requests are handled once by the vehicle coordinator. */
    uint8_t v_key_now=(task_rc.key.v & KEY_PRESSED_OFFSET_V)!=0U;
    if(previous_generation!=task_rc.generation)
    {
        previous_generation=task_rc.generation;
        v_key_last=v_key_now;
        FIRE=Auto_shoot=0U;
    }
    Pitch_state=VehicleYawAllowed(&vehicle_control);
    Comm_Info.Chassis_Mode=ControlKeySpin(&reference_keyboard,task_rc.key.v,
        task_rc.generation) ? Chassis_Spin : Chassis_Follow;

    // ---- 2. V键控制摩擦轮 (边沿触发状态翻转) ----
    if (v_key_now == 1 && v_key_last == 0)
    {
        if (FIRE == 0) FIRE = 1;
        else           FIRE = 0;
    }
    v_key_last = v_key_now; // 更新V键历史状态

    // ---- 3. WASD 键盘速度映射 (带冲突急停与加减速逻辑) ----
    float key_vx = 0.0f;
    float key_vy = 0.0f;
    float key_speed = CONTROL_KEY_SPEED; // 键盘基准平移速度，后期可微调
    
    // Ctrl 减速优先级最高 (防超容/防飞车)，Shift 加速其次
    if (task_rc.key.v & KEY_PRESSED_OFFSET_CTRL) {
        key_speed = CONTROL_KEY_SPEED*0.4f;  // Ctrl静步减速，省电容
    } else if (task_rc.key.v & KEY_PRESSED_OFFSET_SHIFT) {  // Shift开超电加速
        key_speed = CONTROL_KEY_SPEED*2.0f; // 平移速度增加
                             // 旋转速度增加(请在其他解算逻辑中配置目标旋转速度)
    }

    // 提取按键状态 (按下为 1，松开为 0)
    int8_t key_w = (task_rc.key.v & KEY_PRESSED_OFFSET_W) ? 1 : 0;
    int8_t key_s = (task_rc.key.v & KEY_PRESSED_OFFSET_S) ? 1 : 0;
    int8_t key_a = (task_rc.key.v & KEY_PRESSED_OFFSET_A) ? 1 : 0;
    int8_t key_d = (task_rc.key.v & KEY_PRESSED_OFFSET_D) ? 1 : 0;

    // 逻辑相减，计算最终方向因子 (-1, 0, 1)，完美抵消按键冲突
    key_vx = (key_w - key_s) * key_speed;
    key_vy = (key_d - key_a) * key_speed;

    // ---- 4. 赋值给底盘统一输入接口 ----
    Chassis_Info.Raw.Vx = key_vx;
    Chassis_Info.Raw.Vy = key_vy;

    // ---- 5. 鼠标右键检测 (更新Auto_shoot标志位) ----
    // press_r 为 1 表示按下，为 0 表示松开
    if (task_rc.mouse.press_r != 0) {
        Auto_shoot = 1;
    } else {
        Auto_shoot = 0;
    }
}
// ==========================================================
// 2. 运动学解算模块
// 专门负责将输入指令转化为底盘的物理目标速度与目标角度
// ==========================================================
/* Adapted from basic_framework ChassisTask: gun-frame translation, no auto
   follow turn, Q/dial spin, time-based ramps and translation-priority mixing.
   Geometry and command scales belong to this vehicle, not the reference. */
void Chassis_Taget_Update(void)
{
    static float ramp_forward, ramp_right, ramp_spin;
    static uint32_t last_tick, generation;
    float yaw_position_rad=0.0f, yaw_velocity_rad_s=0.0f;
    float translation[4],rotation[4],wheel[4],translation_scale;
    float x,y,spin,drive_angle;
    uint8_t yaw_fresh;
    uint32_t now=HAL_GetTick();
    float dt=last_tick ? ControlDt(now,last_tick) : 0.001f;
    last_tick=now;
    chassis_debug.tick_ms=now;chassis_debug.dt_s=dt;
    remote_control_read(&task_rc);
    VehicleUpdateRequest(&vehicle_control,task_rc.active,task_rc.generation,
        0U,0U, /* Switches belong to the gimbal lift coordinator. */
        task_rc.frame_id,task_rc.mouse_total_x,task_rc.frame_dt_ms);
    CAN_apply_lift_recovery();
    Pitch_state=VehicleYawAllowed(&vehicle_control);
    Comm_Info.Chassis_Mode=Chassis_OFF;
    Chassis_Info.Raw.Vx=Chassis_Info.Raw.Vy=0.0f;
    if(task_rc.active)
    {
        if(task_rc.mode==VT03_MODE_S)Chassis_KeyMouse_Ctrl();
        else if(task_rc.mode==VT03_MODE_N)
        {
            /* Keep vehicle +X forward, +Y left; reference module uses +Y right. */
            Chassis_Info.Raw.Vx=ControlStick(task_rc.rc.ch[0])*CONTROL_STICK_GAIN;
            Chassis_Info.Raw.Vy=ControlStick(task_rc.rc.ch[1])*CONTROL_STICK_GAIN;
            Comm_Info.Chassis_Mode=ControlDialSpin(task_rc.rc.ch[4]) ?
                Chassis_Spin : Chassis_Follow;
        }
    }
    yaw_fresh=CAN_yaw_get_feedback(&yaw_position_rad,&yaw_velocity_rad_s);
    spin=Comm_Info.Chassis_Mode==Chassis_Spin ? CONTROL_SPIN_TARGET : 0.0f;
    if(!VehicleResolveDrive(&vehicle_control,task_rc.active,
        task_rc.mode==VT03_MODE_N,task_rc.rc.ch[2],yaw_fresh,
        CHASSIS_GUN_TRANSFORM_SIGN*yaw_position_rad*RadiansToDegrees,spin,&drive_angle,&spin))
        Comm_Info.Chassis_Mode=Chassis_OFF;
    else if(vehicle_control.state==VEHICLE_FOLDED)
        Comm_Info.Chassis_Mode=Chassis_Follow; /* no Q/dial spin when folded */
    Chassis_Info.MidAngle=drive_angle;
    if(generation!=task_rc.generation || Comm_Info.Chassis_Mode==Chassis_OFF)
    {
        ramp_forward=ramp_right=ramp_spin=0.0f;
        Clear_Chassis_PID();
        generation=task_rc.generation;
    }
    if(Comm_Info.Chassis_Mode==Chassis_OFF)
    {
        Chassis_Info.Raw.Vx=Chassis_Info.Raw.Vy=0.0f;
        FIRE=Auto_shoot=0U;
    }
    x=Chassis_Info.Raw.Vx;
    y=-Chassis_Info.Raw.Vy; /* explicit left-positive -> right-positive adapter */
    ChassisLimitVector(&x,&y,CONTROL_INPUT_LIMIT);
    chassis_debug.input_forward_rpm=x;chassis_debug.input_right_rpm=y;
    ChassisSlewVector(&ramp_forward,&ramp_right,x,y,
                     CONTROL_ACCEL,CONTROL_DECEL,dt);
    if(Comm_Info.Chassis_Mode==Chassis_OFF){spin=0.0f;ramp_spin=0.0f;}
    ramp_spin=ControlSlew(ramp_spin,spin,CONTROL_SPIN_SLEW,dt);
    chassis_debug.ramp_forward_rpm=ramp_forward;chassis_debug.ramp_right_rpm=ramp_right;
    chassis_debug.spin_rpm=ramp_spin;
    ControlRotate(ramp_forward,ramp_right,Chassis_Info.MidAngle,&x,&y);
    Chassis_Info.Target.Vx=x;Chassis_Info.Target.Vy=-y;
    Chassis_Info.Target.Vw=Chassis_Info.Target.Vw_spin=ramp_spin;
    Chassis_Info.Target.Vw_follow=0.0f;
    Chassis_Info.Target.Gimbal_Angle=Chassis_Info.MidAngle;
    ControlWheelComponents(x,y,ramp_spin,translation,rotation);
    chassis_debug.spin_scale=ChassisMixWheels(translation,rotation,CONTROL_WHEEL_LIMIT,
                    CONTROL_TRANSLATION_SHARE,wheel,&translation_scale);
    chassis_debug.translation_scale=translation_scale;
    chassis_debug.wheel_scale=ChassisScaleWheels(wheel,CONTROL_WHEEL_LIMIT);
    /* Logical wheel motion -> installed motor encoder coordinate. */
    for(unsigned i=0U;i<4U;++i)
        Chassis_Info.Target.Wheelrpm[i]=CHASSIS_WHEEL_MOTOR_DIRECTION*wheel[i];
    Chassis_Info.Last_Mode=Comm_Info.Chassis_Mode;
}

// ==========================================================
// 3. 闭环控制模块
// 包含角度误差计算、滞回死区逻辑以及各环 PID 运算（已去除余弦衰减）
// ==========================================================
void Chassis_PidCal(void)
{
    uint8_t fresh = CAN_wheel_feedback_mask();
    for (int i = 0; i < 4; i++)
    {
        if (!remote_control_active() || Comm_Info.Chassis_Mode == Chassis_OFF ||
            !(fresh & (1U << i)))
            PID_clear(&M3508_speedPID[i]);
        else
            PID_calc(&M3508_speedPID[i], motor_chassis_3508[i].speed_rpm,
                     Chassis_Info.Target.Wheelrpm[i]);
    }
}

void Chassis_Cmd(void)
{
    static uint32_t last_send;
    uint32_t now=HAL_GetTick();
    if (remote_control_active() && Comm_Info.Chassis_Mode != Chassis_OFF) {
        if(now-last_send<CHASSIS_MOTOR_TX_PERIOD_MS)return;
        last_send=now;
        CAN_cmd_omni(chassis_debug.applied_current[0], chassis_debug.applied_current[1],
                     chassis_debug.applied_current[2], chassis_debug.applied_current[3]);
    }
    else
    {
        Clear_Chassis_PID();
        CAN_cmd_omni(0, 0, 0, 0);
    }
}
