#include "../../../control_config.h"
#include "power_control.h"
#include "chassis_optimization.h"
#include "CHASSIS_TASK.h"
#include "pid_cal.h"
#include "remote_control.h"
#include "COMMON_TASK.h"
extern Chassis_Info_Typedef Chassis_Info;
volatile ChassisOptimizationDebug chassis_debug;
/* Legacy init symbols retained; old steering allocation is retired. */
PidTypeDef buffer_pid;
fp32 BufferPID_parameters[3]=LEGACY_BUFFER_PID;
fp32 k3508=1.0f,k6020=0.0f;
void ChassisOptimizationStep(float dt)
{
    static float budget=CHASSIS_POWER_DEFAULT_W;
    ChassisRefereePower ref;
    float request[4],rpm[4],out[4],requested,applied;
    ChassisGetRefereePower(&ref);
    uint32_t now=HAL_GetTick();
    uint8_t fresh=CAN_wheel_feedback_mask();
    uint8_t running=remote_control_active() && Comm_Info.Chassis_Mode!=Chassis_OFF;
    int status=PowerDataFresh(now,ref.status_tick,ref.status_seen,1000U) &&
               isfinite(ref.limit_w) && ref.limit_w>0.0f && ref.limit_w<=200.0f;
    int power=PowerDataFresh(now,ref.power_tick,ref.power_seen,300U) &&
              isfinite(ref.measured_w) && ref.measured_w>=0.0f;
    float base=status?ref.limit_w:CHASSIS_POWER_DEFAULT_W;
    float target=PowerBudget(base,ref.buffer_j,status&&power,30.0f,0.5f);
    if(!isfinite(dt)||dt<0.0f)dt=0.0f;
    if(dt>0.020f)dt=0.020f;
    budget=PowerBudgetSlew(budget,target,10.0f,dt);
    chassis_debug.saturated_mask=0U;
    for(unsigned i=0;i<4U;++i) {
        rpm[i]=motor_chassis_3508[i].speed_rpm;
        request[i]=running?M3508_speedPID[i].out:0.0f;
        chassis_debug.wheel_target_rpm[i]=Chassis_Info.Target.Wheelrpm[i];
        chassis_debug.wheel_actual_rpm[i]=rpm[i];
        chassis_debug.pid_current[i]=request[i];
    }
    ChassisLimitPower(request,rpm,fresh,budget,out,&requested,&applied);
    for(unsigned i=0;i<4U;++i) {
        if(!running)out[i]=0.0f;
        chassis_debug.applied_current[i]=out[i];
        if(fabsf(out[i]-request[i])>1.0f || fabsf(request[i])>=15999.0f) {
            chassis_debug.saturated_mask|=(uint8_t)(1U<<i);
            if(M3508_speedPID[i].error[0]*request[i]>0.0f)
                M3508_speedPID[i].Iout=fminf(M3508_speedPID[i].max_iout,
                    fmaxf(-M3508_speedPID[i].max_iout,M3508_speedPID[i].Iout-
                    M3508_speedPID[i].Ki*M3508_speedPID[i].error[0]));
        }
    }
    chassis_debug.body_vx_mps=(fresh&10U)==10U ? (rpm[1]-rpm[3])*0.5f*CHASSIS_RPM_TO_MPS:0.0f;
    chassis_debug.body_right_mps=(fresh&5U)==5U ? (rpm[0]-rpm[2])*0.5f*CHASSIS_RPM_TO_MPS:0.0f;
    chassis_debug.body_spin_radps=fresh==15U ? -(rpm[0]+rpm[1]+rpm[2]+rpm[3])*0.25f*
        CHASSIS_RPM_TO_MPS/CHASSIS_ARM_M:0.0f;
    chassis_debug.feedback_mask=fresh;chassis_debug.status_fresh=status;chassis_debug.power_fresh=power;
    chassis_debug.power_target_w=target;chassis_debug.power_budget_w=budget;
    chassis_debug.estimated_requested_w=requested;chassis_debug.estimated_applied_w=applied;
    chassis_debug.power_ratio=requested>budget?budget/requested:1.0f;
    chassis_debug.referee_measured_w=power?ref.measured_w:0.0f;chassis_debug.buffer_j=ref.buffer_j;
}
void chassis_power_control(void) {ChassisOptimizationStep(0.001f);}
