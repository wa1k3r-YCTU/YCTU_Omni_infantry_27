#include "remote_control.h"
#include "lift_probe.h"
#include "lift_recovery.h"

/*
                           _ooOoo_
                          o8888888o
                          88" . "88
                          (| -_- |)
                          O\  =  /O
                       ____/`---'\____
                     .'  \\|     |//  `.
                    /  \\|||  :  |||//  \
                   /  _||||| -:- |||||-  \
                   |   | \\\  -  /// |   |
                   | \_|  ''\---/''  |   |
                   \  .-\__  `-`  ___/-. /
                 ___`. .'  /--.--\  `. . __
              ."" '<  `.___\_<|>_/___.'  >'"".
             | | :  `- \`.;`\ _ /`;.`/ - ` : | |
             \  \ `-.   \_ __\ /__ _/   .-` /  /
        ======`-.____`-.___\_____/___.-`____.-'======
                           `=---='
        ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                 佛祖保佑       永无BUG
*/
//   这里是CAN中断接收函数，接收电机和通信数据,CAN发送函数发送控制指令和通信指令.
#include "CAN_receive.h"
#include "pitch_manual_control.h"
static volatile uint8_t chassis_vehicle_state;
static volatile int16_t chassis_body_rate_mrad_s;
static volatile uint8_t chassis_body_rate_valid;
static volatile uint8_t match_yaw_flags;
static volatile uint32_t match_yaw_tick;
uint8_t CAN_match_yaw_ready(void){return HAL_GetTick()-match_yaw_tick<100U && (match_yaw_flags&7U)==7U;}
uint8_t CAN_match_body_stopped(void){return HAL_GetTick()-match_yaw_tick<100U && (match_yaw_flags&8U)!=0U;}
static volatile uint8_t chassis_vehicle_seen;
static volatile uint32_t chassis_vehicle_tick;
#include "main.h"
#include "string.h"
#include "math.h"
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

//****************数据接收结构体*******************//
 DJI_MotorFeedbackTypeDef motor_shoot_3508[2];
extern FrictionDebug friction_debug;
static volatile uint32_t friction_feedback_count[2],friction_feedback_tick[2];
static volatile float friction_filtered_rpm[2],friction_filtered_current[2];
static volatile uint32_t friction_command_tick,friction_command_generation;
static volatile uint16_t friction_command_token;
static volatile uint8_t friction_command_seen,friction_command_enabled,friction_command_mode;
void CAN_get_friction_feedback(CAN_FrictionFeedback *out)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();out->fresh_mask=0U;
    for(unsigned i=0;i<2U;++i) {
        out->count[i]=friction_feedback_count[i];
        out->age_ms[i]=out->count[i] ? (uint32_t)(HAL_GetTick()-friction_feedback_tick[i]):0xFFFFFFFFU;
        out->rpm[i]=friction_filtered_rpm[i];out->current[i]=friction_filtered_current[i];
        if(out->count[i] && out->age_ms[i]<FRICTION_FEEDBACK_TIMEOUT_MS)out->fresh_mask|=(uint8_t)(1U<<i);
    }
    __set_PRIMASK(primask);
}
uint8_t CAN_get_friction_command(uint16_t *token,uint8_t *mode,uint32_t *age_ms)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();
    const RC_ctrl_t *rc=get_remote_control_point();
    *token=friction_command_token;*mode=friction_command_mode;
    *age_ms=friction_command_seen?(uint32_t)(HAL_GetTick()-friction_command_tick):0xFFFFFFFFU;
    uint8_t enabled=friction_command_seen && friction_command_enabled && remote_control_active() &&
        *age_ms<FRICTION_LINK_TIMEOUT_MS && rc->mode==friction_command_mode &&
        rc->generation==friction_command_generation &&
        (rc->mode!=VT03_MODE_N || rc->custom_left);
    __set_PRIMASK(primask);return enabled;
}
 static volatile int16_t chassis_yaw_rate_mrad_s;
 static volatile uint8_t chassis_yaw_enabled;
 static volatile uint32_t chassis_yaw_status_tick;
 DM_MotorFeedbackTypeDef DM4310P,DM4340P;
 CommunicationTypeDef Communication_rx;
 Gimbal_controlTypeDef Gimbal_controltx;
 Chassis_dataTypeDef Chassis_data_rx;
//***************************************************//
//***************************************************//


//****************数据发送结构体*******************//
 CAN_TxHeaderTypeDef  gimbal_shoot_tx_message;
 uint8_t              gimbal_shoot_can_send_data[8];
CAN_TxHeaderTypeDef  communication_tx_message;
 uint8_t              communication_can_send_data[8];
 CAN_TxHeaderTypeDef  velocity_tx_message;
 uint8_t              velocity_can_send_data[8];
 CAN_TxHeaderTypeDef  gimbal_control_tx_message;
 uint8_t              gimbal_control_can_send_data[8];
//***************************************************//
//***************************************************//
 
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    uint32_t max_value = (1UL << bits) - 1UL;
    return ((float)x_int) * span / (float)max_value + x_min;
}
//****************can_read data**********************//
//read motor data  
#define get_motor_measure(ptr, data)                                    \
{                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (int16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (int16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
		   if((ptr)->ecd - (ptr)->last_ecd > 4096)                                                              \
		  			(ptr)->round_cnt --;                                                                               \
				else if ((ptr)->ecd - (ptr)->last_ecd < -4096)                                                       \
					(ptr)->round_cnt ++;                                                                               \
				(ptr)->total_ecd = (ptr)->round_cnt * 8192 + (ptr)->ecd - (ptr)->offset_ecd;                         \
																																															               \
				(ptr)->total_ecd_out_2006 = ((ptr)->round_cnt * 8192 + (ptr)->ecd - (ptr)->offset_ecd) / 36.f;             \
				(ptr)->total_ecd_out_3508 = ((ptr)->round_cnt * 8192 + (ptr)->ecd - (ptr)->offset_ecd) * 187.f / 3591.f;   \
				(ptr)->total_ecd_out_6020 = (ptr)->total_ecd;												\
				(ptr)->pingdong_ecd = (ptr)->round_cnt * 8192 + (ptr)->ecd;   				\
        (ptr)->ang_6020 = (ptr)->ecd*0.0439453125f;		\
}
/* Decode the common DM feedback frame using each model's configured ranges. */
static void get_DM_motor_measure(DM_MotorFeedbackTypeDef *motor, uint8_t *data,
                                 float p_min, float p_max,
                                 float v_min, float v_max,
                                 float t_min, float t_max)
{
    motor->ID = data[0] & 0x0F;
    motor->err = data[0] >> 4;
    motor->p_int = ((uint16_t)data[1] << 8) | data[2];
    motor->v_int = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    motor->t_int = (((uint16_t)data[4] & 0x0FU) << 8) | data[5];
    motor->position = uint_to_float(motor->p_int, p_min, p_max, 16);
    motor->velocity = uint_to_float(motor->v_int, v_min, v_max, 12);
    motor->torque = uint_to_float(motor->t_int, t_min, t_max, 12);
}

static void get_DM4310_feedback(DM_MotorFeedbackTypeDef *motor, uint8_t *data)
{
    get_DM_motor_measure(motor, data, -12.5f, 12.5f, -30.0f, 30.0f, -10.0f, 10.0f);
}

static void get_DM4340_feedback(DM_MotorFeedbackTypeDef *motor, uint8_t *data)
{
    /* Diagnostic reads establish the ACTUAL ranges before decoding legacy data. */
    get_DM_motor_measure(motor, data, -lift_probe_debug.pmax, lift_probe_debug.pmax,
                         -lift_probe_debug.vmax, lift_probe_debug.vmax,
                         -lift_probe_debug.tmax, lift_probe_debug.tmax);
}

//read communication data 
void get_communication_data(CommunicationTypeDef* ptr, uint8_t *data)
{
  ptr->designation = data[0];
  ptr->level = data[1];
  ptr->heat_limit =  ((int16_t)data[2] << 8) | data[3];
  ptr->current_heat = ((int16_t)data[4] << 8) | data[5];
  ptr->shoot_speed = ((int16_t)data[6] << 8) | data[7];
}
//read chassis data 
void get_chassis_data(Chassis_dataTypeDef* ptr, uint8_t *data)
{ 
	ptr->PIDwv_out =  ((int16_t)data[0] << 8 | data[1]);
  ptr->PIDspin_out =  ((int16_t)data[2] << 8 | data[3]);
}
////read gimbal_control data 
//void get_gimbal_control_data(Gimbal_controlTypeDef* ptr, uint8_t *data)
//{ 
//	ptr->vx =  ((int16_t)data[0] << 8 | data[1]);
//  ptr->vy =  ((int16_t)data[2] << 8 | data[3]);
//  ptr->mode             =  data[4];
//  ptr->gimbal_control   =  data[5];
//	ptr->supercap_control =  data[6];
//	ptr->trigger_control  =  data[7];
//}

//***************************************************//
//***************************************************//



//****************can_receive_interrupt**************//
//can1_receive_interrupt
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{   
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    if (hcan != &hcan1 || HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK ||
        rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA)
        return;
    switch (rx_header.StdId)
    {
		case CAN_COMMUNICATION_ID:
		{
			get_communication_data(&Communication_rx,rx_data);
			break;
		}
			case 	CAN_CHASSIS_DATA_ID :
		{
			 get_chassis_data(&Chassis_data_rx,rx_data);
		   break;
		}
        case CAN_FRICTION_COMMAND_ID:
            if(rx_header.DLC==5U && rx_data[0]==FRICTION_PROTOCOL_VERSION &&
               rx_data[1]<=1U && (rx_data[2]==VT03_MODE_C || rx_data[2]==VT03_MODE_N || rx_data[2]==VT03_MODE_S))
            {
                friction_command_tick=HAL_GetTick();friction_command_enabled=rx_data[1];
                friction_command_mode=rx_data[2];
                friction_command_token=(uint16_t)rx_data[3]|((uint16_t)rx_data[4]<<8);
                friction_command_generation=get_remote_control_point()->generation;
                friction_command_seen=1U;
            }
            else friction_command_seen=0U;
            break;
        case CAN_VEHICLE_STATE_ID:
            if(rx_header.DLC==4U && rx_data[0]==VEHICLE_STATE_PROTOCOL_VERSION &&
               rx_data[1]<=VEHICLE_FAULT)
            {
                chassis_vehicle_tick=HAL_GetTick();
                chassis_vehicle_state=rx_data[1];
                chassis_vehicle_seen=1U;
            }
            else chassis_vehicle_seen=0U;
            break;
        case 0x44EU:
            if(rx_header.IDE==CAN_ID_STD && rx_header.RTR==CAN_RTR_DATA && rx_header.DLC==2U && rx_data[0]==1U){
                match_yaw_flags=rx_data[1];match_yaw_tick=HAL_GetTick();
            }else match_yaw_flags=0U;
            break;
        case CAN_YAW_STATUS_ID:
            if (rx_header.IDE==CAN_ID_STD && rx_header.RTR==CAN_RTR_DATA &&
                (rx_header.DLC==3 || (rx_header.DLC==6 && rx_data[5]<=1U)))
            {
                chassis_yaw_rate_mrad_s = (int16_t)(((uint16_t)rx_data[1] << 8) | rx_data[2]);
                chassis_yaw_status_tick = HAL_GetTick();
                chassis_yaw_enabled = (rx_data[0] == 1U);
                chassis_body_rate_valid=rx_header.DLC==6 && rx_data[5];
                chassis_body_rate_mrad_s=rx_header.DLC==6?(int16_t)(((uint16_t)rx_data[3]<<8)|rx_data[4]):0;
            }
            break;
        default:
        {
            break;
        }
    }
}

//can2_receive_interrupt
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    if(hcan!=&hcan2 || HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO1,&rx_header,rx_data)!=HAL_OK ||
       rx_header.IDE!=CAN_ID_STD || rx_header.RTR!=CAN_RTR_DATA || rx_header.DLC!=8U)return;

    switch (rx_header.StdId)
    {				
		case CAN_3508_M1_ID:	
        {
            get_motor_measure(&motor_shoot_3508[0], rx_data);
            friction_filtered_rpm[0]=0.15f*friction_filtered_rpm[0]+0.85f*motor_shoot_3508[0].speed_rpm;
            friction_filtered_current[0]=0.1f*friction_filtered_current[0]+0.9f*motor_shoot_3508[0].given_current;
            friction_feedback_tick[0]=HAL_GetTick();++friction_feedback_count[0];
            break;
        }
		case CAN_3508_M2_ID:	
        {
            get_motor_measure(&motor_shoot_3508[1], rx_data);
            friction_filtered_rpm[1]=0.15f*friction_filtered_rpm[1]+0.85f*motor_shoot_3508[1].speed_rpm;
            friction_filtered_current[1]=0.1f*friction_filtered_current[1]+0.9f*motor_shoot_3508[1].given_current;
            friction_feedback_tick[1]=HAL_GetTick();++friction_feedback_count[1];
            break;
        }
        case CAN_4310P_ID:
            /* Header/DLC validated above; register replies never authorize torque. */
            PitchManualReceive(HAL_GetTick(),rx_data);
            if((rx_data[0]&15U)==DM_PITCH_4310_CAN_ID &&
               !(rx_data[0]==DM_PITCH_4310_CAN_ID && rx_data[1]==0U &&
                 (rx_data[2]==0x33U || rx_data[2]==0x55U || rx_data[2]==0xAAU)))
                get_DM4310_feedback(&DM4310P,rx_data);
            break;
        case CAN_4340P_ID:
            /* Header/DLC checked above. Parameter responses never become motion
               feedback or satisfy the enabled-feedback handshake. */
            if(LiftProbeReceive(HAL_GetTick(),rx_data) && lift_probe_debug.ranges_valid)
                get_DM4340_feedback(&DM4340P,rx_data);
            break;
default:
        {
            break;
        }
    }
}
//***************************************************//
//***************************************************//


//****************can_send data**********************//


//控制两个3508轮电机
void CAN_cmd_gimbal_shoot(int16_t motor1, int16_t motor2)
{
    uint32_t mailbox,age;uint16_t token;uint8_t mode;
    CAN_TxHeaderTypeDef header={0};uint8_t data[8]={0};CAN_FrictionFeedback feedback;
    CAN_get_friction_feedback(&feedback);
    if(!CAN_get_friction_command(&token,&mode,&age) || feedback.fresh_mask!=3U)motor1=motor2=0;
    if(motor1>15000)motor1=15000;else if(motor1<-15000)motor1=-15000;
    if(motor2>15000)motor2=15000;else if(motor2<-15000)motor2=-15000;
    header.StdId=0x200U;header.IDE=CAN_ID_STD;header.RTR=CAN_RTR_DATA;header.DLC=8U;
    data[0]=(uint16_t)motor1>>8;data[1]=(uint8_t)motor1;
    data[2]=(uint16_t)motor2>>8;data[3]=(uint8_t)motor2;
    uint32_t primask=__get_PRIMASK();__disable_irq();
    if(HAL_CAN_AddTxMessage(&hcan2,&header,data,&mailbox)==HAL_OK)++friction_debug.tx_ok;
    else ++friction_debug.tx_fail;
    __set_PRIMASK(primask);
}

/* Send one standard CAN frame using HAL's writable mailbox output parameter. */
static HAL_StatusTypeDef DM_SendFrame(CAN_HandleTypeDef *hcan, uint16_t id,
                                      uint8_t *data, uint8_t length)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    if (hcan == NULL || data == NULL || length == 0 || length > 8 || id > 0x7FFU)
        return HAL_ERROR;
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = length;
    uint32_t primask=__get_PRIMASK();__disable_irq();
    HAL_StatusTypeDef result=HAL_CAN_AddTxMessage(hcan,&header,data,&mailbox);
    __set_PRIMASK(primask);return result;
}

static float dm_clamp(float value, float low, float high)
{
    if (!(value == value)) return 0.0f;
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static uint32_t dm_float_to_uint(float value, float low, float high, uint8_t bits)
{
    uint32_t max_value = (1UL << bits) - 1UL;
    value = dm_clamp(value, low, high);
    return (uint32_t)(((value - low) / (high - low)) * (float)max_value);
}

static HAL_StatusTypeDef DM_MIT_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                          float position, float velocity,
                                          float kp, float kd, float torque,
                                          float p_min, float p_max,
                                          float v_min, float v_max,
                                          float t_min, float t_max)
{
    uint8_t data[8];
    uint32_t p, v, kp_raw, kd_raw, t;
    if (kp < 0.0f || kp > 500.0f || kd < 0.0f || kd > 5.0f)
        return HAL_ERROR;
    p = dm_float_to_uint(position, p_min, p_max, 16);
    v = dm_float_to_uint(velocity, v_min, v_max, 12);
    kp_raw = dm_float_to_uint(kp, 0.0f, 500.0f, 12);
    kd_raw = dm_float_to_uint(kd, 0.0f, 5.0f, 12);
    t = dm_float_to_uint(torque, t_min, t_max, 12);
    if(torque<0.0f && t<4095U) {
        float decoded=t_min+t*((t_max-t_min)/4095.0f);
        if(decoded<torque)++t;
    }
    data[0] = (uint8_t)(p >> 8);
    data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4);
    data[3] = (uint8_t)(((v & 0x0FU) << 4) | (kp_raw >> 8));
    data[4] = (uint8_t)kp_raw;
    data[5] = (uint8_t)(kd_raw >> 4);
    data[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) | (t >> 8));
    data[7] = (uint8_t)t;
    return DM_SendFrame(hcan, id, data, 8);
}

HAL_StatusTypeDef DM4310_MIT_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                       float position, float velocity,
                                       float kp, float kd, float torque)
{
    return DM_MIT_CtrlMotor(hcan, id, position, velocity, kp, kd, torque,
                            -12.5f, 12.5f, -30.0f, 30.0f, -10.0f, 10.0f);
}

HAL_StatusTypeDef DM4340_MIT_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                       float position, float velocity,
                                       float kp, float kd, float torque)
{
    return DM_MIT_CtrlMotor(hcan, id, position, velocity, kp, kd, torque,
                            -12.5f, 12.5f, -10.0f, 10.0f, -28.0f, 28.0f);
}

static HAL_StatusTypeDef DM_PosSpeed_CtrlMotor(CAN_HandleTypeDef *hcan,
                                               uint16_t id, float position,
                                               float velocity)
{
    uint8_t data[8];
    uint32_t p, v;
    if (id > 0x6FFU || !(position == position) || !(velocity == velocity))
        return HAL_ERROR;
    memcpy(&p, &position, sizeof(p));
    memcpy(&v, &velocity, sizeof(v));
    data[0] = (uint8_t)p;
    data[1] = (uint8_t)(p >> 8);
    data[2] = (uint8_t)(p >> 16);
    data[3] = (uint8_t)(p >> 24);
    data[4] = (uint8_t)v;
    data[5] = (uint8_t)(v >> 8);
    data[6] = (uint8_t)(v >> 16);
    data[7] = (uint8_t)(v >> 24);
    return DM_SendFrame(hcan, (uint16_t)(0x100U + id), data, 8);
}

HAL_StatusTypeDef DM4310_PosSpeed_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                            float position, float velocity)
{
    return DM_PosSpeed_CtrlMotor(hcan, id, position, velocity);
}

HAL_StatusTypeDef DM4340_PosSpeed_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                            float position, float velocity)
{
    return DM_PosSpeed_CtrlMotor(hcan, id, position, velocity);
}

HAL_StatusTypeDef DM4310_Velocity_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                            float velocity)
{
    uint8_t data[4];
    if (id > 0x5FFU || !(velocity == velocity)) return HAL_ERROR;
    memcpy(data, &velocity, sizeof(velocity));
    return DM_SendFrame(hcan, (uint16_t)(0x200U + id), data, 4);
}

HAL_StatusTypeDef DM_EnableMotor(CAN_HandleTypeDef *hcan, uint16_t id)
{
    static uint8_t enable_data[8] =
        {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    return DM_SendFrame(hcan, id, enable_data, 8);
}

HAL_StatusTypeDef DM_DisableMotor(CAN_HandleTypeDef *hcan, uint16_t id)
{
    static uint8_t disable_data[8] =
        {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    return DM_SendFrame(hcan, id, disable_data, 8);
}

void CAN_send_judgedata(uint8_t designation, uint8_t level, int16_t heat_limit, int16_t current_heat,int16_t shoot_speed)
{   
	  
    uint32_t send_mail_box;
    communication_tx_message.StdId = CAN_COMMUNICATION_ID;
    communication_tx_message.IDE = CAN_ID_STD;
    communication_tx_message.RTR = CAN_RTR_DATA;
    communication_tx_message.DLC = 0x08;
    communication_can_send_data[0] = designation;//red or blue
    communication_can_send_data[1] = level;
    communication_can_send_data[2] = heat_limit >> 8;
    communication_can_send_data[3] = heat_limit;
    communication_can_send_data[4] = current_heat >> 8;
    communication_can_send_data[5] = current_heat;
    communication_can_send_data[6] = shoot_speed >> 8;
    communication_can_send_data[7] = shoot_speed;
    
    HAL_CAN_AddTxMessage(&hcan1, &communication_tx_message, communication_can_send_data, &send_mail_box);
	
}

//发送云台控制指令
void CAN_send_gimbal_controldata(int16_t vx, int16_t vy,int8_t mode,int8_t gimbal_control,int8_t supercap_control,int8_t trigger_control)
{   
	  
    uint32_t send_mail_box;
    gimbal_control_tx_message.StdId = 0x140;
    gimbal_control_tx_message.IDE = CAN_ID_STD;
    gimbal_control_tx_message.RTR = CAN_RTR_DATA;
    gimbal_control_tx_message.DLC = 0x08;
    gimbal_control_can_send_data[0] = vx >> 8;
    gimbal_control_can_send_data[1] = vx;
    gimbal_control_can_send_data[2] = vy >> 8;
    gimbal_control_can_send_data[3] = vy;
    gimbal_control_can_send_data[4] = mode;
    gimbal_control_can_send_data[5] = gimbal_control;
    gimbal_control_can_send_data[6] = supercap_control;
    gimbal_control_can_send_data[7] = trigger_control;
    
    uint32_t primask=__get_PRIMASK();__disable_irq();
    HAL_CAN_AddTxMessage(&hcan1, &gimbal_control_tx_message, gimbal_control_can_send_data, &send_mail_box);
    __set_PRIMASK(primask);
	
}
uint8_t CAN_vehicle_deployed(void)
{
    return lift_recovery_debug.state==VEHICLE_DEPLOYED && !lift_recovery_debug.recovering &&
           chassis_vehicle_seen && chassis_vehicle_state==VEHICLE_DEPLOYED &&
           HAL_GetTick()-chassis_vehicle_tick<VEHICLE_STATE_TIMEOUT_MS;
}

uint8_t CAN_yaw_motor_enabled(void)
{
    return chassis_yaw_enabled &&
           (HAL_GetTick() - chassis_yaw_status_tick) < CAN_YAW_TIMEOUT_MS;
}

float CAN_yaw_motor_rate_rad_s(void)
{
    return CAN_yaw_motor_enabled() ? chassis_yaw_rate_mrad_s * 0.001f : 0.0f;
}

float CAN_yaw_body_rate_rad_s(void)
{
    return chassis_body_rate_valid && HAL_GetTick()-chassis_yaw_status_tick<CAN_YAW_TIMEOUT_MS?
        chassis_body_rate_mrad_s*.001f:0.0f;
}
void CAN_send_yaw_target(uint8_t enabled, int16_t rate_mrad_s)
{
    uint16_t rate=(uint16_t)rate_mrad_s;
    uint8_t data[3]={enabled,(uint8_t)(rate>>8),(uint8_t)rate};
    DM_SendFrame(&hcan1,CAN_YAW_TARGET_ID,data,3U);
}

void CAN_send_friction_status(uint8_t enabled,uint8_t ready,uint8_t fresh_mask,
                              uint16_t token,int16_t rpm1,int16_t rpm2)
{
    uint8_t data[8]={FRICTION_PROTOCOL_VERSION,(uint8_t)(enabled | (ready<<1) | (fresh_mask<<2)),
        (uint8_t)token,(uint8_t)(token>>8),(uint8_t)((uint16_t)rpm1>>8),(uint8_t)rpm1,
        (uint8_t)((uint16_t)rpm2>>8),(uint8_t)rpm2};
    uint32_t primask=__get_PRIMASK();__disable_irq();
    DM_SendFrame(&hcan1,CAN_FRICTION_STATUS_ID,data,8U);
    __set_PRIMASK(primask);
}

/* One fragment per task iteration; retry only while this received frame is fresh. */
void CAN_forward_vt03(void)
{
    static uint8_t frame[21];
    static uint8_t part = 3U;
    static uint8_t sequence;
    static uint32_t received_tick;
    uint8_t data[8];
    if (part < 3U && HAL_GetTick() - received_tick >= 30U)
        part = 3U;
    if (part == 3U)
    {
        if (!remote_control_take_forward_frame(frame, &received_tick))
            return;
        ++sequence;
        part = 0U;
    }
    data[0] = sequence;
    memcpy(data + 1, frame + part * 7U, 7U);
    if (DM_SendFrame(&hcan1, VT03_CAN_FIRST_ID + part, data, 8U) == HAL_OK)
        ++part;
}
