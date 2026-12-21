#include "bsp_led.h"
#include "remote_control.h"
#include "vehicle_mode.h"
#include "chassis_debug_config.h"
#include "match_yaw.h"
#include "yaw_torque_control.h"
#include "yaw_position_feedback.h"
#include "chassis_imu_feedback.h"
/* Rate source:0 unavailable,1 chassis gyro,2 wheel fallback. SI units. */
typedef struct {
    uint32_t tick,source,imu_tick,imu_count,imu_valid,wheel_mask;
    float imu_rate,wheel_rate,selected_rate,world_target,relative_target;
} ChassisBodyRateDebug;
volatile ChassisBodyRateDebug chassis_body_rate_debug;
static YawTorqueControl yaw_torque_control;
static uint32_t yaw_torque_tick;
static uint8_t yaw_folded_hold;
static float yaw_hold_relative;
volatile YawStabilityDebug yaw_stability_debug;
#include "loader_control.h"
extern VehicleControl vehicle_control;
static volatile uint32_t recovery_tick;
static volatile uint8_t recovery_seen,recovery_state,recovery_desired,recovery_error,recovery_flags;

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
#include "main.h"
#include "string.h"
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

//****************数据接收结构体*******************//
 motor_measure_t motor_chassis_3508[4];
volatile CAN_WheelDiagnostic wheel_diagnostic;
uint8_t CAN_wheel_feedback_mask(void)
{
    uint8_t mask = 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < 4U; ++i)
        if (wheel_diagnostic.rx_count[i] &&
            (uint32_t)(now - wheel_diagnostic.last_rx_tick[i]) < CAN_WHEEL_FEEDBACK_TIMEOUT_MS)
            mask |= (uint8_t)(1U << i);
    wheel_diagnostic.fresh_mask = mask;
    __set_PRIMASK(primask);
    return mask;
}
 motor_measure_t motor_chassis_6020[2];
 motor_measure_t motor_trigger_2006;
static volatile uint32_t loader_feedback_count,loader_feedback_tick;
static volatile float loader_filtered_rpm,loader_filtered_current;
void CAN_get_loader_feedback(CAN_LoaderFeedback *out)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();
    out->count=loader_feedback_count;out->tick=loader_feedback_tick;
    out->age_ms=out->count ? (uint32_t)(HAL_GetTick()-out->tick):0xFFFFFFFFU;
    out->rpm=loader_filtered_rpm;out->current=loader_filtered_current;
    out->fresh=out->count && out->age_ms<LOADER_FEEDBACK_TIMEOUT_MS;
    __set_PRIMASK(primask);
}
 SuperCap_rx_t SuperCap_rx;
 CommunicationTypeDef Communication_tx;
 Gimbal_controlTypeDef Gimbal_control_rx;
static volatile CAN_YawDiagnostic yaw_diagnostic;
volatile FrictionLinkDebug friction_link;
/* Anchor once with p_m, then unwrap normal uint16 POS counts at feedback rate. */
volatile YawPositionFeedback yaw_position_debug;
 static volatile float yaw_raw_position_rad;
 static volatile float yaw_position_rad;
 static volatile float yaw_velocity_rad_s;
 static volatile uint8_t yaw_motor_status;
 static volatile uint8_t yaw_feedback_seen;
 static volatile uint32_t yaw_feedback_tick;
 static volatile uint8_t yaw_target_enabled;
 static volatile int16_t yaw_target_rate_mrad_s;
 static volatile uint32_t yaw_target_tick;
static volatile int16_t yaw_world_rate_mrad_s;
static volatile uint8_t yaw_world_rate_valid;
 volatile uint32_t gimbal_control_tick;
 volatile uint8_t gimbal_control_seen;
 Chassis_dataTypeDef Chassis_data_tx;
//***************************************************//
//***************************************************//


//****************数据发送结构体*******************//
 CAN_TxHeaderTypeDef  chassis_travel_tx_message;
 uint8_t              chassis_travel_can_send_data[8];
 CAN_TxHeaderTypeDef  chassis_steer_tx_message;
 uint8_t              chassis_steer_can_send_data[8];
 CAN_TxHeaderTypeDef  trigger_2006_tx_message;
 uint8_t              trigger_2006_tx_can_send_data[8];
 CAN_TxHeaderTypeDef  chassis_tx_message;
 uint8_t              chassis_can_send_data[8];  
 CAN_TxHeaderTypeDef  SuperCap_tx_message;
 uint8_t              SuperCap_can_send_data[8];  
 CAN_TxHeaderTypeDef  communication_tx_message;
 uint8_t              communication_can_send_data[8];
 CAN_TxHeaderTypeDef  chassis_data_tx_message;
 uint8_t              chassis_data_can_send_data[8];
 CAN_TxHeaderTypeDef  velocity_tx_message;
 uint8_t              velocity_can_send_data[8];
 
//***************************************************//
//***************************************************//
 
 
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
				(ptr)->total_ecd_out_3508 = ((ptr)->round_cnt * 8192 + (ptr)->ecd - (ptr)->offset_ecd) * 17.0f / 268.0f;   \
				(ptr)->total_ecd_out_6020 = (ptr)->total_ecd;												\
				(ptr)->pingdong_ecd = (ptr)->round_cnt * 8192 + (ptr)->ecd;   				\
        (ptr)->ang_6020 = (ptr)->ecd*0.0439453125f;		\
}
#define DM4310_POSITION_MAX_RAD 12.5f
#define DM4310_VELOCITY_MAX_RAD_S 30.0f
#define DM_YAW_DAMPING 1.0f

static void get_yaw_feedback(const uint8_t *data)
{
    uint32_t now=HAL_GetTick();
    uint8_t status=data[0]>>4;
    if(!yaw_feedback_seen || (uint32_t)(now-yaw_feedback_tick)>=CAN_YAW_TIMEOUT_MS ||
       status!=yaw_motor_status)YawPositionInvalidate(&yaw_position_debug);
    uint16_t position = ((uint16_t)data[1] << 8) | data[2];
    uint16_t velocity = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    YawPositionObserve(&yaw_position_debug,now,position);
    if(YawPositionFresh(&yaw_position_debug,now))yaw_position_rad=yaw_position_debug.single_rad;
    yaw_raw_position_rad = position * (2.0f * DM4310_POSITION_MAX_RAD / 65535.0f) -
                       DM4310_POSITION_MAX_RAD;
    yaw_velocity_rad_s = velocity * (2.0f * DM4310_VELOCITY_MAX_RAD_S / 4095.0f) -
                         DM4310_VELOCITY_MAX_RAD_S;
    yaw_motor_status = data[0] >> 4;
    yaw_feedback_tick = HAL_GetTick();
    yaw_feedback_seen = 1U;
    ++yaw_diagnostic.feedback_count;
    memcpy((void *)yaw_diagnostic.feedback_data, data, 8U);
}

static uint8_t yaw_feedback_fresh(void)
{
    return yaw_feedback_seen && (HAL_GetTick() - yaw_feedback_tick) < CAN_YAW_TIMEOUT_MS;
}

uint8_t CAN_yaw_get_feedback(float *position_rad, float *velocity_rad_s)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();
    uint8_t ready=yaw_feedback_fresh() && yaw_motor_status==1U &&
        YawPositionFresh(&yaw_position_debug,HAL_GetTick());
    if(ready){
        *position_rad=DM_YAW_DIRECTION*MatchYawWrap(yaw_position_rad-DM_YAW_ZERO_RAD);
        *velocity_rad_s=DM_YAW_DIRECTION*yaw_velocity_rad_s;
    }
    __set_PRIMASK(primask);
    return ready;
}

//read supercap data 	
void get_SuperCap_measure(SuperCap_rx_t* ptr, uint8_t *data)
{
	ptr->errorCode = data[0];
	memcpy(&ptr->chassisPower,&data[1], sizeof(float));
	ptr->chassisPowerLimit = (uint16_t)(data[6]<<8 | data[7]);
	ptr->capEnergy = data[7];	
}

//read communication data 
void get_communication_data(CommunicationTypeDef* ptr, uint8_t *data)
{
  ptr->designation  = data[0];
  ptr->level        = data[1];
  ptr->heat_limit   = ((int16_t)data[2] << 8) | data[3];
  ptr->current_heat = ((int16_t)data[4] << 8) | data[5];
  ptr->shoot_speed  = ((int16_t)data[6] << 8) | data[7];
}


//read gimbal_control data 
void get_gimbal_control_data(Gimbal_controlTypeDef* ptr, uint8_t *data)
{ 
	ptr->vx =  ((int16_t)data[0] << 8 | data[1]);
  ptr->vy =  ((int16_t)data[2] << 8 | data[3]);
  ptr->mode             =  data[4];
  ptr->gimbal_control   =  data[5];
	ptr->supercap_control =  data[6];
	ptr->trigger_control  =  data[7];
}
//read chassis data 
void get_chassis_data(Chassis_dataTypeDef* ptr, uint8_t *data)
{ 
	ptr->PIDwv_out =  ((int16_t)data[0] << 8 | data[1]);
  ptr->PIDspin_out =  ((int16_t)data[2] << 8 | data[3]);
}
//***************************************************//
//***************************************************//



//****************can_receive_interrupt**************//
//can1_receive_interrupt
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{   
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    if (hcan != &hcan1 || HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
        return;
    switch (rx_header.StdId)
    {
        case CAN_VEHICLE_RECOVERY_ID:
            if(rx_header.IDE==CAN_ID_STD && rx_header.RTR==CAN_RTR_DATA && ((rx_header.DLC==5U && rx_data[0]==VEHICLE_RECOVERY_PROTOCOL_VERSION &&
                 (rx_data[4]&~VEHICLE_RECOVERY_LOWER_FIRST)==0U &&
                 (!rx_data[4] || (rx_data[1]==VEHICLE_RISING && rx_data[2]==VEHICLE_DEPLOYED))) ||
                (rx_header.DLC==4U && rx_data[0]==2U)) && rx_data[1]<=VEHICLE_FAULT &&
               (rx_data[2]==VEHICLE_FOLDED || rx_data[2]==VEHICLE_DEPLOYED) &&
               (rx_data[1]==VEHICLE_FAULT ||
                (rx_data[2]==VEHICLE_FOLDED && (rx_data[1]==VEHICLE_FOLDED || rx_data[1]==VEHICLE_LOWERING)) ||
                (rx_data[2]==VEHICLE_DEPLOYED && (rx_data[1]==VEHICLE_DEPLOYED || rx_data[1]==VEHICLE_RISING)))) {
                recovery_tick=HAL_GetTick();recovery_state=rx_data[1];
                recovery_desired=rx_data[2];recovery_error=rx_data[3];
                recovery_flags=rx_header.DLC==5U?rx_data[4]:0U;recovery_seen=1U;
            } else recovery_seen=0U;
            break;
        case VT03_CAN_FIRST_ID:
        case VT03_CAN_FIRST_ID + 1U:
        case VT03_CAN_FIRST_ID + 2U:
            if (rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA)
                remote_control_receive_can((uint16_t)rx_header.StdId, rx_data, rx_header.DLC);
            break;
        case CAN_VELOCITY_ID:
		{
			// get_velocity_data(&Velocity_rx,rx_data);
			 break;
		}
		
		   case CAN_GIMBAL_CONTROL_ID:
		{
			 if (rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA && rx_header.DLC == 8)
             {
                 get_gimbal_control_data(&Gimbal_control_rx,rx_data);
                 gimbal_control_tick = HAL_GetTick();
                 gimbal_control_seen = 1;
                 if (Gimbal_control_rx.mode >= 1U && Gimbal_control_rx.mode <= 3U)
                     receive_led_mark();
             }
		   break;
		}
        case CAN_FRICTION_STATUS_ID:
            if(rx_header.IDE==CAN_ID_STD && rx_header.RTR==CAN_RTR_DATA &&
               rx_header.DLC==8U && rx_data[0]==FRICTION_PROTOCOL_VERSION &&
               (rx_data[1]&0xF0U)==0U &&
               (((uint16_t)rx_data[2]|((uint16_t)rx_data[3]<<8))==friction_link.token))
            {
                friction_link.tick=HAL_GetTick();friction_link.flags=rx_data[1];
                friction_link.rpm[0]=(int16_t)(((uint16_t)rx_data[4]<<8)|rx_data[5]);
                friction_link.rpm[1]=(int16_t)(((uint16_t)rx_data[6]<<8)|rx_data[7]);
            }
            break;
        case CAN_YAW_TARGET_ID:
            if (rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA &&
                (rx_header.DLC == 3 || rx_header.DLC == 8) && rx_data[0] <= 1U)
            {
                int16_t rate = (int16_t)(((uint16_t)rx_data[1] << 8) | rx_data[2]);
                int16_t measured=rx_header.DLC==8?(int16_t)(((uint16_t)rx_data[3]<<8)|rx_data[4]):0;
                uint8_t frame_valid=rx_header.DLC==3 || (rx_data[7]==2U && rx_data[5]<=1U &&
                    measured>=-20000 && measured<=20000);
                if (frame_valid && rate >= -CAN_YAW_RATE_MAX_MRAD_S && rate <= CAN_YAW_RATE_MAX_MRAD_S)
                {
                    yaw_target_rate_mrad_s = rate;
                    yaw_world_rate_mrad_s=measured;
                    yaw_world_rate_valid=rx_header.DLC==8 && rx_data[5];
                    yaw_target_tick = HAL_GetTick();
                    yaw_target_enabled = rx_data[0];
                    ++yaw_diagnostic.target_count;
                    if (yaw_target_enabled)
                        receive_led_mark();
                }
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
    if (hcan != &hcan2 || HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data) != HAL_OK)
        return;

    ++yaw_diagnostic.can2_rx;
    yaw_diagnostic.last_rx_id = rx_header.IDE == CAN_ID_STD ? rx_header.StdId : rx_header.ExtId;
    yaw_diagnostic.last_rx_dlc = rx_header.DLC;
    if (rx_header.IDE == CAN_ID_STD && rx_header.StdId == DM_YAW_4310_MASTER_ID)
    {
        ++yaw_diagnostic.rx13;
        if (rx_header.RTR != CAN_RTR_DATA || rx_header.DLC != 8U ||
            (rx_data[0] & 0x0FU) != DM_YAW_4310_CAN_ID)
            ++yaw_diagnostic.bad13;
    }
    if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA || rx_header.DLC != 8U)
        return;
    switch (rx_header.StdId)
    {				

        case DM_YAW_4310_MASTER_ID:
            /* Register replies share Master ID but are NOT MIT status frames. */
            if(YawPositionReceive(&yaw_position_debug,HAL_GetTick(),DM_YAW_4310_CAN_ID,rx_data)){
                if(YawPositionFresh(&yaw_position_debug,HAL_GetTick()))
                    yaw_position_rad=yaw_position_debug.single_rad;
                break;
            }
            if (rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA &&
                rx_header.DLC == 8 && (rx_data[0] & 0x0FU) == DM_YAW_4310_CAN_ID)
                get_yaw_feedback(rx_data);
            break;
        case CAN_3508_M1_ID:	
        {
            get_motor_measure(&motor_chassis_3508[0], rx_data);
            wheel_diagnostic.last_rx_tick[0] = HAL_GetTick();
            ++wheel_diagnostic.rx_count[0];
            break;
        }
		case CAN_3508_M2_ID:	
        {
            get_motor_measure(&motor_chassis_3508[1], rx_data);
            wheel_diagnostic.last_rx_tick[1] = HAL_GetTick();
            ++wheel_diagnostic.rx_count[1];
            break;
        }
		case CAN_3508_M3_ID:
        {
            get_motor_measure(&motor_chassis_3508[2], rx_data);
            wheel_diagnostic.last_rx_tick[2] = HAL_GetTick();
            ++wheel_diagnostic.rx_count[2];
            break;
        }
        case CAN_3508_M4_ID:
        {
            get_motor_measure(&motor_chassis_3508[3], rx_data);
            wheel_diagnostic.last_rx_tick[3] = HAL_GetTick();
            ++wheel_diagnostic.rx_count[3];
            break;
        }
		case CAN_6020_M2_ID:	
        {
            get_motor_measure(&motor_chassis_6020[1], rx_data);
            break;
        }
		case M2006_ID:	
    {
       get_motor_measure(&motor_trigger_2006, rx_data);
       /* Reference motor decoder EMA, updated once per feedback frame. */
       loader_filtered_rpm=0.15f*loader_filtered_rpm+0.85f*motor_trigger_2006.speed_rpm;
       loader_filtered_current=0.1f*loader_filtered_current+0.9f*motor_trigger_2006.given_current;
       loader_feedback_tick=HAL_GetTick();++loader_feedback_count;
       break;
    }
		case CAN_SUPERCAP_RX_ID:
		{
			get_SuperCap_measure(&SuperCap_rx,rx_data);
			break;
		}				
        default:
        {
            break;
        }
    }
}
//***************************************************//
//***************************************************//


//****************can_send data**********************//

/* Serialize mailbox selection. Reserve one free CAN2 mailbox for Yaw.
   Lower-priority periodic frames get a fresh opportunity next task iteration. */
static HAL_StatusTypeDef can2_send_periodic(CAN_TxHeaderTypeDef *header,
                                          uint8_t *data, uint32_t *mailbox)
{
    uint32_t primask = __get_PRIMASK();
    HAL_StatusTypeDef result = HAL_BUSY;
    __disable_irq();
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 1U)
        result = HAL_CAN_AddTxMessage(&hcan2, header, data, mailbox);
    else
        ++yaw_diagnostic.periodic_deferred;
    __set_PRIMASK(primask);
    return result;
}

void CAN_cmd_chassis_reset_ID(void)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = 0x700;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = 0;
    chassis_can_send_data[1] = 0;
    chassis_can_send_data[2] = 0;
    chassis_can_send_data[3] = 0;
    chassis_can_send_data[4] = 0;
    chassis_can_send_data[5] = 0;
    chassis_can_send_data[6] = 0;
    chassis_can_send_data[7] = 0;

    can2_send_periodic(&chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

//控制两个3508轮电机
void CAN_cmd_chassis_travel(int16_t motor1, int16_t motor2)
{   
    uint32_t send_mail_box;
    chassis_travel_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    chassis_travel_tx_message.IDE = CAN_ID_STD;
    chassis_travel_tx_message.RTR = CAN_RTR_DATA;
    chassis_travel_tx_message.DLC = 0x08;
    chassis_travel_can_send_data[0] = motor1 >> 8;
    chassis_travel_can_send_data[1] = motor1;
    chassis_travel_can_send_data[2] = motor2 >> 8;
    chassis_travel_can_send_data[3] = motor2;

    can2_send_periodic(&chassis_travel_tx_message, chassis_travel_can_send_data, &send_mail_box);
	  
}

//控制两个6020舵电机
void CAN_cmd_chassis_steer(int16_t motor1, int16_t motor2)
{   
    uint32_t send_mail_box;
    chassis_steer_tx_message.StdId = 0x1FE ;
    chassis_steer_tx_message.IDE = CAN_ID_STD;
    chassis_steer_tx_message.RTR = CAN_RTR_DATA;
    chassis_steer_tx_message.DLC = 0x08;
	  chassis_steer_can_send_data[0] = (motor1 >> 8);
    chassis_steer_can_send_data[1] = motor1;
    chassis_steer_can_send_data[2] = (motor2 >> 8);
    chassis_steer_can_send_data[3] = motor2;
	
    can2_send_periodic(&chassis_steer_tx_message, chassis_steer_can_send_data, &send_mail_box);
}

//控制拨盘电机
/* The chassis task is the sole sender of both motor group frames. */
static volatile int16_t trigger_current;
static volatile uint32_t trigger_command_tick,trigger_generation;
void CAN_cmd_trigger_2006(int16_t motor)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();
    trigger_current=motor>5000?5000:(motor<-5000?-5000:motor);
    trigger_command_tick=HAL_GetTick();
    trigger_generation=get_remote_control_point()->generation;
    __set_PRIMASK(primask);
}
static int16_t loader_current_for_frame(void)
{
    CAN_LoaderFeedback feedback;
    CAN_get_loader_feedback(&feedback);
    uint32_t primask=__get_PRIMASK();__disable_irq();
    int16_t current=0;
    if(remote_control_active() && CAN_friction_ready() && feedback.fresh &&
       (uint32_t)(HAL_GetTick()-trigger_command_tick)<LOADER_COMMAND_TIMEOUT_MS &&
       trigger_generation==get_remote_control_point()->generation)
        current=trigger_current;
    __set_PRIMASK(primask);
    return current;
}
void CAN_cmd_omni(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    static uint8_t next_group = 1U;
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[2][8] = {{0}};
    uint32_t mailbox;
    uint8_t fresh = CAN_wheel_feedback_mask();
    uint8_t active = remote_control_active();
    int16_t trigger = active ? loader_current_for_frame() : 0;
    if (!active || !(fresh & 1U)) m1 = 0;
    if (!active || !(fresh & 2U)) m2 = 0;
    if (!active || !(fresh & 4U)) m3 = 0;
    if (!active || !(fresh & 8U)) m4 = 0;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8;
    data[0][0] = m1 >> 8; data[0][1] = m1;
    data[0][2] = m2 >> 8; data[0][3] = m2;
    data[0][4] = trigger >> 8; data[0][5] = trigger;
    data[0][6] = m3 >> 8; data[0][7] = m3;
    data[1][0] = m4 >> 8; data[1][1] = m4;
    /* Retry the unsent group FIRST next iteration, always using NEW currents.
       One available periodic slot can no longer starve ID5 or its stop frame. */
    for (unsigned attempt = 0; attempt < 2U; ++attempt)
    {
        uint8_t group = next_group;
        header.StdId = group ? 0x1FFU : 0x200U;
        if (can2_send_periodic(&header, data[group], &mailbox) != HAL_OK)
        {
            ++wheel_diagnostic.tx_deferred[group];
            break;
        }
        ++wheel_diagnostic.tx_ok[group];
        next_group ^= 1U;
    }
}

//send data to supercap控制功率控制板，超电充放电
void CAN_cmd_supercap(uint8_t status, uint16_t feedbackRefereePowerLimit, uint16_t feedbackRefereeEnergyBuffer)
{
    static uint32_t last_send;
    uint32_t send_mail_box;
    uint32_t now = HAL_GetTick();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* Best-effort 50Hz; never take either motor group's reserved capacity. */
    if ((uint32_t)(now - last_send) < 20U ||
        HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) < 3U)
    {
        __set_PRIMASK(primask);
        return;
    }
    SuperCap_tx_message.StdId =   CAN_SUPERCAP_TX_ID;
    SuperCap_tx_message.IDE = CAN_ID_STD;
    SuperCap_tx_message.RTR = CAN_RTR_DATA;
    SuperCap_tx_message.DLC = 0x08;
    SuperCap_can_send_data[0] = status;
    SuperCap_can_send_data[1] = feedbackRefereePowerLimit;
    SuperCap_can_send_data[2] = feedbackRefereePowerLimit >> 8;
    SuperCap_can_send_data[3] = feedbackRefereeEnergyBuffer;
    SuperCap_can_send_data[4] = feedbackRefereeEnergyBuffer >> 8;
    SuperCap_can_send_data[5] = 0;
    SuperCap_can_send_data[6] = 0;
    SuperCap_can_send_data[7] = 0;
	  
    if (can2_send_periodic(&SuperCap_tx_message, SuperCap_can_send_data, &send_mail_box) == HAL_OK)
        last_send = now;
    __set_PRIMASK(primask);
}

//发送裁判系统数据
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
//发送底盘数据
void CAN_send_chassisdata(int16_t Pid_Vw_V,int16_t Pid_Spin_V)
{   
	  
    uint32_t send_mail_box;
    chassis_data_tx_message.StdId = CAN_CHASSIS_DATA_ID;
    chassis_data_tx_message.IDE = CAN_ID_STD;
    chassis_data_tx_message.RTR = CAN_RTR_DATA;
    chassis_data_tx_message.DLC = 0x08;
    chassis_data_can_send_data[0] = Pid_Vw_V>> 8;
    chassis_data_can_send_data[1] = Pid_Vw_V;
    chassis_data_can_send_data[2] = Pid_Spin_V>> 8;
    chassis_data_can_send_data[3] = Pid_Spin_V;
    chassis_data_can_send_data[4] = 0;
    chassis_data_can_send_data[5] = 0;
    chassis_data_can_send_data[6] = 0;
    chassis_data_can_send_data[7] = 0;
    
    HAL_CAN_AddTxMessage(&hcan1, &chassis_data_tx_message, chassis_data_can_send_data, &send_mail_box);
	
}

uint8_t CAN_friction_ready(void)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();
    friction_link.age_ms=(uint32_t)(HAL_GetTick()-friction_link.tick);
    friction_link.fresh=friction_link.flags && friction_link.age_ms<FRICTION_LINK_TIMEOUT_MS;
    friction_link.ready=remote_control_active() && friction_link.enabled &&
        friction_link.rc_generation==get_remote_control_point()->generation &&
        friction_link.fresh && friction_link.flags==15U;
    uint8_t ready=friction_link.ready;
    __set_PRIMASK(primask);return ready;
}

void CAN_service_friction(void)
{
    static uint32_t last_send;
    const RC_ctrl_t *rc=get_remote_control_point();
    uint32_t now=HAL_GetTick();
    uint8_t enabled=remote_control_active() && loader_control.enabled;
    uint8_t mode=rc->mode;
    if(enabled!=friction_link.enabled || mode!=friction_link.mode ||
       rc->generation!=friction_link.rc_generation)
    {
        ++friction_link.token;friction_link.flags=friction_link.ready=0U;
        friction_link.enabled=enabled;friction_link.mode=mode;
        friction_link.rc_generation=rc->generation;
    }
    if(now-last_send<10U)return;
    CAN_TxHeaderTypeDef header={0};uint32_t mailbox;
    uint8_t data[5]={FRICTION_PROTOCOL_VERSION,enabled,mode,
        (uint8_t)friction_link.token,(uint8_t)(friction_link.token>>8)};
    header.StdId=CAN_FRICTION_COMMAND_ID;header.IDE=CAN_ID_STD;
    header.RTR=CAN_RTR_DATA;header.DLC=5U;
    uint32_t primask=__get_PRIMASK();__disable_irq();
    if(HAL_CAN_AddTxMessage(&hcan1,&header,data,&mailbox)==HAL_OK)
        {last_send=now;++friction_link.tx_ok;}
    else ++friction_link.tx_fail;
    __set_PRIMASK(primask);
}

void CAN_apply_lift_recovery(void)
{
    uint32_t irq=__get_PRIMASK();__disable_irq();
    /* Wheel-only mode deliberately ignores lift completion, not RC validity. */
    if(CHASSIS_ONLY_DEBUG) {
        vehicle_control.state=VEHICLE_FOLDED;
        vehicle_control.requested_state=VEHICLE_FOLDED;
        vehicle_control.blocked_reason=0U;
    } else {
    uint8_t live=recovery_seen && HAL_GetTick()-recovery_tick<VEHICLE_STATE_TIMEOUT_MS;
    vehicle_control.state=live?recovery_state:VEHICLE_FAULT;
    vehicle_control.requested_state=live?recovery_desired:VEHICLE_FOLDED;
    vehicle_control.blocked_reason=live?recovery_error:3U;
    }
    __set_PRIMASK(irq);
}

void CAN_service_vehicle(void)
{
    static uint32_t last_send;
    uint32_t now=HAL_GetTick();
    CAN_TxHeaderTypeDef header={0};
    uint32_t mailbox;
    uint8_t data[4]={VEHICLE_STATE_PROTOCOL_VERSION,vehicle_control.state,
        vehicle_control.requested_state,vehicle_control.blocked_reason};
    if(now-last_send<20U)return;
    header.StdId=CAN_VEHICLE_STATE_ID;header.IDE=CAN_ID_STD;
    header.RTR=CAN_RTR_DATA;header.DLC=4U;
    uint32_t primask=__get_PRIMASK();
    __disable_irq();
    if(HAL_CAN_AddTxMessage(&hcan1,&header,data,&mailbox)==HAL_OK)last_send=now;
    __set_PRIMASK(primask);
}

static HAL_StatusTypeDef yaw_send_frame(CAN_HandleTypeDef *bus, uint16_t id,
                                       uint8_t *data, uint8_t length)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = length;
    uint32_t primask = __get_PRIMASK();
    HAL_StatusTypeDef result;
    __disable_irq();
    result = HAL_CAN_AddTxMessage(bus, &header, data, &mailbox);
    __set_PRIMASK(primask);
    if (bus == &hcan2)
    {
        uint8_t ok = (result == HAL_OK);
        yaw_diagnostic.last_tx_result = result;
        if (id == 0x7FFU)
        {
            if (ok) ++yaw_diagnostic.query_ok; else ++yaw_diagnostic.query_fail;
        }
        else if (id == DM_YAW_4310_CAN_ID && data[0] == 0xFFU && data[7] == 0xFCU)
        {
            if (ok) ++yaw_diagnostic.enable_ok; else ++yaw_diagnostic.enable_fail;
        }
        else if (id == DM_YAW_4310_CAN_ID && data[0] == 0xFFU && data[7] == 0xFDU)
        {
            if (ok) ++yaw_diagnostic.disable_ok; else ++yaw_diagnostic.disable_fail;
        }
        else
        {
            if (ok) ++yaw_diagnostic.mit_ok; else ++yaw_diagnostic.mit_fail;
        }
    }
    return result;
}

static HAL_StatusTypeDef yaw_send_mode_command(uint8_t command)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, command};
    return yaw_send_frame(&hcan2, DM_YAW_4310_CAN_ID, data, sizeof(data));
}

/* Low-priority read-only position query, after each cycle's motor command. */
static void yaw_service_position(uint32_t now)
{
    uint32_t primask=__get_PRIMASK();__disable_irq();
    if(YawPositionQueryDue(&yaw_position_debug,now)){
        uint8_t data[4]={DM_YAW_4310_CAN_ID,0U,0x33U,YAW_POSITION_REGISTER};
        YawPositionBeginQuery(&yaw_position_debug,now);
        if(yaw_send_frame(&hcan2,0x7FFU,data,4U)!=HAL_OK)
            YawPositionTxFailed(&yaw_position_debug);
    }
    __set_PRIMASK(primask);
}

static void yaw_send_mit_velocity(int16_t rate_mrad_s)
{
    uint32_t now=HAL_GetTick();
    float dt=yaw_torque_tick?fminf(.020f,(now-yaw_torque_tick)*.001f):.004f;
    yaw_torque_tick=now;
    float torque=(yaw_folded_hold==1U?
        YawFoldedHoldStep(&yaw_torque_control,yaw_hold_relative,DM_YAW_DIRECTION*yaw_velocity_rad_s,dt):
        YawTorqueStep(&yaw_torque_control,rate_mrad_s*.001f,DM_YAW_DIRECTION*yaw_velocity_rad_s,dt))*DM_YAW_DIRECTION;
    torque=YawTorqueClamp(torque,yaw_folded_hold?YAW_FOLDED_TORQUE_LIMIT_NM:YAW_TORQUE_LIMIT_NM);
    /* MIT pure torque; zero Kp/Kd prevents bypassing the application3Nm cap.
       J4310P protocol torque range remains +/-10Nm, not +/-3Nm. */
    float scaled=(torque+10.0f)*(4095.0f/20.0f);
    uint16_t t=(uint16_t)(torque<0?ceilf(scaled):floorf(scaled));
    uint8_t data[8]={0x7F,0xFF,0x7F,0xF0,0,0,(uint8_t)(t>>8),(uint8_t)t};
    /* One missed enqueue is not a new controller/mode: retain its load integral.
       Feedback/RC watchdogs still stop genuine outages. */
    yaw_send_frame(&hcan2,DM_YAW_4310_CAN_ID,data,8U);
}

/* 0 idle, 1 FC sent/waiting, 2 enabled feedback seen, 3 feedback timeout. */
static uint8_t yaw_enable_phase;
static uint32_t yaw_enable_first_tick;
static uint32_t yaw_recovery_tick;

static float match_body_rate(void)
{
    ChassisImuFeedback imu=ChassisImuRead();uint32_t now=HAL_GetTick();
    uint8_t mask=CAN_wheel_feedback_mask(),ready=ChassisImuFresh(&imu,now);
    float wheel=0.0f;
    if(mask==15U) {
        for(unsigned i=0;i<4U;++i)wheel+=motor_chassis_3508[i].speed_rpm;
        wheel*=CHASSIS_WHEEL_BODY_RATE_SIGN*.25f*(6.28318530718f/60.0f)*CONTROL_WHEEL_RADIUS_MM/
            (CONTROL_GEAR_RATIO*CONTROL_ARM_MM);
    }
    /* Raw timestamped gyro avoids adding the 20Hz display-filter lag to feedforward. */
    float fast=CHASSIS_IMU_RATE_SIGN*imu.gyro[CHASSIS_IMU_RATE_AXIS];
    float selected=ready?fast:wheel;
    chassis_body_rate_debug.tick=now;chassis_body_rate_debug.source=ready?1U:(mask==15U?2U:0U);
    chassis_body_rate_debug.imu_tick=imu.tick;chassis_body_rate_debug.imu_count=imu.count;
    chassis_body_rate_debug.imu_valid=ready;chassis_body_rate_debug.wheel_mask=mask;
    chassis_body_rate_debug.imu_rate=fast;chassis_body_rate_debug.wheel_rate=wheel;
    chassis_body_rate_debug.selected_rate=selected;
    return selected;
}
static uint8_t match_wheels_stopped(void)
{
    ChassisImuFeedback imu=ChassisImuRead();
    if(ChassisImuFresh(&imu,HAL_GetTick()) && fabsf(imu.rate)>MATCH_BODY_STOP_RATE)return 0U;
    if(CAN_wheel_feedback_mask()!=15U)return 0U;
    for(unsigned i=0;i<4U;++i)if(fabsf(motor_chassis_3508[i].speed_rpm)>100.0f)return 0U;
    return 1U;
}
void CAN_service_yaw(void)
{
    static uint32_t service_tick;
    static uint32_t enable_tick;
    static uint8_t may_be_enabled;
    static uint8_t disable_sent,restore_hold_captured;
    static float restore_hold_position;
    uint8_t fresh;
    uint8_t enabled_target;
    uint8_t motor_status;
    uint32_t feedback_tick;
    uint32_t primask;
    uint32_t now = HAL_GetTick();

    if (now - service_tick < 4U)
        return;
    if(service_tick && now-service_tick>yaw_diagnostic.max_service_gap)
        yaw_diagnostic.max_service_gap=now-service_tick;
    service_tick = now;

    primask = __get_PRIMASK();
    __disable_irq();
    /* RX may preempt between the task timestamp and this snapshot. Read the
       clock AFTER masking IRQs: unsigned age must not see a future RX tick. */
    now = HAL_GetTick();
    fresh = yaw_feedback_fresh();
    feedback_tick = yaw_feedback_tick;
    motor_status = yaw_motor_status;
    if(!fresh && yaw_position_debug.valid)YawPositionInvalidate(&yaw_position_debug);
    uint8_t position_ready=YawPositionFresh(&yaw_position_debug,now);
    float position_snapshot=yaw_position_rad;
    float measured_world=yaw_world_rate_mrad_s*.001f;
    uint8_t measured_world_valid=yaw_world_rate_valid && now-yaw_target_tick<CAN_YAW_TIMEOUT_MS;
    uint8_t peer_live=recovery_seen && now-recovery_tick<VEHICLE_STATE_TIMEOUT_MS;
    enabled_target = MATCH_YAW_CALIBRATED && peer_live && remote_control_active() &&
        (vehicle_control.state!=VEHICLE_DEPLOYED ||
         (yaw_target_enabled && now-yaw_target_tick<CAN_YAW_TIMEOUT_MS));
    __set_PRIMASK(primask);

    /* Capture the FIRST running -> stop decision, before resets/retries obscure it.
       1 RC, 2 peer/target, 3 missing/disabled motor feedback, 4 driver fault. */
    uint32_t stop_cause=!enabled_target?(remote_control_active()?2U:1U):
        ((!fresh || motor_status==0U)?3U:(motor_status>1U?4U:0U));
    if(yaw_enable_phase==2U && stop_cause){
        yaw_diagnostic.stop_reason=stop_cause;yaw_diagnostic.stop_tick=now;++yaw_diagnostic.stop_count;
        yaw_diagnostic.stop_feedback_age=yaw_feedback_seen?now-feedback_tick:0xFFFFFFFFU;
        yaw_diagnostic.stop_peer_age=recovery_seen?now-recovery_tick:0xFFFFFFFFU;
        yaw_diagnostic.stop_target_age=now-yaw_target_tick;
        yaw_diagnostic.stop_rc_age=now-vt03_last_frame_tick;
        yaw_diagnostic.stop_status=motor_status;yaw_diagnostic.stop_state=vehicle_control.state;
        yaw_diagnostic.stop_phase=yaw_enable_phase;yaw_diagnostic.stop_crc=vt03_crc_error_count;
        yaw_diagnostic.stop_fragments=vt03_can_fragment_error_count;
        yaw_diagnostic.stop_can1_esr=hcan1.Instance->ESR;yaw_diagnostic.stop_can2_esr=hcan2.Instance->ESR;
        yaw_diagnostic.stop_tx_ok=yaw_diagnostic.mit_ok;yaw_diagnostic.stop_tx_fail=yaw_diagnostic.mit_fail;
    }
    uint8_t lower_first=peer_live && (recovery_flags&VEHICLE_RECOVERY_LOWER_FIRST);
    if(!lower_first || !enabled_target || !fresh || !position_ready || motor_status!=1U)restore_hold_captured=0U;
    if(lower_first && position_ready && !restore_hold_captured){restore_hold_position=position_snapshot;restore_hold_captured=1U;}
    uint8_t stopped=match_wheels_stopped();
    float body_rate=match_body_rate();
    float relative=DM_YAW_DIRECTION*(position_snapshot-DM_YAW_ZERO_RAD);
    uint8_t flags=(fresh && motor_status==1U?1U:0U) | (MATCH_YAW_CALIBRATED?2U:0U) |
        (fresh && motor_status==1U && position_ready && fabsf(MatchYawWrap(relative))<=MATCH_YAW_HOME_TOL &&
         fabsf(yaw_velocity_rad_s)<=MATCH_YAW_SETTLE_RATE?4U:0U) | (stopped?8U:0U);
    uint8_t match_status[2]={1U,flags};yaw_send_frame(&hcan1,0x44EU,match_status,2U);
    if (fresh)
    {
        uint16_t rate = (uint16_t)(int16_t)(DM_YAW_DIRECTION * yaw_velocity_rad_s * 1000.0f);
        uint16_t body=(uint16_t)(int16_t)(fminf(20.0f,fmaxf(-20.0f,body_rate))*1000.0f);
        uint8_t status[8] = {motor_status,(uint8_t)(rate>>8),(uint8_t)rate,
            (uint8_t)(body>>8),(uint8_t)body,(uint8_t)(chassis_body_rate_debug.source!=0U)};
        yaw_send_frame(&hcan1,CAN_YAW_STATUS_ID,status,6U);
    }

    if(!enabled_target || !fresh || !position_ready || motor_status!=1U || yaw_enable_phase!=2U){
        yaw_torque_control=(YawTorqueControl){0};yaw_torque_tick=0U;yaw_folded_hold=0U;
    }
    if (!enabled_target)
        yaw_enable_phase = 0U;
    else if (yaw_enable_phase == 2U && (!fresh || motor_status!=1U)) {
        yaw_enable_phase=3U;yaw_recovery_tick=now;
    }
    else if (yaw_enable_phase == 3U && now-yaw_recovery_tick>=200U &&
             (!fresh || motor_status<=1U)) {
        yaw_enable_phase=0U;disable_sent=0U;
    }

    /* Keep retrying startup FC without a C transition or initial feedback
       deadline. Running loss stops output; power restoration retries FC after
       a short delay, and velocity waits for a new enabled status. */
    if (!enabled_target || yaw_enable_phase == 3U || (fresh && motor_status > 1U))
    {
        if (fresh && motor_status != 1U)
            may_be_enabled = 0U;
        if ((may_be_enabled || (fresh && motor_status == 1U)) && !disable_sent)
        {
            disable_sent = (yaw_send_mode_command(0xFDU) == HAL_OK);
            yaw_service_position(now);
            return;
        }
    }
    else if (fresh && motor_status == 1U && !disable_sent &&
             (yaw_enable_phase == 2U || (yaw_enable_phase == 1U &&
              (int32_t)(feedback_tick - yaw_enable_first_tick) > 0)))
    {
        may_be_enabled = 1U;
        uint8_t already_enabled=yaw_enable_phase==2U;
        yaw_enable_phase = 2U;
        /* Before initial anchoring, give the read request its own TX slot. */
        if(!position_ready && already_enabled && YawPositionQueryDue(&yaw_position_debug,now)){
            chassis_body_rate_debug.world_target=0.0f;
            chassis_body_rate_debug.relative_target=0.0f;
            yaw_service_position(now);
            return;
        }
        float relative=DM_YAW_DIRECTION*(position_snapshot-DM_YAW_ZERO_RAD);
        float world=YawTorqueClamp(yaw_target_rate_mrad_s*.001f,MatchYawWorldLimit(body_rate));
        float rate=(!position_ready || lower_first)?0.0f:(vehicle_control.state==VEHICLE_DEPLOYED?
            MatchYawCompensate(world,body_rate):MatchYawHomeRate(relative));
        yaw_folded_hold=(vehicle_control.state==VEHICLE_FOLDED || lower_first)?(position_ready?1U:2U):0U;
        yaw_hold_relative=lower_first?DM_YAW_DIRECTION*(position_snapshot-restore_hold_position):relative;
        yaw_stability_debug.tick=now;yaw_stability_debug.folded=yaw_folded_hold;
        yaw_stability_debug.world_valid=measured_world_valid;
        yaw_stability_debug.requested_world=yaw_target_rate_mrad_s*.001f;
        yaw_stability_debug.world_command=world;yaw_stability_debug.world_rate=measured_world;
        yaw_stability_debug.body_rate=body_rate;yaw_stability_debug.relative_target=rate;
        yaw_stability_debug.rate_residual=measured_world-(body_rate+DM_YAW_DIRECTION*yaw_velocity_rad_s);
        yaw_stability_debug.fold_error=MatchYawWrap(relative);
        yaw_stability_debug.torque_limit=yaw_folded_hold?YAW_FOLDED_TORQUE_LIMIT_NM:YAW_TORQUE_LIMIT_NM;
        chassis_body_rate_debug.world_target=yaw_target_rate_mrad_s*.001f;
        chassis_body_rate_debug.relative_target=rate;
        yaw_send_mit_velocity((int16_t)(rate*1000.0f));
        yaw_service_position(now);
        return;
    }
    else if ((yaw_enable_phase == 0U || !fresh || motor_status == 0U) &&
             (yaw_enable_phase == 0U || now - enable_tick >= 24U))
    {
        if (yaw_send_mode_command(0xFCU) == HAL_OK)
        {
            may_be_enabled = 1U;
            if (yaw_enable_phase == 0U)
            {
                yaw_enable_first_tick = now;
                yaw_enable_phase = 1U;
            }
            disable_sent = 0U;
            enable_tick = now;
            yaw_service_position(now);
            return;
        }
    }

    /* Waiting for a NEW enabled feedback must never send FD between FC retries.
       Only explicit stop / stale feedback / real fault may request disable. */
    if(!enabled_target || yaw_enable_phase==3U || (fresh && motor_status>1U)) {
        if(now-enable_tick>=20U){yaw_send_mode_command(0xFDU);enable_tick=now;}
    }
    yaw_service_position(now);
}


/* Snapshot only: does not query, enable, clear faults, or change motor commands. */
void CAN_get_yaw_diagnostic(CAN_YawDiagnostic *output)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *output = yaw_diagnostic;
    output->now = HAL_GetTick();
    output->phase = yaw_enable_phase;
    output->feedback_seen = yaw_feedback_seen;
    output->feedback_fresh = yaw_feedback_fresh();
    output->feedback_age_ms = yaw_feedback_seen ?
        output->now - yaw_feedback_tick : 0xFFFFFFFFU;
    output->motor_status = yaw_motor_status;
    output->target_age_ms = yaw_diagnostic.target_count ?
        output->now - yaw_target_tick : 0xFFFFFFFFU;
    output->target_fresh = yaw_diagnostic.target_count &&
        output->target_age_ms < CAN_YAW_TIMEOUT_MS;
    output->target_enabled = yaw_target_enabled;
    output->target_rate_mrad_s = yaw_target_rate_mrad_s;
    output->rc_active = remote_control_active();
    output->rc_mode = get_remote_control_point()->mode;
    output->rc_pause = get_remote_control_point()->pause;
    output->rc_valid_count = vt03_valid_frame_count;
    output->rc_crc_errors = vt03_crc_error_count;
    output->rc_fragment_errors = vt03_can_fragment_error_count;
    output->esr = hcan2.Instance->ESR;
    output->tsr = hcan2.Instance->TSR;
    output->hal_error = HAL_CAN_GetError(&hcan2);
    output->pending = ((output->tsr & CAN_TSR_TME0) == 0U) +
                      ((output->tsr & CAN_TSR_TME1) == 0U) +
                      ((output->tsr & CAN_TSR_TME2) == 0U);
    if (!output->rc_active) output->wait_reason = 1U;
    else if (!VehicleYawAllowed(&vehicle_control)) output->wait_reason = 7U;
    else if (!output->target_enabled || !output->target_fresh) output->wait_reason = 2U;
    else if (yaw_enable_phase == 3U) output->wait_reason = 3U;
    else if (!output->feedback_fresh) output->wait_reason = 6U;
    else if (output->motor_status > 1U) output->wait_reason = 4U;
    else if (output->motor_status == 0U) output->wait_reason = 5U;
    else if (!YawPositionFresh(&yaw_position_debug,output->now)) output->wait_reason = 8U;
    else output->wait_reason = 0U;
    __set_PRIMASK(primask);
}
