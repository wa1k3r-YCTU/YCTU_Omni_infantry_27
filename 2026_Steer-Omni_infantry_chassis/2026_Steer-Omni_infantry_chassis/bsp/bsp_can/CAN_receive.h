//         这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "struct_typedef.h"
#include "match_yaw.h"

/* Read-only diagnostics. Counts are cumulative; TX counts mean HAL enqueue only. */
typedef struct
{
    uint32_t can2_rx, rx13, bad13, feedback_count, target_count;
    uint32_t query_ok, query_fail, enable_ok, enable_fail;
    uint32_t disable_ok, disable_fail, mit_ok, mit_fail;
    uint32_t last_tx_result, last_rx_id, last_rx_dlc;
    uint8_t feedback_data[8];
    uint32_t periodic_deferred, phase, stop_reason, stop_feedback_age;
    uint32_t now, feedback_age_ms, target_age_ms;
    uint32_t esr, tsr, hal_error, pending;
    uint32_t rc_valid_count, rc_crc_errors, rc_fragment_errors;
    uint8_t rc_active, rc_mode, rc_pause;
    uint8_t feedback_seen, feedback_fresh, motor_status;
    uint8_t target_enabled, target_fresh, wait_reason;
    int16_t target_rate_mrad_s;
    /* Sticky stop snapshot: not overwritten when commands resume. SWD/UART read-only. */
    uint32_t stop_tick,stop_count,stop_rc_age,stop_peer_age,stop_target_age;
    uint32_t stop_status,stop_state,stop_phase,stop_crc,stop_fragments;
    uint32_t stop_can1_esr,stop_can2_esr,stop_tx_ok,stop_tx_fail,max_service_gap;
} CAN_YawDiagnostic;
void CAN_get_yaw_diagnostic(CAN_YawDiagnostic *output);

#define CAN_WHEEL_FEEDBACK_TIMEOUT_MS 50U
typedef struct {
    uint32_t rx_count[4], last_rx_tick[4];
    uint32_t tx_ok[2], tx_deferred[2]; /* index 0=0x200, 1=0x1FF */
    uint8_t fresh_mask; /* bits 0..3 = physical IDs 1,2,4,5 */
} CAN_WheelDiagnostic;
extern volatile CAN_WheelDiagnostic wheel_diagnostic;
uint8_t CAN_wheel_feedback_mask(void);



#define	CAN_SUPERCAP_RX_ID 0x051
#define	CAN_SUPERCAP_TX_ID 0x061
#define	CAN_COMMUNICATION_ID 0x666
#define	CAN_CHASSIS_DATA_ID 0x667
#define	CAN_VELOCITY_ID 0x777
#define	CAN_GIMBAL_CONTROL_ID 0x140

/* Board-to-board CAN1 yaw command and telemetry. */
#define CAN_YAW_TARGET_ID           0x445U
#define CAN_YAW_STATUS_ID           0x446U
#define CAN_YAW_RATE_MAX_MRAD_S     6000
#define CAN_YAW_TIMEOUT_MS          100U

#define DM_YAW_4310_CAN_ID          0x03U
#define DM_YAW_4310_MASTER_ID       0x13U
#define DM_YAW_DIRECTION            1.0f
#define DM_YAW_ZERO_RAD             MATCH_YAW_FOLD_RAD

/* Fresh motor status AND exact 0x50 position; angle is physical single-turn relative to fold. */
uint8_t CAN_yaw_get_feedback(float *position_rad, float *velocity_rad_s);
void CAN_service_yaw(void);
void CAN_service_vehicle(void);
void CAN_apply_lift_recovery(void);
#include "friction_control.h"
extern volatile FrictionLinkDebug friction_link;
void CAN_service_friction(void);
uint8_t CAN_friction_ready(void);

/* CAN send and receive ID */
typedef enum
{   
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x204,
    CAN_3508_M4_ID = 0x205,
    CAN_6020_M1_ID = 0x205,
    CAN_6020_M2_ID = 0x206,
	  M2006_ID  = 0x203,
} can_msg_id_e;


//超级电容接收数据信息
typedef struct
{
    uint8_t errorCode;
    float chassisPower;
    uint16_t chassisPowerLimit;
    uint8_t capEnergy;
}SuperCap_rx_t;

//超级电容发送数据信息
typedef struct
{
    uint8_t SuperCap_mode;
    uint16_t feedbackRefereePowerLimit;
    uint16_t feedbackRefereeEnergyBuffer;
    uint8_t resv1[3];
}SuperCap_tx_t;

//控制超级电容启用与重启
typedef enum 
{
	SuperCapOFF = 0X00,
	SuperCapON = 0X01,
	SuperCapRESET = 0X02,
}SuperCap_mode;


//板间通信结构体
typedef struct
{
	  uint8_t designation;
	  uint8_t level;
    int16_t heat_limit;
	  int16_t current_heat;
    int16_t shoot_speed;
} CommunicationTypeDef;

typedef struct
{ 
	int16_t vx;
	int16_t vy;
	uint8_t mode;
	uint8_t gimbal_control;
	uint8_t supercap_control;	
	uint8_t trigger_control;
} Gimbal_controlTypeDef;

typedef struct
{ 
	int16_t PIDwv_out;
  int16_t PIDspin_out;
} Chassis_dataTypeDef;
//rm motor data
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;	
		  //以下为根据原始数据的推算量
		uint16_t	offset_ecd;
		int32_t		round_cnt;  //理论可记录524352圈
		int32_t		total_ecd;  //理论可记录4294967295编码值
		int32_t		pingdong_ecd;  //理论可记录4294967295编码值
	
		int32_t		total_ecd_out_2006;  //理论可记录14565圈
		int32_t		total_ecd_out_3508;  //理论可记录27305圈
		int32_t		total_ecd_out_6020;  //理论可记录524352圈
	  fp32      ang_6020;
} motor_measure_t;

void CAN_cmd_chassis_reset_ID(void);
void CAN_cmd_chassis_travel(int16_t motor1, int16_t motor2);
void CAN_cmd_chassis_steer(int16_t motor1, int16_t motor2);
void CAN_cmd_supercap(uint8_t status, uint16_t feedbackRefereePowerLimit, uint16_t feedbackRefereeEnergyBuffer);
void CAN_send_judgedata(uint8_t designation, uint8_t level, int16_t heat_limit, int16_t current_heat,int16_t shoot_speed);
void CAN_send_chassisdata(int16_t Pid_Vw_V,int16_t Pid_Spin_V);
void CAN_send_velocity(int16_t v0, int16_t v1,int16_t v2,int16_t v3);
typedef struct {
    uint32_t count, tick, age_ms;
    float rpm, current;
    uint8_t fresh;
} CAN_LoaderFeedback;
void CAN_get_loader_feedback(CAN_LoaderFeedback *out);
void CAN_cmd_trigger_2006(int16_t motor);
void CAN_cmd_omni(int16_t m1, int16_t m2, int16_t m3, int16_t m4);

extern motor_measure_t motor_chassis_3508[4];
extern motor_measure_t motor_chassis_6020[2];
#endif

