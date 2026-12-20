//         这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "struct_typedef.h"
#include "bsp_can.h"
#include "can.h"

#define	CAN_COMMUNICATION_ID 0x666
#define	CAN_VELOCITY_ID      0x777
#define	CAN_GIMBAL_CONTROL_ID 0x140
#define	CAN_CHASSIS_DATA_ID 0x667

/* Board-to-board CAN1 yaw command and telemetry. */
#include "vehicle_mode.h"
uint8_t CAN_vehicle_deployed(void);

#define CAN_YAW_TARGET_ID           0x445U
#define CAN_YAW_STATUS_ID           0x446U
#define CAN_YAW_RATE_MAX_MRAD_S     6000
#define CAN_YAW_TIMEOUT_MS          100U


/* DM motors share the gimbal-board CAN2 actuator bus.
 * Configure matching CAN IDs and Master IDs in the DM assistant. */
#define DM_PITCH_4310_CAN_ID       0x01U
#define DM_PITCH_4310_MASTER_ID    0x11U
#define DM_LINK_4340_CAN_ID        0x02U
#define DM_LINK_4340_MASTER_ID     0x12U

/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_4310P_ID = DM_PITCH_4310_MASTER_ID,
    CAN_4340P_ID = DM_LINK_4340_MASTER_ID,
} can_msg_id_e;



typedef struct
{
	int ID,err;
	int p_int,v_int,t_int;		    //这里可根据电机数目自行修改，读取三个电机的位置、速度、转矩
	float position,velocity,torque;	//三个电机的位置、速度、转矩解析存储
}DM_MotorFeedbackTypeDef;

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
} DJI_MotorFeedbackTypeDef;


HAL_StatusTypeDef DM_EnableMotor(CAN_HandleTypeDef *hcan, uint16_t id);
HAL_StatusTypeDef DM_DisableMotor(CAN_HandleTypeDef *hcan, uint16_t id);
HAL_StatusTypeDef DM4310_MIT_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                       float position, float velocity,
                                       float kp, float kd, float torque);
HAL_StatusTypeDef DM4340_MIT_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                       float position, float velocity,
                                       float kp, float kd, float torque);
HAL_StatusTypeDef DM4310_PosSpeed_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                            float position, float velocity);
HAL_StatusTypeDef DM4340_PosSpeed_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                            float position, float velocity);
HAL_StatusTypeDef DM4310_Velocity_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t id,
                                            float velocity);
void CAN_send_judgedata(uint8_t designation, uint8_t level, int16_t heat_limit, int16_t current_heat,int16_t shoot_speed);
void CAN_send_velocity(int16_t vx, int16_t vy,int8_t mode,int8_t gimbal_control,int8_t supercap_control,int8_t trigger_control);
#include "friction_control.h"
typedef struct {
    uint32_t count[2],age_ms[2];
    float rpm[2],current[2];
    uint8_t fresh_mask;
} CAN_FrictionFeedback;
void CAN_get_friction_feedback(CAN_FrictionFeedback *out);
uint8_t CAN_get_friction_command(uint16_t *token,uint8_t *mode,uint32_t *age_ms);
void CAN_send_friction_status(uint8_t enabled,uint8_t ready,uint8_t fresh_mask,
                              uint16_t token,int16_t rpm1,int16_t rpm2);
void CAN_cmd_gimbal_shoot(int16_t motor1, int16_t motor2);
void CAN_send_gimbal_controldata(int16_t vx, int16_t vy,int8_t mode,int8_t gimbal_control,int8_t supercap_control,int8_t trigger_control);
void CAN_send_yaw_target(uint8_t enabled, int16_t rate_mrad_s);
void CAN_forward_vt03(void);
uint8_t CAN_yaw_motor_enabled(void);
float CAN_yaw_motor_rate_rad_s(void);
float CAN_yaw_body_rate_rad_s(void);
uint8_t CAN_match_yaw_ready(void);
uint8_t CAN_match_body_stopped(void);
extern DJI_MotorFeedbackTypeDef motor_chassis_3508[2];
extern Gimbal_controlTypeDef Gimbal_controltx;
#endif

