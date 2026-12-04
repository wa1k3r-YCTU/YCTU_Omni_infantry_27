/*       
          _____                   _______                   _____                    _____                   _______                   _____          
         /\    \                 /::\    \                 /\    \                  /\    \                 /::\    \                 /\    \         
        /::\    \               /::::\    \               /::\____\                /::\____\               /::::\    \               /::\____\        
       /::::\    \             /::::::\    \             /::::|   |               /::::|   |              /::::::\    \             /::::|   |        
      /::::::\    \           /::::::::\    \           /:::::|   |              /:::::|   |             /::::::::\    \           /:::::|   |        
     /:::/\:::\    \         /:::/~~\:::\    \         /::::::|   |             /::::::|   |            /:::/~~\:::\    \         /::::::|   |        
    /:::/  \:::\    \       /:::/    \:::\    \       /:::/|::|   |            /:::/|::|   |           /:::/    \:::\    \       /:::/|::|   |        
   /:::/    \:::\    \     /:::/    / \:::\    \     /:::/ |::|   |           /:::/ |::|   |          /:::/    / \:::\    \     /:::/ |::|   |        
  /:::/    / \:::\    \   /:::/____/   \:::\____\   /:::/  |::|___|______    /:::/  |::|___|______   /:::/____/   \:::\____\   /:::/  |::|   | _____  
 /:::/    /   \:::\    \ |:::|    |     |:::|    | /:::/   |::::::::\    \  /:::/   |::::::::\    \ |:::|    |     |:::|    | /:::/   |::|   |/\    \ 
/:::/____/     \:::\____\|:::|____|     |:::|    |/:::/    |:::::::::\____\/:::/    |:::::::::\____\|:::|____|     |:::|    |/:: /    |::|   /::\____\
\:::\    \      \::/    / \:::\    \   /:::/    / \::/    / ~~~~~/:::/    /\::/    / ~~~~~/:::/    / \:::\    \   /:::/    / \::/    /|::|  /:::/    /
 \:::\    \      \/____/   \:::\    \ /:::/    /   \/____/      /:::/    /  \/____/      /:::/    /   \:::\    \ /:::/    /   \/____/ |::| /:::/    / 
  \:::\    \                \:::\    /:::/    /                /:::/    /               /:::/    /     \:::\    /:::/    /            |::|/:::/    /  
   \:::\    \                \:::\__/:::/    /                /:::/    /               /:::/    /       \:::\__/:::/    /             |::::::/    /   
    \:::\    \                \::::::::/    /                /:::/    /               /:::/    /         \::::::::/    /              |:::::/    /    
     \:::\    \                \::::::/    /                /:::/    /               /:::/    /           \::::::/    /               |::::/    /     
      \:::\    \                \::::/    /                /:::/    /               /:::/    /             \::::/    /                /:::/    /      
       \:::\____\                \::/____/                /:::/    /               /:::/    /               \::/____/                /:::/    /       
        \::/    /                 ~~                      \::/    /                \::/    /                 ~~                      \::/    /        
         \/____/                                           \/____/                  \/____/                                           \/____/         
                                                                                                                                                      
*/                                                                                                                                                                       
#include "COMMON_TASK.h"
#include "bsp_led.h"
#include "cmsis_os.h"
#include "usart.h"
#include "INS_task.h"
#include "communication.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "pid.h"
void FrictionService(void);
void PitchManualLog(void);
void LiftProbeLog(void);
void LiftRecoverySendState(void);
void LiftRecoveryLog(void);
extern INS_Struct_t INS_date;
extern RC_ctrl_t rc_ctrl;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern  CommunicationTypeDef Communication_rx;
extern Chassis_dataTypeDef Chassis_data_rx;
extern float angleset;
int shoot_speed;
uint8_t mode_rc;
   uint32_t COMMON_loop_start_time;
   uint32_t COMMON_execution_time;
int16_t time_COMMON_TASK;	 
void COMMON_TASK(void const * argument)
{
  
	while(1)
	{
        receive_led_update(0xFF0000FFU);
		time_COMMON_TASK++;
		if(time_COMMON_TASK>=10000)
		time_COMMON_TASK=0;
        CAN_forward_vt03();
        LiftRecoverySendState();
		if(time_COMMON_TASK%4==0)
		{
            if (remote_control_active())
                CAN_send_gimbal_controldata(Gimbal_controltx.vx, Gimbal_controltx.vy,
                    Gimbal_controltx.mode, Gimbal_controltx.gimbal_control,
                    Gimbal_controltx.supercap_control, Gimbal_controltx.trigger_control);
            else
                CAN_send_gimbal_controldata(0, 0, 0, 0, 0, 0);
        }
        remote_control_service();
        FrictionService();
        PitchManualLog();
        LiftProbeLog();
        LiftRecoveryLog();
			osDelay(2);
		
	}
}






void shoot_control()//¿ØÖÆ
{
	
	
	
	
	
	
}
void shoot_speed_control()//ÉäËÙ¿ØÖÆ
{
if(Communication_rx.shoot_speed>24.0)
							{
								shoot_speed -=15;
							}
if(Communication_rx.shoot_speed<23.3)
							{
								shoot_speed +=15;
							}
}
