/*        _____                   _______                   _____                    _____                    _____                            _____                   _______                   _____                _____                    _____                   _______                   _____  
         /\    \                 /::\    \                 /\    \                  /\    \                  /\    \                          /\    \                 /::\    \                 /\    \              /\    \                  /\    \                 /::\    \                 /\    \ 
        /::\    \               /::::\    \               /::\____\                /::\    \                /::\    \                        /::\    \               /::::\    \               /::\____\            /::\    \                /::\    \               /::::\    \               /::\____\
       /::::\    \             /::::::\    \             /:::/    /               /::::\    \              /::::\    \                      /::::\    \             /::::::\    \             /::::|   |            \:::\    \              /::::\    \             /::::::\    \             /:::/    /
      /::::::\    \           /::::::::\    \           /:::/   _/___            /::::::\    \            /::::::\    \                    /::::::\    \           /::::::::\    \           /:::::|   |             \:::\    \            /::::::\    \           /::::::::\    \           /:::/    / 
     /:::/\:::\    \         /:::/~~\:::\    \         /:::/   /\    \          /:::/\:::\    \          /:::/\:::\    \                  /:::/\:::\    \         /:::/~~\:::\    \         /::::::|   |              \:::\    \          /:::/\:::\    \         /:::/~~\:::\    \         /:::/    /  
    /:::/__\:::\    \       /:::/    \:::\    \       /:::/   /::\____\        /:::/__\:::\    \        /:::/__\:::\    \                /:::/  \:::\    \       /:::/    \:::\    \       /:::/|::|   |               \:::\    \        /:::/__\:::\    \       /:::/    \:::\    \       /:::/    /   
   /::::\   \:::\    \     /:::/    / \:::\    \     /:::/   /:::/    /       /::::\   \:::\    \      /::::\   \:::\    \              /:::/    \:::\    \     /:::/    / \:::\    \     /:::/ |::|   |               /::::\    \      /::::\   \:::\    \     /:::/    / \:::\    \     /:::/    /    
  /::::::\   \:::\    \   /:::/____/   \:::\____\   /:::/   /:::/   _/___    /::::::\   \:::\    \    /::::::\   \:::\    \            /:::/    / \:::\    \   /:::/____/   \:::\____\   /:::/  |::|   | _____        /::::::\    \    /::::::\   \:::\    \   /:::/____/   \:::\____\   /:::/    /     
 /:::/\:::\   \:::\____\ |:::|    |     |:::|    | /:::/___/:::/   /\    \  /:::/\:::\   \:::\    \  /:::/\:::\   \:::\____\          /:::/    /   \:::\    \ |:::|    |     |:::|    | /:::/   |::|   |/\    \      /:::/\:::\    \  /:::/\:::\   \:::\____\ |:::|    |     |:::|    | /:::/    /      
/:::/  \:::\   \:::|    ||:::|____|     |:::|    ||:::|   /:::/   /::\____\/:::/__\:::\   \:::\____\/:::/  \:::\   \:::|    |        /:::/____/     \:::\____\|:::|____|     |:::|    |/:: /    |::|   /::\____\    /:::/  \:::\____\/:::/  \:::\   \:::|    ||:::|____|     |:::|    |/:::/____/       
\::/    \:::\  /:::|____| \:::\    \   /:::/    / |:::|__/:::/   /:::/    /\:::\   \:::\   \::/    /\::/   |::::\  /:::|____|        \:::\    \      \::/    / \:::\    \   /:::/    / \::/    /|::|  /:::/    /   /:::/    \::/    /\::/   |::::\  /:::|____| \:::\    \   /:::/    / \:::\    \       
 \/_____/\:::\/:::/    /   \:::\    \ /:::/    /   \:::\/:::/   /:::/    /  \:::\   \:::\   \/____/  \/____|:::::\/:::/    /          \:::\    \      \/____/   \:::\    \ /:::/    /   \/____/ |::| /:::/    /   /:::/    / \/____/  \/____|:::::\/:::/    /   \:::\    \ /:::/    /   \:::\    \      
          \::::::/    /     \:::\    /:::/    /     \::::::/   /:::/    /    \:::\   \:::\    \            |:::::::::/    /            \:::\    \                \:::\    /:::/    /            |::|/:::/    /   /:::/    /                 |:::::::::/    /     \:::\    /:::/    /     \:::\    \     
           \::::/    /       \:::\__/:::/    /       \::::/___/:::/    /      \:::\   \:::\____\           |::|\::::/    /              \:::\    \                \:::\__/:::/    /             |::::::/    /   /:::/    /                  |::|\::::/    /       \:::\__/:::/    /       \:::\    \    
            \::/____/         \::::::::/    /         \:::\__/:::/    /        \:::\   \::/    /           |::| \::/____/                \:::\    \                \::::::::/    /              |:::::/    /    \::/    /                   |::| \::/____/         \::::::::/    /         \:::\    \   
             ~~                \::::::/    /           \::::::::/    /          \:::\   \/____/            |::|  ~|                       \:::\    \                \::::::/    /               |::::/    /      \/____/                    |::|  ~|                \::::::/    /           \:::\    \  
                                \::::/    /             \::::::/    /            \:::\    \                |::|   |                        \:::\    \                \::::/    /                /:::/    /                                  |::|   |                 \::::/    /             \:::\    \ 
                                 \::/____/               \::::/    /              \:::\____\               \::|   |                         \:::\____\                \::/____/                /:::/    /                                   \::|   |                  \::/____/               \:::\____\
                                  ~~                      \::/____/                \::/    /                \:|   |                          \::/    /                 ~~                      \::/    /                                     \:|   |                   ~~                      \::/    /
                                                           ~~                       \/____/                  \|___|                           \/____/                                           \/____/                                       \|___|                                            \/____/ 
*/                                                                                                                                                                                                                                                                                                        
#include "power_control.h"
#include "struct_typedef.h"
#include "pid.h"
#include "CAN_receive.h"
#include "ins_task.h"
#include "remote_control.h"
#include "judge_analysis_app.h"
#include "math.h"


extern RC_ctrl_t rc_ctrl;

//***********功率控制变量*****************//
extern SuperCap_tx_t SuperCap_tx;
extern SuperCap_rx_t SuperCap_rx;
uint8_t cap_state = 0;                      // 电容状态标志，用于控制电容的充放电
uint16_t max_power_limit = 40;              // 最大功率限制设置为40
fp32 chassis_max_power = 0;                 // 底盘最大可用功率
float input_power = 0;                      // 从电池输入的功率（来自裁判系统）

float M3508_initial_give_power[2],M3508_given_power[2]; // 每个轮电机的初始功率
float M6020_initial_give_power[2],M6020_given_power[2]; // 每个舵电机的初始功率  
float initial_total_power = 0;              // 所有电机的初始总功率
float M3508_initial_total_power = 0; 
float M6020_initial_total_power = 0; 
fp32 M3508_scaled_give_power[2];                  // 缩放后的功率
fp32 M6020_scaled_give_power[2]; 
fp32 temp1[2][2];
fp32 temp2[2][2];
float  M3508_power_scale;
float  M6020_power_scale;
fp32 b[2][2];
fp32 c[2][2];
fp32 chassis_power = 0.0f;                   // 当前底盘功率
fp32 chassis_power_buffer = 0.0f;            // 当前底盘功率缓冲区
fp32 M3508_toque_coefficient =  2.4324396098695e-6f;    // 轮向电机力矩电流系数
fp32 M6020_toque_coefficient =  1.420745051e-5f;        // (3/16384)*(0.741)*/9.55  舵向电机力矩电流系数
//***********************************//
PidTypeDef buffer_pid;
fp32 BufferPID_parameters[3]= {3.5,0,1};     //缓冲能量环

extern 	PidTypeDef M3508_speedPID[2];
extern 	PidTypeDef M6020_speedPID[2];
extern 	PidTypeDef M6020_anglePID[2];
extern motor_measure_t motor_chassis_3508[2];
extern motor_measure_t motor_chassis_6020[2];
void chassis_power_control()
{
// 力矩系数和常数，用于计算电机的输入功率
fp32 M3508_k1 = 1.453e-07;  // k1
fp32 M3508_k2 = 1.23e-07;    // k2
fp32 M3508_constant = 4.081f;  // 常数项
fp32 M6020_k1 = 6.738894e-07;  // k1
fp32 M6020_k2 = 2.263389e-07;    // k2
fp32 M6020_constant = 0.8182f;  // 常数项	
chassis_power = JudgementData.power_heat_data_t.chassis_power;
chassis_power_buffer = JudgementData.power_heat_data_t.buffer_energy;
max_power_limit = JudgementData.robot_status_t.chassis_power_limit;
input_power = max_power_limit;

// 根据电容电量和状态调整底盘的最大可用功率
    if ( SuperCap_rx.capEnergy > 120)
    {
        if (rc_ctrl .key.v&KEY_PRESSED_OFFSET_SHIFT)
        {
            chassis_max_power = input_power + 80;  // 电容电量充足时，允许稍微超过最大限制
        }
        else
        {
            chassis_max_power = input_power+13 ;
        }
    }
    else
    {
        chassis_max_power = 17;
    }
		
		 for (uint8_t i = 0; i < 2; i++)
    {
        M3508_initial_give_power[i] =(float)M3508_speedPID[i].out * (float)M3508_toque_coefficient * (float)motor_chassis_3508[i].speed_rpm         //机械功率
				                            	+ M3508_k1*(float)motor_chassis_3508[i].speed_rpm * (float)motor_chassis_3508[i].speed_rpm                    //K1项
                                      + M3508_k2 *(float)M3508_speedPID[i].out * (float)M3508_speedPID[i].out                                       //K2项
																			+ M3508_constant;                                                                                             //常数项
		    M6020_initial_give_power[i] = (float)M6020_speedPID[i].out * (float)M6020_toque_coefficient * (float)motor_chassis_6020[i].speed_rpm        //机械功率
                                      + M6020_k1 * (float)motor_chassis_6020[i].speed_rpm * (float)motor_chassis_6020[i].speed_rpm                  //K1项
                                      + M6020_k2 * (float)M6020_speedPID[i].out * (float)M6020_speedPID[i].out                                      //K2项
                                      + M6020_constant;                                                                                             //机械功率
        if (M3508_initial_give_power[i] < 0)  // 负功率不计入总功率
            continue;
				if (M6020_initial_give_power[i] < 0)  // 负功率不计入总功率
            continue;
				
        initial_total_power = M3508_initial_give_power[0]+M3508_initial_give_power[1]+M6020_initial_give_power[0]+M6020_initial_give_power[1];
    }   
		    M3508_initial_total_power = M3508_initial_give_power[0]+M3508_initial_give_power[1];
		    M6020_initial_total_power = M6020_initial_give_power[0]+M6020_initial_give_power[1];
		    initial_total_power  = M3508_initial_give_power[0]+M3508_initial_give_power[1]+M6020_initial_give_power[0]+M6020_initial_give_power[1];
   if (M6020_initial_total_power > chassis_max_power*0.5&&M3508_initial_total_power > chassis_max_power*0.5)
 {       
	for (uint8_t i = 0; i < 2; i++)
    {
        M3508_power_scale = chassis_max_power*0.5 / M3508_initial_total_power;
	      M6020_power_scale = chassis_max_power*0.5 / M6020_initial_total_power;
			
        M3508_scaled_give_power[i] = M3508_initial_give_power[i] * M3508_power_scale;  // 计算缩放后的功率
	      M6020_scaled_give_power[i] = M6020_initial_give_power[i] * M6020_power_scale; 
	      if (M3508_scaled_give_power[i] >= 0)
          {
            b[0][i] = M3508_toque_coefficient * motor_chassis_3508[i].speed_rpm;
            c[0][i] = M3508_k1 * motor_chassis_3508[i].speed_rpm * motor_chassis_3508[i].speed_rpm - M3508_scaled_give_power[i] + M3508_constant;
		          if (M3508_speedPID[i].out > 0)
                    {
                       temp1[0][i] = (- b[0][i] + sqrt ( b[0][i] *  b[0][i] - 4 * M3508_k2 * c[0][i])) / (2 * M3508_k2);
                         if (temp1[0][i] > 16000)
                         {
                         M3508_speedPID[i].out = 10000;  // 限制最大输出
                         }
                         else
                         {
                         M3508_speedPID[i].out = temp1[0][i];
                         }
                     }
	           else
                    {
                     temp2[0][i] = (-b[0][i] -  sqrt(b[0][i] *b[0][i]- 4 * M3508_k2 *  c[0][i])) / (2 * M3508_k2);
                         if (temp2[0][i] < -16000)
                         {
                         M3508_speedPID[i].out = -10000;  // 限制最小输出
                         }
                         else
                         {
                         M3508_speedPID[i].out = temp2[0][i];
                         }
                     }
           }
				if (M6020_scaled_give_power[i] >= 0)
          {
            b[1][i] = M6020_toque_coefficient * motor_chassis_6020[i].speed_rpm;
            c[1][i] = M6020_k1 * motor_chassis_6020[i].speed_rpm * motor_chassis_6020[i].speed_rpm - M6020_scaled_give_power[i] + M6020_constant;
		          if (M6020_speedPID[i].out > 0)
                    {
                       temp1[1][i] = (- b[1][i] + sqrt ( b[1][i] *  b[1][i] - 4 * M6020_k2 * c[1][i])) / (2 * M6020_k2);
                         if (temp1[1][i] > 16000)
                         {
                         M6020_speedPID[i].out = 10000;  // 限制最大输出
                         }
                         else
                         {
                         M6020_speedPID[i].out = temp1[1][i];
                         }
                     }
	           else
                     {
                     temp2[1][i] = (-b[1][i] -  sqrt(b[1][i] *b[1][i]- 4 * M6020_k2 *  c[1][i])) / (2 * M6020_k2);
                         if (temp2[1][i] < -16000)
                         {
                         M6020_speedPID[i].out = -10000;  // 限制最小输出
                         }
                         else
                         {
                         M6020_speedPID[i].out = temp2[1][i];
                         }
                     }
           }

		}    
  }
    else if (M6020_initial_total_power < chassis_max_power*0.5&&M3508_initial_total_power > chassis_max_power*0.5)    
  {
  	for (uint8_t i = 0; i < 2; i++)
    {
	      M3508_power_scale = chassis_max_power*0.5 / (chassis_max_power-M6020_initial_total_power);
			
        M3508_scaled_give_power[i] = M3508_initial_give_power[i] * M3508_power_scale;  // 计算缩放后的功率
	      if (M3508_scaled_give_power[i] >= 0)
          {
            b[0][i] = M3508_toque_coefficient * motor_chassis_3508[i].speed_rpm;
            c[0][i] = M3508_k1 * motor_chassis_3508[i].speed_rpm * motor_chassis_3508[i].speed_rpm - M3508_scaled_give_power[i] + M3508_constant;
		          if (M3508_speedPID[i].out > 0)
                    {
                       temp1[0][i] = (- b[0][i] + sqrt ( b[0][i] *  b[0][i] - 4 * M3508_k2 * c[0][i])) / (2 * M3508_k2);
                         if (temp1[0][i] > 16000)
                         {
                         M3508_speedPID[i].out = 10000;  // 限制最大输出
                         }
                         else
                         {
                         M3508_speedPID[i].out = temp1[0][i];
                         }
                     }
	           else
                    {
                     temp2[0][i] = (-b[0][i] -  sqrt(b[0][i] *b[0][i]- 4 * M3508_k2 *  c[0][i])) / (2 * M3508_k2);
                         if (temp2[0][i] < -16000)
                         {
                         M3508_speedPID[i].out = -10000;  // 限制最小输出
                         }
                         else
                         {
                         M3508_speedPID[i].out = temp2[0][i];
                         }
                     }
           }
		}  		 
  }
    else if (M6020_initial_total_power > chassis_max_power*0.5&&M3508_initial_total_power < chassis_max_power*0.5) 
  {
		for (uint8_t i = 0; i < 2; i++)
    {
        M6020_power_scale = chassis_max_power*0.5 / M6020_initial_total_power;			      
	      M6020_scaled_give_power[i] = M6020_initial_give_power[i] * M6020_power_scale; 
				if (M6020_scaled_give_power[i] >= 0)
          {
            b[1][i] = M6020_toque_coefficient * motor_chassis_6020[i].speed_rpm;
            c[1][i] = M6020_k1 * motor_chassis_6020[i].speed_rpm * motor_chassis_6020[i].speed_rpm - M6020_scaled_give_power[i] + M6020_constant;
		          if (M6020_speedPID[i].out > 0)
                    {
                       temp1[1][i] = (- b[1][i] + sqrt ( b[1][i] *  b[1][i] - 4 * M6020_k2 * c[1][i])) / (2 * M6020_k2);
                         if (temp1[1][i] > 16000)
                         {
                         M6020_speedPID[i].out = 10000;  // 限制最大输出
                         }
                         else
                         {
                         M6020_speedPID[i].out = temp1[1][i];
                         }
                     }
	           else
                     {
                     temp2[1][i] = (-b[1][i] -  sqrt(b[1][i] *b[1][i]- 4 * M6020_k2 *  c[1][i])) / (2 * M6020_k2);
                         if (temp2[1][i] < -16000)
                         {
                         M6020_speedPID[i].out = -10000;  // 限制最小输出
                         }
                         else
                         {
                         M6020_speedPID[i].out = temp2[1][i];
                         }
                     }
           }

		}    
		
		
	}
	else 
	{
		//正常pid计算
	}
	
}
