/**
  ****************************(C) COPYRIGHT 2021 HRBUST_AIR****************************
  * @file    judge_task.c
	* @brief   裁判系统任务           
  * @author  JackyJuu , HRBUST_AIR_TEAM , website:www.airclub.tech
	* @Note 	 定期发送
  * @version V1.0.0
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     12-4-2020      JackyJuu            Done
  *  V1.2.0      4-2-2020      JackyJuu            Done	
  ****************************(C) COPYRIGHT 2021 HRBUST_AIR****************************
*/

#include <string.h>

#include "remote_Control.h"
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "task.h"

void Judge_Task(void *pvParameters)
{	
   int cap_color;	
//	  int angle_show;
//	  int time_plate_max=0,time_plate_min=0;
//   	ext_student_interactive_header_data_t_graph line;
//    ext_student_interactive_header_data_t_word  mode_word;	
//	  ext_student_interactive_header_data_t_word  cap_word;	
//   	ext_student_interactive_header_data_t_graph cap_value;
//		ext_student_interactive_header_data_t_word  plate_word;	
//		
//    while (1)
//    {		
//			if((ALLRC.key.v & KEY_PRESSED_OFFSET_B ) != 0) 
//			{
//		   	make_mode_word(&mode_word,"MODE:FREE",1,8);     //增加底盘模式文字
//				make_num(&cap_value,supercap.Vcap,0,1,1);       //增加cap数字
//				make_plate_word(&plate_word, "PLATE:OK",1,2);   //增加拨盘文字
//				make_cap_word(&cap_word,1,8);                   //增加cap文字
//				referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&cap_word,sizeof(cap_word));
//				vTaskDelay(1);
//				make_10speed_graph(&line);      //增加瞄准线
//				referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&line,sizeof(line));
//				vTaskDelay(1);
//			}
//			else
//			{ 
//				if(key_gimbal_mode==LOCK)
//				{
//					if(key_mode==FREE)                             //对模式文字进行更新
//					{make_mode_word(&mode_word, "MODE:LOCK",2,2);}
//					else if(key_mode==GYRO)
//					{make_mode_word(&mode_word, "MODE:G-LOCK",2,5);}
//					else if(key_mode==FOLLOW)
//					{make_mode_word(&mode_word, "MODE:F-LOCK",2,8);}
//					else if(key_mode==SHAKE)
//					{make_mode_word(&mode_word, "MODE:S-LOCK",2,3);}
//				}
//				else if(key_gimbal_mode==NORMAL)
//				{
//					if(key_mode==FREE)                             //对模式文字进行更新
//					{make_mode_word(&mode_word, "MODE:FREE",2,2);}
//					else if(key_mode==GYRO)
//					{make_mode_word(&mode_word, "MODE:GYRO",2,5);}
//					else if(key_mode==FOLLOW)
//					{make_mode_word(&mode_word, "MODE:FOLLOW",2,8);}
//					else if(key_mode==SHAKE)
//					{make_mode_word(&mode_word, "MODE:SHAKE",2,3);}
//				}				
//				
//				if(supercap.Vcap>12000) cap_color=2;
//				else cap_color=4;				
//				angle_show= (Myaw.ecd-YAW_Zero)*360/8191;	
//				make_num(&cap_value,supercap.Vcap,angle_show,2,cap_color);  //对电容值和YAW角度值更新
//				
//				if(plate_current<=-12384)
//				{time_plate_max++;time_plate_min=0; if(time_plate_max>3)make_plate_word(&plate_word, "PLATE:STUCK",2,4);}
//				else if(plate_current==10384)
//				{time_plate_min++;time_plate_max=0; if(time_plate_min>1)make_plate_word(&plate_word, "PLATE:RETURN",2,1);}		
//				else 
//				{time_plate_max=0;time_plate_min=0; make_plate_word(&plate_word, "PLATE:OK",2,2);}					
//			}
//		  
////			referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&plate_word,sizeof(plate_word));
////			vTaskDelay(1);
////			referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_word,sizeof(mode_word));
////			vTaskDelay(1);
//			referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&cap_value,sizeof(cap_value));		//打包发送函数
//			vTaskDelay(1000);
//    }
}


