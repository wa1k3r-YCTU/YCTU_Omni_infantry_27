#include "judge_paint_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "judge_send_app.h"
#include "judge_analysis_app.h"
#include "remote_control.h"
#include "math.h"
#include "CAN_receive.h"
#include "ins_task.h"
#include "CHASSIS_TASK.h"
#include "COMMON_TASK.h"
extern Comm_Typedef_Info Comm_Info; 
extern uint8_t Pitch_state;
extern uint16_t reload_sta;
extern RC_ctrl_t rc_ctrl;
extern SuperCap_tx_t SuperCap_tx;
#define DEGREE_TO_RAD 0.01745
extern uint8_t fire_sta;
extern int mode_shoot;
 uint8_t xiao;
 uint8_t GYRO;
 uint8_t FIRE;
extern  uint8_t Auto_shoot;
extern SuperCap_rx_t SuperCap_rx;
//extern pm01_od_t pm01_od;
robot_interaction_figure_t aim_line;
robot_interaction_figure_t car_line;
robot_interaction_word_t mode_init_word;
robot_interaction_figure_t num;
uint8_t aim_line_name0[3] = {0,0,1};
uint8_t aim_line_name1[3] = {0,0,2};
uint8_t aim_line_name2[3] = {0,0,3};
uint8_t aim_line_name3[3] = {0,0,4};
uint8_t aim_line_name4[3] = {0,0,5};
uint8_t aim_line_name5[3] = {0,0,6};
uint8_t aim_line_name6[3] = {0,0,7};
uint8_t car_line_name0[3] = {0,0,8};
uint8_t car_line_name1[3] = {0,0,9};
uint8_t car_line_name2[3] = {0,0,10};
uint8_t car_line_name3[3] = {0,0,11};
uint8_t car_line_name4[3] = {0,0,12};
uint8_t car_line_name5[3] = {0,0,13};
uint8_t mode_init_name0[3] = {0,0,14};
uint8_t mode_init_name1[3] = {0,0,15};
uint8_t mode_init_name2[3] = {0,0,16};
uint8_t mode_init_name3[3] = {0,0,17};
uint8_t mode_init_name4[3] = {0,0,18};
uint8_t mode_init_name5[3] = {0,0,25};
uint8_t mode_init_name6[3] = {0,0,26};
uint8_t mode_init_name7[3] = {0,0,27};
uint8_t mode_init_name8[3] = {0,0,28};
uint8_t mode_init_name9[3] = {0,0,29};
uint8_t mode_init_name10[3] = {0,0,30};
uint8_t volt_name[3] = {0,0,19};
uint8_t mode_name[3] = {0,0,20};
uint8_t gim_name[3] = {0,0,21};
uint8_t chas_name[3] = {0,0,22};
uint8_t fire_name[3] = {0,0,23};
uint8_t shoot_name[3] = {0,0,24};

extern INS_Struct_t INS_date;

void judge_painting_init(void)
{
	// 瞄准线绘制
	make_line(&aim_line,1,aim_line_name1,5,1,0,850,450,1050,450,1,0);//准星	
	aim_line.data_cmd_id = 0x103;//绘制5个图形
	aim_line.sender_id = JudgementData.robot_status_t.robot_id;
	aim_line.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&aim_line,sizeof(aim_line));	
	vTaskDelay(30);//控制发送频率
	
	//车身线绘制
	make_line(&car_line,0,car_line_name0,5,4,0,470,0,780,500,1,1);//车身线
	make_line(&car_line,1,car_line_name1,5,4,0,1450,0,1140,500,1,1);//车身线
	make_line(&car_line,0,car_line_name2,5,10,0,960,90,960,160,1,1);//车头方向线
	make_cir(&car_line,1,car_line_name3,5,1,4,1,4,960,90,0,360,0,60,60);//车头方向外圈圆
	make_line(&car_line,4,car_line_name4,5,4,1,50,500,150,900,1,1);//超级电容外圈边框线
	make_line(&car_line,5,car_line_name5,5,94,0,100,507,100,870,1,1);//超级电容容量条
	car_line.data_cmd_id = 0x104;//绘制两个图形
	car_line.sender_id = JudgementData.robot_status_t.robot_id;
	car_line.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&car_line,sizeof(car_line));	
	vTaskDelay(30);//控制发送频率	
	
	make_word(&mode_init_word,mode_init_name1,0,6,25,4,170,850,"MODE:",7,1,2);	
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));	
	vTaskDelay(30);//控制发送频率
	
		make_word(&mode_init_word,mode_init_name5,0,6,25,4,170,800,"PITCH:",7,1,2);	
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));	
	vTaskDelay(30);//控制发送频率
	
	
	make_word(&mode_init_word,mode_init_name2,0,6,25,4,170,900,"SHOOT:",7,1,2);
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
	vTaskDelay(30);//控制发送频率
	
  make_word(&mode_init_word,mode_init_name8,0,6,25,4,170,750,"FIRE:",7,1,2);
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
	vTaskDelay(30);//控制发送频率
	
	make_word(&mode_init_word,mode_name,0,3,25,4,310,850,"OFF",7,1,2);
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
	vTaskDelay(30);//控制发送频率
	
	make_word(&mode_init_word,mode_init_name4,0,3,25,4,310,800,"OFF",7,1,2);
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
	vTaskDelay(30);//控制发送频率
	
	make_word(&mode_init_word,shoot_name,0,3,25,4,310,900,"NORM",7,1,2);
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
	vTaskDelay(30);//控制发送频率
	
		make_word(&mode_init_word,mode_init_name9,0,3,25,4,310,750,"OFF",7,1,2);
	mode_init_word.data_cmd_id = 0x110;//绘制字符
	mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
	mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));	
	vTaskDelay(30);//控制发送频率
	
}
void ui_update(void)
{
	if(Auto_shoot == 0)
	{
		make_word(&mode_init_word,shoot_name,0,5,30,4,310,900,"NORM",7,2,2);
		
		mode_init_word.data_cmd_id = 0x110;//绘制字符
		mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
		mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
		referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
		vTaskDelay(30);//控制发送频率
	}
	else if(Auto_shoot == 1)
	{		
			make_word(&mode_init_word,shoot_name,0,5,30,4,310,900,"AUTO",7,2,2);	
			mode_init_word.data_cmd_id = 0x110;//绘制字符
			mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
			mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
			referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&mode_init_word,sizeof(mode_init_word));
			vTaskDelay(30);//控制发送频率				
	}	

// =========================================================
	// 1. 底盘模式 UI 联动刷新 (FOLL / SPIN / TUNE)
	// =========================================================
	static uint8_t last_chassis_mode = 0xFF; // 初始设为0xFF，确保开机一定会绘制一次

	if (Comm_Info.Chassis_Mode != last_chassis_mode)
	{
		if (Comm_Info.Chassis_Mode == Chassis_Follow)
		{
			make_word(&mode_init_word, mode_name, 0, 5, 30, 4, 310, 850, "FOLL", 7, 2, 2);	
		}
		else if (Comm_Info.Chassis_Mode == Chassis_Spin)
		{
			make_word(&mode_init_word, mode_name, 0, 5, 30, 4, 310, 850, "SPIN", 7, 2, 2);	
		}
		else // 包含 Chassis_Tune 和 Chassis_OFF (调试/停止模式)
		{
			make_word(&mode_init_word, mode_name, 0, 5, 30, 4, 310, 850, "TUNE", 7, 2, 2);	
		}

		mode_init_word.data_cmd_id = 0x110; // 绘制单个字符
		mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
		mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
		referee_data_pack_handle(0xA5, 0x0301, (uint8_t *)&mode_init_word, sizeof(mode_init_word));		
		
		vTaskDelay(30); // 控制发送频率
		
		last_chassis_mode = Comm_Info.Chassis_Mode; // 更新历史状态，防止重复发送
	}
	
	// =========================================================
	// 2. 发射机构 (FIRE) UI 刷新 
	// =========================================================
	static uint8_t last_fire_state = 0xFF; // 初始设为0xFF

	if (FIRE != last_fire_state)
	{
		if (FIRE == 0)
		{
			make_word(&mode_init_word, mode_init_name9, 0, 5, 30, 4, 310, 750, "OFF ", 7, 2, 2);	// 留个空格覆盖掉ON后面的像素
		}
		else if (FIRE == 1)
		{
			make_word(&mode_init_word, mode_init_name9, 0, 5, 30, 4, 310, 750, "ON  ", 7, 2, 2);	
		}
		
		mode_init_word.data_cmd_id = 0x110; 
		mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
		mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
		referee_data_pack_handle(0xA5, 0x0301, (uint8_t *)&mode_init_word, sizeof(mode_init_word));		
		
		vTaskDelay(30); 
		
		last_fire_state = FIRE; // 更新历史状态
	}

	// =========================================================
	// 3. 一级Pitch姿态 (Pitch_state) UI 刷新 
	// =========================================================
	static uint8_t last_pitch_state = 0xFF; // 初始设为0xFF

	if (Pitch_state != last_pitch_state)
	{
		if (Pitch_state == 0)
		{
			// 0 为正常低头状态
			make_word(&mode_init_word, mode_init_name4, 0, 5, 30, 4, 310, 800, "DOWN", 7, 2, 2);	
		}
		else if (Pitch_state == 1)
		{
			// 1 为抬头状态，末尾补两个空格以完全覆盖 "DOWN" 的 4 个字符像素
			make_word(&mode_init_word, mode_init_name4, 0, 5, 30, 4, 310, 800, "UP  ", 7, 2, 2);	
		}
		
		mode_init_word.data_cmd_id = 0x110; 
		mode_init_word.sender_id = JudgementData.robot_status_t.robot_id;
		mode_init_word.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
		referee_data_pack_handle(0xA5, 0x0301, (uint8_t *)&mode_init_word, sizeof(mode_init_word));		
		
		vTaskDelay(30); 
		
		last_pitch_state = Pitch_state; // 更新历史状态
	}
	//车身线绘制
	make_line(&car_line,0,car_line_name0,5,4,0,470,0,780,500,1,1);//车身线
	make_line(&car_line,1,car_line_name1,5,4,0,1450,0,1140,500,1,1);//车身线
	//make_line(&car_line,2,car_line_name2,5,10,0,960,90,(uint16_t)(960+60*sin((MG4010.encoder-65000)/10432.792798979947f)),(uint16_t)(90+60*cos(-(MG4010.encoder-65000)/10432.792798979947f)),2,1);//车头方向线
	make_cir(&car_line,3,car_line_name3,5,1,4,1,4,960,90,0,360,0,60,60);//车头方向外圈圆
	make_line(&car_line,4,car_line_name4,5,4,1,50,500,150,900,1,1);//超级电容外圈边框线
	make_line(&car_line,5,car_line_name5,5,94,0,100,507,100,507+SuperCap_rx.capEnergy*1.57,2,1);//超级电容容量条
	car_line.data_cmd_id = 0x104;//绘制七个图形
	car_line.sender_id = JudgementData.robot_status_t.robot_id;
	car_line.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&car_line,sizeof(car_line));
//	
	vTaskDelay(30);
//make_word(&mode_init_word,mode_init_name3,0,6,12,1,860,900,"PITCHANG:",7,1,2);
	//make_num(&num,chas_name,0,5,30,4,430,700,(int32_t)(eulerAngle.yaw*1000),5,2,3);
	make_num(&num,gim_name,1,6,12,1,970,900,(int32_t)(INS_date.ol_Angle[2]*1000),7,2,2);
//超电	/////make_num(&num,volt_name,2,5,30,4,300,800,(int32_t)(PowerData[1]*1000),5,2,3);//
	num.data_cmd_id = 0x103;//绘制字符
	num.sender_id = JudgementData.robot_status_t.robot_id;
	num.receiver_id = 0x100 + JudgementData.robot_status_t.robot_id;
	referee_data_pack_handle(0xA5,0x0301,(uint8_t *)&num,sizeof(num));
	
	vTaskDelay(30);//控制发送频率
} 
void judge_painting(void)
{
	if(rc_ctrl.key.v& KEY_PRESSED_OFFSET_Z)
	{
		judge_painting_init();
		
	}
	else
	{ui_update();
	}
}
