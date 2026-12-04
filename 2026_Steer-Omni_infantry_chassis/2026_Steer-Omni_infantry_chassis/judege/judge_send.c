/**
  ****************************(C) COPYRIGHT 2021 HRBUST_AIR****************************
  * @file    Judge_Data.c
	* @brief   DJI裁判系统数据发送函数           
  * @author  JackyJuu , HRBUST_AIR_TEAM , website:www.airclub.tech
	* @Note 	 所有设计裁判系统发送接收函数如下所示
  * @version V1.0.0
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     12-2-2020      JackyJuu            Done
  *  V1.2.0     4-2-2021      JackyJuu            Done
  ****************************(C) COPYRIGHT 2021 HRBUST_AIR****************************
	* @describe DJI裁判系统串口数据
*/
#include "judge_send.h"
#include "judge_analysis.h"
#include <string.h>
#include "crc_check.h"
#include "usart.h"

void make_10speed_graph(robot_interaction_data_t*custom_grapic_draw)   //画瞄准线
{
	  //初始化图形数据变量
	  //自定义图形绘制
		custom_grapic_draw->data_cmd_id=0x0104;//绘制7个图形（内容ID，查询裁判系统手册）
		custom_grapic_draw->sender_id=101;//发送者ID，机器人对应ID，此处为蓝方英雄
	
  
		custom_grapic_draw->receiver_id=0x0165;

		//自定义图像数据
	 {//竖线左
		custom_grapic_draw->figure_7_data.interaction_figure[0].figure_name[0] = 0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].figure_name[1] =0 ;
	custom_grapic_draw->figure_7_data.interaction_figure[0].figure_name[2] = 1;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[0].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[0].figure_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[0].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[0].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[0].details_a=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].details_b=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[0].details_c=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].details_d=200;
		 custom_grapic_draw->figure_7_data.interaction_figure[0].details_e=200;
		 
		custom_grapic_draw->figure_7_data.interaction_figure[0].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_x=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_y=0;
	}
  {//环形高地吊射前哨站
		custom_grapic_draw->figure_7_data.interaction_figure[1].figure_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[1].figure_name[1] = 1;
	custom_grapic_draw->figure_7_data.interaction_figure[1].figure_name[2] = 0;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[1].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[1].figure_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[1].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[1].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[1].details_a=0;
		custom_grapic_draw->figure_7_data.interaction_figure[1].details_b=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[1].details_c=0;
		custom_grapic_draw->figure_7_data.interaction_figure[1].details_d=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[1].details_e=0;
		 
		custom_grapic_draw->figure_7_data.interaction_figure[1].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[1].start_x=SCREEN_LENGTH/1.94;
		custom_grapic_draw->figure_7_data.interaction_figure[1].start_y=SCREEN_WIDTH/2.47;
	}
	{//梯形高地吊射前哨站
		custom_grapic_draw->figure_7_data.interaction_figure[2].figure_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[2].figure_name[1] = 1;
	custom_grapic_draw->figure_7_data.interaction_figure[2].figure_name[2] = 0;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[2].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[2].figure_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[2].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[2].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[2].details_a=0;
		custom_grapic_draw->figure_7_data.interaction_figure[2].details_b=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[2].details_c=0;
		custom_grapic_draw->figure_7_data.interaction_figure[2].details_d=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[2].details_e=0;
		 
		custom_grapic_draw->figure_7_data.interaction_figure[2].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[2].start_x=SCREEN_LENGTH/1.94;
		custom_grapic_draw->figure_7_data.interaction_figure[2].start_y=SCREEN_WIDTH/2.47;
	}
	{//敌方梯形吊射敌方基地
		custom_grapic_draw->figure_7_data.interaction_figure[3].figure_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[3].figure_name[1] = 1;
	custom_grapic_draw->figure_7_data.interaction_figure[3].figure_name[2] = 0;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[3].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[3].figure_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[3].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[3].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[3].details_a=0;
		custom_grapic_draw->figure_7_data.interaction_figure[3].details_b=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[3].details_c=0;
		custom_grapic_draw->figure_7_data.interaction_figure[3].details_d=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[3].details_e=0;
		 
		custom_grapic_draw->figure_7_data.interaction_figure[3].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[3].start_x=SCREEN_LENGTH/1.94;
		custom_grapic_draw->figure_7_data.interaction_figure[3].start_y=SCREEN_WIDTH/2.47;
	}	
	{
				custom_grapic_draw->figure_7_data.interaction_figure[4].figure_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[4].figure_name[1] = 1;
	custom_grapic_draw->figure_7_data.interaction_figure[4].figure_name[2] = 0;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[4].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[4].figure_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[4].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[4].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[4].details_a=0;
		custom_grapic_draw->figure_7_data.interaction_figure[4].details_b=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[4].details_c=0;
		custom_grapic_draw->figure_7_data.interaction_figure[4].details_d=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[4].details_e=0;
		 
		custom_grapic_draw->figure_7_data.interaction_figure[4].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[4].start_x=SCREEN_LENGTH/1.94;
		custom_grapic_draw->figure_7_data.interaction_figure[4].start_y=SCREEN_WIDTH/2.47;
	}
	{//竖线右
				custom_grapic_draw->figure_7_data.interaction_figure[5].figure_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[5].figure_name[1] = 1;
	custom_grapic_draw->figure_7_data.interaction_figure[5].figure_name[2] = 0;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[5].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[5].figure_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[5].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[5].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[5].details_a=0;
		custom_grapic_draw->figure_7_data.interaction_figure[5].details_b=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[5].details_c=0;
		custom_grapic_draw->figure_7_data.interaction_figure[5].details_d=0;
		 custom_grapic_draw->figure_7_data.interaction_figure[5].details_e=0;
		 
		custom_grapic_draw->figure_7_data.interaction_figure[5].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[5].start_x=SCREEN_LENGTH/1.94;
		custom_grapic_draw->figure_7_data.interaction_figure[5].start_y=SCREEN_WIDTH/2.47;
	}
}

/*
void make_16speed_graph(ext_student_interactive_header_data_t_graph*custom_grapic_draw)   //画瞄准线
{
	  //初始化图形数据变量
	  //自定义图形绘制
		custom_grapic_draw->data_cmd_id=0x0103;//绘制5个图形（内容ID，查询裁判系统手册）
		custom_grapic_draw->sender_ID=JudgementData.game_robot_state_t.robot_id;//发送者ID，机器人对应ID，此处为蓝方英雄
  	if(JudgementData.game_robot_state_t.robot_id==101)
		custom_grapic_draw->receiver_ID=0x0165;
		else if(JudgementData.game_robot_state_t.robot_id==1)
		custom_grapic_draw->receiver_ID=0x0101;
		//自定义图像数据
	 {
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[1] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[2] = 0;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[0].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[0].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[0].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_x=SCREEN_LENGTH/2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_y=SCREEN_WIDTH/2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_x=SCREEN_LENGTH/2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_y=SCREEN_WIDTH/2-160;
		custom_grapic_draw->figure_7_data.interaction_figure[0].radius=0;
	}
  {
		custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_name[1] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_name[2] = 1;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[1].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[1].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[1].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[1].start_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[1].end_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[1].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[1].start_x=SCREEN_LENGTH/2-40;
		custom_grapic_draw->figure_7_data.interaction_figure[1].start_y=SCREEN_WIDTH/2-30;
		custom_grapic_draw->figure_7_data.interaction_figure[1].end_x=SCREEN_LENGTH/2+40;
		custom_grapic_draw->figure_7_data.interaction_figure[1].end_y=SCREEN_WIDTH/2-30;
		custom_grapic_draw->figure_7_data.interaction_figure[1].radius=0;
	}
	{
		custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_name[1] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_name[2] = 2;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[2].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[2].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[2].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[2].start_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[2].end_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[2].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[2].start_x=SCREEN_LENGTH/2-30;
		custom_grapic_draw->figure_7_data.interaction_figure[2].start_y=SCREEN_WIDTH/2-40;
		custom_grapic_draw->figure_7_data.interaction_figure[2].end_x=SCREEN_LENGTH/2+30;
		custom_grapic_draw->figure_7_data.interaction_figure[2].end_y=SCREEN_WIDTH/2-40;
		custom_grapic_draw->figure_7_data.interaction_figure[2].radius=0;
	}
	{
		custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_name[1] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_name[2] = 3;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[3].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[3].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[3].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[3].start_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[3].end_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[3].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[3].start_x=SCREEN_LENGTH/2-20;
		custom_grapic_draw->figure_7_data.interaction_figure[3].start_y=SCREEN_WIDTH/2-50;
		custom_grapic_draw->figure_7_data.interaction_figure[3].end_x=SCREEN_LENGTH/2+20;
		custom_grapic_draw->figure_7_data.interaction_figure[3].end_y=SCREEN_WIDTH/2-50;
		custom_grapic_draw->figure_7_data.interaction_figure[3].radius=0;
	}	
	{
		custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_name[0] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_name[1] = 1;
		custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_name[2] = 4;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[4].operate_tpye=1;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[4].layer=1;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[4].color=1;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[4].start_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[4].end_angle=0;
		custom_grapic_draw->figure_7_data.interaction_figure[4].width=1;
		custom_grapic_draw->figure_7_data.interaction_figure[4].start_x=SCREEN_LENGTH/2-20;
		custom_grapic_draw->figure_7_data.interaction_figure[4].start_y=SCREEN_WIDTH/2-120;
		custom_grapic_draw->figure_7_data.interaction_figure[4].end_x=SCREEN_LENGTH/2+20;
		custom_grapic_draw->figure_7_data.interaction_figure[4].end_y=SCREEN_WIDTH/2-120;
		custom_grapic_draw->figure_7_data.interaction_figure[4].radius=0;
	}
}


void make_mode_word(ext_student_interactive_header_data_t_word*custom_grapic_draw,char *str,int type,int color)
{
	  //初始化图形数据变量
	  //自定义图形绘制
		custom_grapic_draw->data_cmd_id=0x0110;//绘制文字
		custom_grapic_draw->sender_ID=JudgementData.game_robot_state_t.robot_id;//发送者ID，机器人对应ID，此处为蓝方英雄
  	if(JudgementData.game_robot_state_t.robot_id==101)
		custom_grapic_draw->receiver_ID=0x0165;
		else if(JudgementData.game_robot_state_t.robot_id==1)
		custom_grapic_draw->receiver_ID=0x0101;
		//自定义图像数据
	{
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[0] = 2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[1] = 2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[2] = 1;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[0].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_tpye=7;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[0].layer=2;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[0].color=color;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_angle=25;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_angle=sizeof(str);
		custom_grapic_draw->figure_7_data.interaction_figure[0].width=3;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_x=SCREEN_LENGTH/3.5;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_y=SCREEN_WIDTH/7.5;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_x=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_y=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].radius=0;
	}
	//存入文字
	memset(custom_grapic_draw->graphic_custom.data,0,30);  //存储数据的数组清零

	memcpy(custom_grapic_draw->graphic_custom.data,str,strlen(str));

}

void make_cap_word(ext_student_interactive_header_data_t_word*custom_grapic_draw,int type,int color)
{
	  //初始化图形数据变量
	  //自定义图形绘制
		custom_grapic_draw->data_cmd_id=0x0110;//绘制文字
		custom_grapic_draw->sender_ID=JudgementData.game_robot_state_t.robot_id;//发送者ID，机器人对应ID，此处为蓝方英雄
  	if(JudgementData.game_robot_state_t.robot_id==101)
		custom_grapic_draw->receiver_ID=0x0165;
		else if(JudgementData.game_robot_state_t.robot_id==1)
		custom_grapic_draw->receiver_ID=0x0101;
		//自定义图像数据
	{
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[0] = 2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[1] = 3;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[2] = 1;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[0].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_tpye=7;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[0].layer=2;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[0].color=color;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_angle=25;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_angle=4;
		custom_grapic_draw->figure_7_data.interaction_figure[0].width=3;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_x=SCREEN_LENGTH/1.73;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_y=SCREEN_WIDTH/7.5;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_x=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_y=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].radius=0;
	}
	//存入文字
	memset(custom_grapic_draw->graphic_custom.data,0,30);  //存储数据的数组清零

	memcpy(custom_grapic_draw->graphic_custom.data,"CAP:",4);

}

void make_plate_word(ext_student_interactive_header_data_t_word*custom_grapic_draw,char *str,int type,int color)
{
	  //初始化图形数据变量
	  //自定义图形绘制
		custom_grapic_draw->data_cmd_id=0x0110;//绘制文字
		custom_grapic_draw->sender_ID=JudgementData.game_robot_state_t.robot_id;//发送者ID，机器人对应ID，此处为蓝方英雄
  	if(JudgementData.game_robot_state_t.robot_id==101)
		custom_grapic_draw->receiver_ID=0x0165;
		else if(JudgementData.game_robot_state_t.robot_id==01)
		custom_grapic_draw->receiver_ID=0x0101;
		//自定义图像数据
	{
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[0] = 2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[1] = 4;
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[2] = 1;//图形名
		//上面三个字节代表的是图形名，用于图形索引，可自行定义
		custom_grapic_draw->figure_7_data.interaction_figure[0].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
		custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_tpye=7;//图形类型，0为直线，其他的查看用户手册
		custom_grapic_draw->figure_7_data.interaction_figure[0].layer=2;//图层数
		custom_grapic_draw->figure_7_data.interaction_figure[0].color=color;//颜色
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_angle=15;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_angle=sizeof(str);
		custom_grapic_draw->figure_7_data.interaction_figure[0].width=2;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_x=SCREEN_LENGTH/1.6;
		custom_grapic_draw->figure_7_data.interaction_figure[0].start_y=SCREEN_WIDTH/30;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_x=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].end_y=0;
		custom_grapic_draw->figure_7_data.interaction_figure[0].radius=0;
	}
	//存入文字
	memset(custom_grapic_draw->graphic_custom.data,0,30);  //存储数据的数组清零

	memcpy(custom_grapic_draw->graphic_custom.data,str,strlen(str));

}


void make_num(ext_student_interactive_header_data_t_graph*custom_grapic_draw,long int exfloat1,int exfloat2,int type,int color)
{
	  //初始化图形数据变量
	  //自定义图形绘制
		custom_grapic_draw->data_cmd_id=0x0104;//绘制7个图
		custom_grapic_draw->sender_ID=JudgementData.game_robot_state_t.robot_id;//发送者ID，机器人对应ID，此处为蓝方英雄
  	if(JudgementData.game_robot_state_t.robot_id==101)
		custom_grapic_draw->receiver_ID=0x0165;
		else if(JudgementData.game_robot_state_t.robot_id==1)
		custom_grapic_draw->receiver_ID=0x0101;
		//自定义图像数据
		{//电容
			custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_name[2] = 0;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[0].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[0].graphic_tpye=5;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[0].layer=3;//图层数
			custom_grapic_draw->figure_7_data.interaction_figure[0].color=color;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[0].start_angle=25;
			custom_grapic_draw->figure_7_data.interaction_figure[0].end_angle=4;
			custom_grapic_draw->figure_7_data.interaction_figure[0].width=3;
			custom_grapic_draw->figure_7_data.interaction_figure[0].start_x=SCREEN_LENGTH/1.6;
			custom_grapic_draw->figure_7_data.interaction_figure[0].start_y=SCREEN_WIDTH/7.5;
			custom_grapic_draw->figure_7_data.interaction_figure[0].radius=(exfloat1<<22)>>22;
			custom_grapic_draw->figure_7_data.interaction_figure[0].end_x=(exfloat1<<11)>>21;
			custom_grapic_draw->figure_7_data.interaction_figure[0].end_y=exfloat1>>21;
		}
		{//yaw角度
			custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_name[2] = 1;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[1].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[1].graphic_tpye=6;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[1].layer=3;//图层数
			custom_grapic_draw->figure_7_data.interaction_figure[1].color=8;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[1].start_angle=20;
			custom_grapic_draw->figure_7_data.interaction_figure[1].end_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[1].width=2.5;
			custom_grapic_draw->figure_7_data.interaction_figure[1].start_x=SCREEN_LENGTH/2.1;
			custom_grapic_draw->figure_7_data.interaction_figure[1].start_y=SCREEN_WIDTH/30;
			custom_grapic_draw->figure_7_data.interaction_figure[1].radius=(exfloat2<<22)>>22;
			custom_grapic_draw->figure_7_data.interaction_figure[1].end_x=(exfloat2<<11)>>21;
			custom_grapic_draw->figure_7_data.interaction_figure[1].end_y=exfloat2>>21;
		}
		{//视觉大小装甲识别指示
			custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_name[2] = 2;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[2].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[2].graphic_tpye=1;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[2].layer=3;//图层数
			if(RecBuffStu.mode==0)
			  custom_grapic_draw->figure_7_data.interaction_figure[2].color=8;//颜色
			else
				custom_grapic_draw->figure_7_data.interaction_figure[2].color=2;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[2].start_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[2].end_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[2].width=4;
			custom_grapic_draw->figure_7_data.interaction_figure[2].start_x=SCREEN_LENGTH/90;
			custom_grapic_draw->figure_7_data.interaction_figure[2].start_y=SCREEN_WIDTH/2;
			custom_grapic_draw->figure_7_data.interaction_figure[2].radius=0;
			if(armor==1)//大装甲板
			{
				custom_grapic_draw->figure_7_data.interaction_figure[2].end_x=SCREEN_LENGTH/90+60;
				custom_grapic_draw->figure_7_data.interaction_figure[2].end_y=SCREEN_WIDTH/2+30;
			}
			else 
			{
				custom_grapic_draw->figure_7_data.interaction_figure[2].end_x=SCREEN_LENGTH/90+30;
				custom_grapic_draw->figure_7_data.interaction_figure[2].end_y=SCREEN_WIDTH/2+30;
			}
		}
		{
			custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_name[2] = 3;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[3].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[3].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[3].layer=3;//图层数
			custom_grapic_draw->figure_7_data.interaction_figure[3].color=8;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[3].start_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[3].end_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[3].width=2;
			custom_grapic_draw->figure_7_data.interaction_figure[3].start_x=SCREEN_LENGTH/2.6;
			custom_grapic_draw->figure_7_data.interaction_figure[3].start_y=0;
			custom_grapic_draw->figure_7_data.interaction_figure[3].radius=0;
			custom_grapic_draw->figure_7_data.interaction_figure[3].end_x=SCREEN_LENGTH/2.35;
			custom_grapic_draw->figure_7_data.interaction_figure[3].end_y=SCREEN_WIDTH/9.5;
		}
		{
			custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_name[2] = 4;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[4].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[4].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[4].layer=3;//图层数
			custom_grapic_draw->figure_7_data.interaction_figure[4].color=8;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[4].start_angle=20;
			custom_grapic_draw->figure_7_data.interaction_figure[4].end_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[4].width=2;
			custom_grapic_draw->figure_7_data.interaction_figure[4].start_x=SCREEN_LENGTH/1.6;
			custom_grapic_draw->figure_7_data.interaction_figure[4].start_y=0;
			custom_grapic_draw->figure_7_data.interaction_figure[4].radius=0;
			custom_grapic_draw->figure_7_data.interaction_figure[4].end_x=SCREEN_LENGTH/1.69;
			custom_grapic_draw->figure_7_data.interaction_figure[4].end_y=SCREEN_WIDTH/9.5;
		}
		{
			custom_grapic_draw->figure_7_data.interaction_figure[5].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[5].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[5].graphic_name[2] = 5;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[5].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[5].graphic_tpye=0;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[5].layer=3;//图层数
			custom_grapic_draw->figure_7_data.interaction_figure[5].color=8;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[5].start_angle=20;
			custom_grapic_draw->figure_7_data.interaction_figure[5].end_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[5].width=2.5;
			custom_grapic_draw->figure_7_data.interaction_figure[5].start_x=0;
			custom_grapic_draw->figure_7_data.interaction_figure[5].start_y=0;
			custom_grapic_draw->figure_7_data.interaction_figure[5].radius=0;
			custom_grapic_draw->figure_7_data.interaction_figure[5].end_x=0;
			custom_grapic_draw->figure_7_data.interaction_figure[5].end_y=0;
		}
		{//摩擦轮速度调整
			custom_grapic_draw->figure_7_data.interaction_figure[6].graphic_name[0] = 3;
			custom_grapic_draw->figure_7_data.interaction_figure[6].graphic_name[1] = 0;
			custom_grapic_draw->figure_7_data.interaction_figure[6].graphic_name[2] = 6;//图形名
			//上面三个字节代表的是图形名，用于图形索引，可自行定义
			custom_grapic_draw->figure_7_data.interaction_figure[6].operate_tpye=type;//图形操作，0：空操作；1：增加；2：修改；3：删除；
			custom_grapic_draw->figure_7_data.interaction_figure[6].graphic_tpye=6;//图形类型，0为直线，其他的查看用户手册
			custom_grapic_draw->figure_7_data.interaction_figure[6].layer=3;//图层数
			if(speed_adjust==0)
			 custom_grapic_draw->figure_7_data.interaction_figure[6].color=2;//颜色
			else
			 custom_grapic_draw->figure_7_data.interaction_figure[6].color=1;//颜色
			custom_grapic_draw->figure_7_data.interaction_figure[6].start_angle=20;
			custom_grapic_draw->figure_7_data.interaction_figure[6].end_angle=0;
			custom_grapic_draw->figure_7_data.interaction_figure[6].width=2.5;
			custom_grapic_draw->figure_7_data.interaction_figure[6].start_x=SCREEN_LENGTH/90;
			custom_grapic_draw->figure_7_data.interaction_figure[6].start_y=SCREEN_WIDTH/1.5;
			custom_grapic_draw->figure_7_data.interaction_figure[6].radius=(speed_adjust<<22)>>22;
			custom_grapic_draw->figure_7_data.interaction_figure[6].end_x=(speed_adjust<<11)>>21;
			custom_grapic_draw->figure_7_data.interaction_figure[6].end_y=speed_adjust>>21;
		}
}



*/
uint8_t seq=0;

void referee_data_pack_handle(uint8_t sof,uint16_t cmd_id, uint8_t *p_data, uint16_t leng)
{
	unsigned char i=i;
	uint8_t tx_buff[MAX_SIZE];
	uint16_t frame_length = frameheader_len + cmd_len + leng + crc_len;   //数据帧长度	

	memset(tx_buff,0,frame_length);  //存储数据的数组清零
	
	/*****帧头打包*****/
	tx_buff[0] = sof;//数据帧起始字节
	memcpy(&tx_buff[1],(uint8_t*)&leng, sizeof(leng));//数据帧中data的长度
	tx_buff[3] = seq;//包序号
	Append_CRC8_Check_Sum(tx_buff,frameheader_len);  //帧头校验CRC8

	/*****命令码打包*****/
	memcpy(&tx_buff[frameheader_len],(uint8_t*)&cmd_id, cmd_len);
	
	/*****数据打包*****/
	memcpy(&tx_buff[frameheader_len+cmd_len], p_data, leng);
	Append_CRC16_Check_Sum(tx_buff,frame_length);  //一帧数据校验CRC16

	if (seq == 0xff) seq=0;
  else seq++;
	
	/*****数据上传*****/
//	USART_ClearFlag(USART3,USART_FLAG_TC);
//	for(i=0;i<frame_length;i++)
//	{
//    USART_SendData(USART3,tx_buff[i]);
//		while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET);
//	}




// 清除传输完成标志位
__HAL_UART_CLEAR_FLAG(&huart1, UART_FLAG_TC);

for (int i = 0; i < frame_length; i++) {
    // 发送数据
    HAL_UART_Transmit(&huart1, &tx_buff[i], 1, HAL_MAX_DELAY);

    // 等待传输完成
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET);
}


//// 清除传输完成标志位
//__HAL_UART_CLEAR_FLAG(&huart6, UART_FLAG_TC);

// //使用DMA传输发送数据
//HAL_UART_Transmit_DMA(&huart6, tx_buff, frame_length);

//// 等待传输完成
//while (__HAL_UART_GET_FLAG(&huart6, UART_FLAG_TC) == RESET);

}

