#ifndef __JUDGE_DATA_H__
#define __JUDGE_DATA_H__

#include "main.h"

#include "stm32f4xx.h"
#include "stm32f4xx_it.h"



#define MAX_SIZE          228    //上传数据最大的长度
#define frameheader_len  5       //帧头长度
#define cmd_len          2       //命令码长度
#define crc_len          2       //CRC16校验

//屏幕分辨率1920x1080
#define SCREEN_WIDTH 1080
#define SCREEN_LENGTH 1920

//图形参数绘制
typedef __packed struct
{
uint8_t figure_name[3];
uint32_t operate_tpye:3;
uint32_t figure_tpye:3;
uint32_t layer:4;
uint32_t color:4;
uint32_t details_a:9;
uint32_t details_b:9;
uint32_t width:10;
uint32_t start_x:11;
uint32_t start_y:11;
uint32_t details_c:10;
uint32_t details_d:11;
uint32_t details_e:11;
}interaction_figure_t;

//客户端绘制图形
typedef __packed struct
{
interaction_figure_t interaction_figure[7];
}interaction_figure_4_t;
//客户端绘制文字

typedef __packed struct
{
interaction_figure_t grapic_data_struct;
uint8_t data[30];
} ext_client_custom_character_t;

//客户端发送消息
typedef __packed struct
{
uint16_t sender_id;
uint16_t receiver_id;
uint8_t user_data[30];
} custom_info_t;

//客户端绘制图形发送

typedef __packed struct
{
uint16_t data_cmd_id;
uint16_t sender_id;
uint16_t receiver_id;
interaction_figure_4_t figure_7_data;
}robot_interaction_data_t;



//客户端绘制文字发送
typedef __packed struct
{
uint16_t data_cmd_id;	//数据段内容ID
uint16_t sender_ID;	//发送者ID
uint16_t receiver_ID;	//接受者ID
ext_client_custom_character_t graphic_custom;//自定义图形数据
}ext_student_interactive_header_data_t_word;	


void make_10speed_graph(robot_interaction_data_t*custom_grapic_draw);
//void make_16speed_graph(ext_student_interactive_header_data_t_graph*custom_grapic_draw);   //画瞄准线
//void make_mode_word(ext_student_interactive_header_data_t_word*custom_grapic_draw,char *str,int type,int color);
//void make_num(ext_student_interactive_header_data_t_graph*custom_grapic_draw,long int exfloat1,int exfloat2,int type,int color);
//void make_cap_word(ext_student_interactive_header_data_t_word*custom_grapic_draw,int type,int color);
//void make_plate_word(ext_student_interactive_header_data_t_word*custom_grapic_draw,char *str,int type,int color);
void referee_data_pack_handle(uint8_t sof,uint16_t cmd_id, uint8_t *p_data, uint16_t len);

#endif 
