#ifndef _COMMUNICATION_H
#define _COMMUNICATION_H

#include "string.h"
#include "stdint.h"

#define VOFA_MAX_CHANNELS     8      // 最大支持通道数
#define VOFA_BUFFER_SIZE      ((VOFA_MAX_CHANNELS + 1) * 4)  // 缓冲区大小

// 声明全局缓冲区
extern uint8_t vofa_buffer[VOFA_BUFFER_SIZE];

// 函数声明
void Vofa_Send_Multi_Clean(float values[], uint8_t count);
void Vofa_Send_1(float value);
void Vofa_Send_2(float value1, float value2);
void Vofa_Send_3(float value1, float value2, float value3);
void Vofa_Send_4(float value1, float value2, float value3, float value4);
void Vofa_Send_5(float value1, float value2, float value3, float value4, float value5);
void Vofa_Send_6(float value1, float value2, float value3, float value4, float value5, float value6);
void Vofa_Send_7(float value1, float value2, float value3, float value4, float value5, float value6, float value7);
void Vofa_Send_8(float value1, float value2, float value3, float value4, float value5, float value6, float value7, float value8);




void Yaw_Diagnostic_Service(void);

#endif