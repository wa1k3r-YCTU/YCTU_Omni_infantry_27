#include "communication.h"
#include <string.h>
#include <stdint.h>
#include <usart.h>
#include <stdarg.h>



// 全局缓冲区定义
uint8_t vofa_buffer[VOFA_BUFFER_SIZE];

// 核心发送函数
void Vofa_Send_Multi_Clean(float values[], uint8_t count)
{
    if (count == 0 || count > VOFA_MAX_CHANNELS) {
        return;
    }
                                        
    // 将浮点数数组直接拷贝到缓冲区
    memcpy(vofa_buffer, values, count * sizeof(float));
    
    // 添加结束标志
    const uint8_t end_marker[4] = {0x00, 0x00, 0x80, 0x7F};
    memcpy(&vofa_buffer[count * sizeof(float)], end_marker, 4);
    
    HAL_UART_Transmit_DMA(&huart1, vofa_buffer, count * sizeof(float) + 4);
}

// 包装函数：发送单个值
void Vofa_Send_1(float value)
{
    float data[1] = {value};
    Vofa_Send_Multi_Clean(data, 1);
}

// 包装函数：发送两个值
void Vofa_Send_2(float value1, float value2)
{
    float data[2] = {value1, value2};
    Vofa_Send_Multi_Clean(data, 2);
}

// 包装函数：发送三个值
void Vofa_Send_3(float value1, float value2, float value3)
{
    float data[3] = {value1, value2, value3};
    Vofa_Send_Multi_Clean(data, 3);
}
// 包装函数：发送四个值
void Vofa_Send_4(float value1, float value2, float value3, float value4)
{
    float data[4] = {value1, value2, value3, value4};
    Vofa_Send_Multi_Clean(data, 4);
}

// 包装函数：发送五个值
void Vofa_Send_5(float value1, float value2, float value3, float value4, float value5)
{
    float data[5] = {value1, value2, value3, value4, value5};
    Vofa_Send_Multi_Clean(data, 5);
}

// 包装函数：发送六个值
void Vofa_Send_6(float value1, float value2, float value3, float value4, float value5, float value6)
{
    float data[6] = {value1, value2, value3, value4, value5, value6};
    Vofa_Send_Multi_Clean(data, 6);
}

// 包装函数：发送七个值
void Vofa_Send_7(float value1, float value2, float value3, float value4, float value5, float value6, float value7)
{
    float data[7] = {value1, value2, value3, value4, value5, value6, value7};
    Vofa_Send_Multi_Clean(data, 7);
}

// 包装函数：发送八个值
void Vofa_Send_8(float value1, float value2, float value3, float value4, float value5, float value6, float value7, float value8)
{
    float data[8] = {value1, value2, value3, value4, value5, value6, value7, value8};
    Vofa_Send_Multi_Clean(data, 8);
}

