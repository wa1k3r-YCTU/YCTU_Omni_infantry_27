#ifndef _STEER_IMPROVEMENT_H
#define _STEER_IMPROVEMENT_H

#include "struct_typedef.h"


typedef struct {
    fp32 max_error;      // 最大允许误差（度）
    fp32 max_attenuation; // 最大衰减比例（0-1）
    fp32 min_attenuation; // 最小衰减比例（0-1）
    fp32 threshold1;     // 误差阈值1（开始衰减）
    fp32 threshold2;     // 误差阈值2（最大衰减）
} AntiSteerParams_Typedef;


extern AntiSteerParams_Typedef AntiSteer_Params;
fp32 AntiSteer_SpeedAttenuation(fp32 error_angle, fp32 target_speed);
#endif