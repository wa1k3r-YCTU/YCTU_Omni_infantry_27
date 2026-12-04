#include "steer_improvement.h"
#include "math.h"

AntiSteerParams_Typedef AntiSteer_Params = {
    .max_error = 90.0f,          // 最大允许45度误差
    .max_attenuation = 0.3f,     // 最大衰减到30%速度
    .min_attenuation = 1.0f,     // 最小衰减为100%（不衰减）
    .threshold1 = 15.0f,         // 15度开始衰减
    .threshold2 = 70.0f          // 45度衰减到最大
};
// 防打舵速度衰减函数
fp32 AntiSteer_SpeedAttenuation(fp32 error_angle, fp32 target_speed) {
    fp32 abs_error = fabsf(error_angle);
    fp32 attenuation_factor = 1.0f;
    
    if (abs_error <= AntiSteer_Params.threshold1) {
        // 误差小于阈值1，不衰减
        attenuation_factor = AntiSteer_Params.min_attenuation;
    } 
    else if (abs_error >= AntiSteer_Params.threshold2) {
        // 误差大于阈值2，最大衰减
        attenuation_factor = AntiSteer_Params.max_attenuation;
    } 
    else {
        // 误差在阈值1和阈值2之间，线性衰减
        fp32 error_range = AntiSteer_Params.threshold2 - AntiSteer_Params.threshold1;
        fp32 current_error = abs_error - AntiSteer_Params.threshold1;
        fp32 attenuation_range = AntiSteer_Params.min_attenuation - AntiSteer_Params.max_attenuation;
        
        attenuation_factor = AntiSteer_Params.min_attenuation - 
                           (current_error / error_range) * attenuation_range;
    }
    
    return target_speed * attenuation_factor;
}