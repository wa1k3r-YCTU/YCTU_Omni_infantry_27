#ifndef _SMC_H_
#define _SMC_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// SMC结构体
typedef struct {
    float C;
    float K;
    float ref;          // 初始目标值
    float error_eps;    // 误差下限
    float u_max;        // 输出最大值
    float J;            // 估计惯量
    float epsilon;      // 滑模参数
    
    // 内部状态
    float error;
    float error_last;
    float dref;         // 目标值一阶导
    float ddref;        // 目标值二阶导
    float refl;         // 上一次的目标值
    float s;            // 滑模面
    
    // 输出
    float u;
} SMC_HandleTypeDef;

// 初始化函数
void SMC_Init(SMC_HandleTypeDef *hsmc, float C, float K, float ref, 
              float error_eps, float u_max, float J, float epsilon);

// 更新函数
void SMC_Tick(SMC_HandleTypeDef *hsmc, float angle_now, float angle_vel);

// 全局实例声明
extern SMC_HandleTypeDef YawSMC;

#ifdef __cplusplus
}
#endif

#endif /* _SMC_H_ */