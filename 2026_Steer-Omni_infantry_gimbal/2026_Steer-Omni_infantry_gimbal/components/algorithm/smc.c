
//滑膜控制
#include "smc.h"
#include <math.h>

// 全局实例定义
SMC_HandleTypeDef YawSMC = {0};

// 静态辅助函数
static int8_t SMC_Signal(float y) {
    if (y > 0)
        return 1;
    else if (y == 0)
        return 0;
    else
        return -1;
}

static float SMC_Sat(float y) {
    if (fabsf(y) <= 1)
        return y;
    else
        return (float)SMC_Signal(y);
}

// 初始化函数
void SMC_Init(SMC_HandleTypeDef *hsmc, float C, float K, float ref, 
              float error_eps, float u_max, float J, float epsilon) {
    if (hsmc == 0) return;
    
    hsmc->C = C;
    hsmc->K = K;
    hsmc->ref = ref;
    hsmc->error_eps = error_eps;
    hsmc->u_max = u_max;
    hsmc->J = J;
    hsmc->epsilon = epsilon;
    
    // 初始化状态变量
    hsmc->error = 0;
    hsmc->error_last = 0;
    hsmc->dref = 0;
    hsmc->ddref = 0;
    hsmc->refl = 0;
    hsmc->s = 0;
    hsmc->u = 0;
}

// 更新函数
void SMC_Tick(SMC_HandleTypeDef *hsmc, float angle_now, float angle_vel) {
    if (hsmc == 0) return;
    
    // 计算误差
    hsmc->error = angle_now - hsmc->ref;
    
    // 误差下限处理
    if (fabsf(hsmc->error) < hsmc->error_eps) {
        hsmc->u = 0;
        return;
    }
    
    // 计算目标值导数和二阶导数
    hsmc->dref = (hsmc->ref - hsmc->refl);
    hsmc->ddref = (hsmc->ref - hsmc->refl) - hsmc->dref;
    
    // 计算滑模面
    hsmc->s = hsmc->C * hsmc->error + (angle_vel - hsmc->dref);
    
    // 计算控制量
    hsmc->u = hsmc->J * (hsmc->ddref - hsmc->C * (angle_vel - hsmc->dref) - 
                        hsmc->epsilon * SMC_Sat(hsmc->s) - hsmc->K * hsmc->s);
    
    // 控制量限幅
    if (hsmc->u > hsmc->u_max)
        hsmc->u = hsmc->u_max;
    else if (hsmc->u < -hsmc->u_max)
        hsmc->u = -hsmc->u_max;
    
    // 更新状态
    hsmc->refl = hsmc->ref;
}