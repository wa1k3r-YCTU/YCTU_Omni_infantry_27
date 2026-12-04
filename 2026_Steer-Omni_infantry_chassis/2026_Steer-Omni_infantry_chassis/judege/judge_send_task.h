#ifndef _JUDGE_TASK_H_
#define _JUDGE_TASK_H_

#include "main.h"

#include "stm32f4xx.h"
#include "stm32f4xx_it.h"

#include "gimbal_behaviour.h"
#include "chassis_behaviour.h"
#include "Judge_send.h"

void Judge_Task(void *pvParameters);

#endif

