#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 三个电机速度环共用的简单 PID 控制器。 */
typedef struct {
    float kp;
    float ki;
    float kd;

    float target;
    float feedback;
    float error;
    float last_error;

    float integral;
    float integral_max;

    float output;
    float output_max;
    float output_min;

    /* 控制周期，单位秒。 */
    float dt;
} PID_TypeDef;

/* PID 对外接口。 */
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float dt, float output_max);
void PID_SetTarget(PID_TypeDef *pid, float target);
float PID_Calculate(PID_TypeDef *pid, float feedback);
void PID_Reset(PID_TypeDef *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
