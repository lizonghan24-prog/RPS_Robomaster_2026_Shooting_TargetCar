#include "pid.h"

/* 初始化一个 PID 控制器的参数、限幅和运行时状态。 */
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float dt, float output_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt = dt;

    pid->output_max = output_max;
    pid->output_min = -output_max;
    pid->integral_max = output_max;

    pid->target = 0;
    pid->feedback = 0;
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->output = 0;
}

/* 更新目标值，但不清空已经积累的积分项。 */
void PID_SetTarget(PID_TypeDef *pid, float target)
{
    pid->target = target;
}

/* 执行一次 PID 计算，包含积分抗饱和与输出限幅。 */
float PID_Calculate(PID_TypeDef *pid, float feedback)
{
    float p_out;
    float i_out;
    float d_out;
    float sum_out;

    pid->feedback = feedback;
    pid->error = pid->target - pid->feedback;

    p_out = pid->kp * pid->error;

    pid->integral += pid->error * pid->dt;
    sum_out = p_out + pid->ki * pid->integral +
              pid->kd * (pid->error - pid->last_error) / pid->dt;

    /* 如果继续积分只会让输出更饱和，就冻结本次积分。 */
    if ((sum_out > pid->output_max) || (sum_out < pid->output_min))
    {
        if (((sum_out > pid->output_max) && (pid->error > 0)) ||
            ((sum_out < pid->output_min) && (pid->error < 0)))
        {
            pid->integral -= pid->error * pid->dt;
        }
    }

    if (pid->integral > pid->integral_max)
    {
        pid->integral = pid->integral_max;
    }
    if (pid->integral < -pid->integral_max)
    {
        pid->integral = -pid->integral_max;
    }

    i_out = pid->ki * pid->integral;
    d_out = pid->kd * (pid->error - pid->last_error) / pid->dt;

    pid->output = p_out + i_out + d_out;

    if (pid->output > pid->output_max)
    {
        pid->output = pid->output_max;
    }
    if (pid->output < pid->output_min)
    {
        pid->output = pid->output_min;
    }

    pid->last_error = pid->error;

    return pid->output;
}

/* 清空动态项，但保留 PID 参数本身不变。 */
void PID_Reset(PID_TypeDef *pid)
{
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->output = 0;
}
