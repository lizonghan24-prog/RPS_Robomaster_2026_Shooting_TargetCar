/**
  ******************************************************************************
  * @file    example.c
  * @brief   使用示例 - 展示如何使用电机控制框架
  ******************************************************************************
  * 
  * 本文件展示了如何使用电机控制框架完成以下任务：
  * 1. 基本的底盘运动控制
  * 2. 6020电机负载控制
  * 3. 轨道尽头检测和停止
  * 
  */

#include "motor.h"
#include "app.h"

/*
 * ============================================================================
 * 示例1: 基本的底盘前进和停止
 * ============================================================================
 */
/* 最基础的运动示例：前进一段时间后停止。 */
void Example_BasicMotion(void)
{
    /* 前进，速度为500 rpm */
    Chassis_MoveForward(500);
    
    /* 延迟一段时间 */
    HAL_Delay(2000);
    
    /* 停止 */
    Chassis_Stop();
}

/*
 * ============================================================================
 * 示例2: 底盘来回运动
 * ============================================================================
 */
/* 利用镜像布置的 3508 双电机做一次往返运动。 */
void Example_BackForth(void)
{
    /* 前进3秒 */
    Chassis_MoveForward(600);
    HAL_Delay(3000);
    
    /* 停止200ms */
    Chassis_Stop();
    HAL_Delay(200);
    
    /* 后退2秒 */
    Chassis_MoveBackward(400);
    HAL_Delay(2000);
    
    /* 停止 */
    Chassis_Stop();
}

/*
 * ============================================================================
 * 示例3: 动态改变速度
 * ============================================================================
 */
/* 演示平移速度的逐步升高与降低。 */
void Example_DynamicSpeed(void)
{
    int16_t speed = 0;
    
    /* 逐步加速到1500 rpm */
    for (speed = 0; speed <= 1500; speed += 100)
    {
        Chassis_Control(speed);
        HAL_Delay(100);
    }
    
    /* 保持最高速2秒 */
    HAL_Delay(2000);
    
    /* 逐步减速 */
    for (speed = 1500; speed >= 0; speed -= 100)
    {
        Chassis_Control(speed);
        HAL_Delay(100);
    }
}

/*
 * ============================================================================
 * 示例4: 6020电机控制（搭配）
 * ============================================================================
 * 
 * 场景：当底盘移动时，同时控制6020电机进行负载操作
 */
/* 同时控制底盘平移和 6020 负载电机。 */
void Example_With6020Control(void)
{
    /* 前进底盘 */
    Chassis_MoveForward(400);
    
    /* 同时启动6020电机，速度500 rpm */
    Motor_6020_SetSpeed(500);
    
    /* 运行3秒 */
    HAL_Delay(3000);
    
    /* 停止6020 */
    Motor_6020_SetSpeed(0);
    
    /* 停止底盘 */
    Chassis_Stop();
}

/*
 * ============================================================================
 * 示例5: 轨道检测和自动停止
 * ============================================================================
 * 
 * 说明：当靶车到达轨道尽头（PA2或PA3触发），自动停止
 * 这个功能在App_Control()中已经实现，这里只是展示流程
 */
/* 演示 PA2/PA3 触发后，应用层如何自动停车。 */
void Example_TrackDetection(void)
{
    /* 启动前进 */
    Chassis_MoveForward(500);
    
    /* app.c中的App_Control()会持续监测轨道检测标志
     * 当PAx被触发时，TrackEnd_Callback()会被调用
     * 然后App_Control()会自动停止底盘
     */
    
    /* 此处只需要让主循环继续运行 */
    while (1)
    {
        App_Control();  /* 这会检查轨道标志并自动停止 */
        if (Motor_GetSpeed(&motor_3508_left) == 0)
        {
            /* 底盘已停止，可以退出 */
            break;
        }
    }
}

/*
 * ============================================================================
 * 示例6: 电机状态监测
 * ============================================================================
 */
/* 底盘运动过程中轮询电机在线状态和速度反馈。 */
void Example_MotorMonitoring(void)
{
    uint32_t tick = HAL_GetTick();
    
    /* 启动底盘 */
    Chassis_MoveForward(500);
    
    /* 监测电机状态 */
    while (HAL_GetTick() - tick < 5000)
    {
        App_Control();
        
        /* 检查电机在线状态 */
        if (!Motor_IsOnline(&motor_3508_left))
        {
            /* 左电机离线 */
            Chassis_Stop();
            break;
        }
        
        if (!Motor_IsOnline(&motor_3508_right))
        {
            /* 右电机离线 */
            Chassis_Stop();
            break;
        }
        
        /* 获取当前速度 */
        int16_t left_speed = Motor_GetSpeed(&motor_3508_left);
        int16_t right_speed = Motor_GetSpeed(&motor_3508_right);
        
        /* 可以在这里添加串口输出进行调试 */
        /* printf("Left: %d rpm, Right: %d rpm\n", left_speed, right_speed); */
    }
    
    Chassis_Stop();
}

/*
 * ============================================================================
 * 示例7: PID参数调试
 * ============================================================================
 * 
 * 说明：如果有特殊需求，可以重新配置电机的PID参数
 */
/* 演示如何重新整定某个电机的 PID 参数。 */
void Example_PIDTuning(void)
{
    /* 创建一个新的PID控制器用于左电机 */
    /* 参数：Kp=6.0, Ki=0.15, Kd=0.7, dt=0.01s, max_output=8191 */
    PID_Init(&motor_3508_left.speed_pid, 6.0f, 0.15f, 0.7f, 0.01f, 8191.0f);
    
    /* 测试新的PID参数 */
    Motor_SetSpeed(&motor_3508_left, 800);
    
    for (int i = 0; i < 1000; i++)
    {
        App_Control();
        HAL_Delay(10);
    }
    
    Chassis_Stop();
}

/*
 * ============================================================================
 * 实际应用场景示例
 * ============================================================================
 */

/**
 * @brief 场景1: 靶车从起点到终点的完整运动
 */
/* 示例场景：从轨道一端运动到另一端，并在限位处停止。 */
void Scenario_StartToEnd(void)
{
    /* 1. 启动底盘前进 */
    Chassis_MoveForward(500);
    
    /* 2. 启动6020电机做相关动作 */
    Motor_6020_SetSpeed(300);
    
    /* 3. 等待轨道检测信号或其他停止条件 
     *    App_Control()会自动处理轨道检测，当收到信号时自动停止 */
    while (1)
    {
        App_Control();
        
        /* 检查是否停止 */
        if (Motor_GetSpeed(&motor_3508_left) == 0 && 
            Motor_GetSpeed(&motor_3508_right) == 0)
        {
            /* 停止6020 */
            Motor_6020_SetSpeed(0);
            break;
        }
    }
}

/**
 * @brief 场景2: 靶车往返运动
 */
/* 示例场景：在两个端点之间重复往返多个周期。 */
void Scenario_BackAndForth(void)
{
    int cycle = 0;
    
    while (cycle < 3)  /* 运动3个来回 */
    {
        /* 前进到尽头 */
        Chassis_MoveForward(600);
        while (1)
        {
            App_Control();
            if (track_end_detected)  /* 检测到尽头 */
            {
                Chassis_Stop();
                track_end_detected = 0;
                break;
            }
        }
        
        HAL_Delay(500);  /* 停顿500ms */
        
        /* 后退到起点 */
        Chassis_MoveBackward(600);
        while (1)
        {
            App_Control();
            if (track_end_detected)  /* 检测到起点 */
            {
                Chassis_Stop();
                track_end_detected = 0;
                break;
            }
        }
        
        cycle++;
        HAL_Delay(500);
    }
}
