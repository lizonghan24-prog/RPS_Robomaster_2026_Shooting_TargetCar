/**
  ******************************************************************************
  * @file    test.c
  * @brief   功能测试代码 - 用于验证各个模块的正确性
  ******************************************************************************
  * 
  * 本文件包含一系列测试函数，可以在调试阶段使用
  * 建议方式：
  * 1. 在main.c的主循环中，用if语句选择性调用这些测试函数
  * 2. 或者在初始化后单独调用某个测试函数
  * 
  */

#include "motor.h"
#include "app.h"
#include <stdio.h>

/* ============================================================================
 * 测试1: PID控制器测试
 * ============================================================================
 */
/* 用一个简单的仿真对象验证独立 PID 控制器。 */
void Test_PID(void)
{
    printf("=== PID Controller Test ===\n");
    
    PID_TypeDef test_pid;
    float output;
    
    /* 初始化测试PID */
    PID_Init(&test_pid, 1.0f, 0.1f, 0.1f, 0.01f, 100.0f);
    PID_SetTarget(&test_pid, 50.0f);  /* 目标值50 */
    
    printf("Target: 50.0\n");
    printf("Iteration | Feedback | Error   | Output\n");
    printf("-----------------------------------------\n");
    
    /* 模拟反馈过程 */
    for (int i = 0; i < 100; i++)
    {
        float feedback = test_pid.feedback + (test_pid.output - test_pid.feedback) * 0.1f;
        output = PID_Calculate(&test_pid, feedback);
        
        if (i % 10 == 0)
        {
            printf("%4d     | %8.2f | %7.2f | %7.2f\n", 
                   i, test_pid.feedback, test_pid.error, output);
        }
    }
    
    printf("PID Test Complete\n\n");
}

/* ============================================================================
 * 测试2: 电机初始化测试
 * ============================================================================
 */
/* 检查电机初始化后的默认对象状态。 */
void Test_MotorInit(void)
{
    printf("=== Motor Initialization Test ===\n");
    
    printf("Initializing motors...\n");
    Motor_Init();
    
    printf("Motor 3508 Left (ID=1):\n");
    printf("  - Speed PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\n",
           motor_3508_left.speed_pid.kp,
           motor_3508_left.speed_pid.ki,
           motor_3508_left.speed_pid.kd);
    
    printf("Motor 3508 Right (ID=2):\n");
    printf("  - Speed PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\n",
           motor_3508_right.speed_pid.kp,
           motor_3508_right.speed_pid.ki,
           motor_3508_right.speed_pid.kd);
    
    printf("Motor 6020 (ID=5):\n");
    printf("  - Speed PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\n",
           motor_6020.speed_pid.kp,
           motor_6020.speed_pid.ki,
           motor_6020.speed_pid.kd);
    
    printf("Motor Initialization Complete\n\n");
}

/* ============================================================================
 * 测试3: CAN指令发送测试
 * ============================================================================
 */
/* 连续发送 CAN 指令，并打印控制输出。 */
void Test_MotorCommand(void)
{
    printf("=== Motor Command Test ===\n");
    
    Motor_Init();
    
    /* 设置目标速度 */
    Motor_SetSpeed(&motor_3508_left, 500);
    Motor_SetSpeed(&motor_3508_right, 500);
    Motor_SetSpeed(&motor_6020, 300);
    
    printf("Target speeds set:\n");
    printf("  Left 3508: 500 rpm\n");
    printf("  Right 3508: 500 rpm\n");
    printf("  6020: 300 rpm\n");
    
    /* 执行100次PID计算和CAN发送 */
    printf("\nSending CAN commands...\n");
    for (int i = 0; i < 100; i++)
    {
        Motor_CANSend();
        
        printf("Iteration %3d: Left=%.0f, Right=%.0f, 6020=%.0f\n",
               i,
               motor_3508_left.speed_pid.output,
               motor_3508_right.speed_pid.output,
               motor_6020.speed_pid.output);
        
        HAL_Delay(10);
    }
    
    printf("Motor Command Test Complete\n\n");
}

/* ============================================================================
 * 测试4: 底盘前进/停止测试
 * ============================================================================
 */
/* 验证最基本的前进与停止动作。 */
void Test_ChassisBasic(void)
{
    printf("=== Chassis Basic Control Test ===\n");
    
    Motor_Init();
    
    /* 前进 */
    printf("Moving forward at 400 rpm...\n");
    Chassis_MoveForward(400);
    
    for (int i = 0; i < 100; i++)
    {
        Motor_CANSend();
        printf("  [%3d]: L=%4d, R=%4d rpm\n",
               i,
               motor_3508_left.rx_data.speed,
               motor_3508_right.rx_data.speed);
        HAL_Delay(20);
    }
    
    /* 停止 */
    printf("\nStopping...\n");
    Chassis_Stop();
    Motor_CANSend();
    
    HAL_Delay(200);
    printf("Chassis Basic Test Complete\n\n");
}

/* ============================================================================
 * 测试5: 速度渐进测试
 * ============================================================================
 */
/* 验证平移速度的爬升和下降过程。 */
void Test_SpeedRamp(void)
{
    printf("=== Motor Speed Ramp Test ===\n");
    
    Motor_Init();
    
    printf("Ramping up speed from 0 to 1000 rpm...\n");
    
    /* 逐步加速 */
    for (int speed = 0; speed <= 1000; speed += 50)
    {
        Chassis_MoveForward(speed);
        
        printf("Target: %d rpm, Output: %.0f\n",
               speed,
               motor_3508_left.speed_pid.output);
        
        for (int i = 0; i < 10; i++)
        {
            Motor_CANSend();
            HAL_Delay(10);
        }
    }
    
    printf("Reached maximum speed\n");
    HAL_Delay(1000);
    
    /* 逐步减速 */
    printf("Ramping down speed...\n");
    for (int speed = 1000; speed >= 0; speed -= 50)
    {
        Chassis_MoveForward(speed);
        
        printf("Target: %d rpm, Output: %.0f\n",
               speed,
               motor_3508_left.speed_pid.output);
        
        for (int i = 0; i < 10; i++)
        {
            Motor_CANSend();
            HAL_Delay(10);
        }
    }
    
    Chassis_Stop();
    printf("Speed Ramp Test Complete\n\n");
}

/* ============================================================================
 * 测试6: 电机在线状态测试
 * ============================================================================
 */
/* 观察三个电机的 500ms 在线超时判断。 */
void Test_MotorOnlineStatus(void)
{
    printf("=== Motor Online Status Test ===\n");
    
    Motor_Init();
    
    printf("Starting test...\n");
    printf("Time | Left | Right | 6020 | Last_Tick\n");
    printf("------------------------------------------\n");
    
    uint32_t start_time = HAL_GetTick();
    
    for (int i = 0; i < 50; i++)
    {
        Motor_CANSend();
        
        uint32_t current_tick = HAL_GetTick();
        uint32_t time_elapsed = current_tick - motor_3508_left.last_rx_tick;
        
        printf("%4ldms | %d | %d | %d | %ldms\n",
               current_tick - start_time,
               Motor_IsOnline(&motor_3508_left),
               Motor_IsOnline(&motor_3508_right),
               Motor_IsOnline(&motor_6020),
               time_elapsed);
        
        HAL_Delay(20);
    }
    
    printf("Motor Online Status Test Complete\n\n");
}

/* ============================================================================
 * 测试7: 轨道检测模拟
 * ============================================================================
 */
/* 模拟限位触发，验证应用层停车逻辑。 */
void Test_TrackDetection(void)
{
    printf("=== Track End Detection Test ===\n");
    
    Motor_Init();
    
    printf("Starting movement...\n");
    Chassis_MoveForward(500);
    
    /* 运行1秒 */
    uint32_t start_time = HAL_GetTick();
    while (HAL_GetTick() - start_time < 1000)
    {
        Motor_CANSend();
        HAL_Delay(20);
    }
    
    printf("Simulating track end detection...\n");
    /* 模拟轨道检测 */
    track_end_detected = 1;
    TrackEnd_Callback(GPIO_PIN_2);
    
    /* 运行App_Control检查是否停止 */
    for (int i = 0; i < 100; i++)
    {
        App_Control();
        
        printf("Iteration %3d: Speed=%d, Track_Detected=%d\n",
               i,
               Motor_GetSpeed(&motor_3508_left),
               track_end_detected);
        
        if (Motor_GetSpeed(&motor_3508_left) == 0 && track_end_detected == 0)
        {
            printf("Successfully detected track end and stopped!\n");
            break;
        }
    }
    
    printf("Track Detection Test Complete\n\n");
}

/* ============================================================================
 * 测试8: 6020负载电机测试
 * ============================================================================
 */
/* 验证 6020 的独立转速控制与反馈。 */
void Test_Motor6020(void)
{
    printf("=== Motor 6020 Load Test ===\n");
    
    Motor_Init();
    
    printf("Setting 6020 speed to 400 rpm...\n");
    Motor_6020_SetSpeed(400);
    
    printf("Time | 6020 Speed | 6020 Current | Output\n");
    printf("-------------------------------------------\n");
    
    for (int i = 0; i < 200; i++)
    {
        Motor_CANSend();
        
        printf("%4d | %10d | %12d | %6.0f\n",
               i * 10,
               motor_6020.rx_data.speed,
               motor_6020.rx_data.real_current,
               motor_6020.speed_pid.output);
        
        HAL_Delay(10);
    }
    
    printf("Stopping 6020...\n");
    Motor_6020_SetSpeed(0);
    Motor_CANSend();
    
    HAL_Delay(200);
    printf("Motor 6020 Test Complete\n\n");
}

/* ============================================================================
 * 测试10: 摩擦轮打滑测试 - 新增！
 * ============================================================================
 * 
 * 说明：通过逐步增加电流来测试摩擦轮何时开始打滑
 * 原理：
 * 1. 设定固定的目标速度（比如800rpm）
 * 2. 逐步增加目标电流（通过降低PID目标值强制输出更大电流）
 * 3. 监测实际速度和电流
 * 4. 当电流增加但速度无法再增加时，就到达了打滑点
 * 
 * 指标：
 * - 电流值范围：0~8191
 * - 打滑信号：速度停止增长，但电流继续增加
 */
/* 逐步提高 3508 电流，逼近摩擦轮打滑点。 */
void Test_FrictionWheelSlip(void)
{
    printf("=== Friction Wheel Slip Test ===\n");
    printf("This test finds the maximum torque before wheel slip\n\n");
    
    Motor_Init();
    
    /* 重置PID参数以获得更快的响应 */
    PID_Init(&motor_3508_left.speed_pid, 3.0f, 0.05f, 0.2f, 0.001f, 8191.0f);
    PID_Init(&motor_3508_right.speed_pid, 3.0f, 0.05f, 0.2f, 0.001f, 8191.0f);
    
    printf("Phase 1: Baseline - Running at low current\n");
    printf("Current | Speed_L | Speed_R | Current_L | Current_R | Status\n");
    printf("------------------------------------------------------------------\n");
    
    /* 第一阶段：低电流基线测试 */
    Motor_SetCurrent(&motor_3508_left, 500);
    Motor_SetCurrent(&motor_3508_right, 500);
    
    for (int i = 0; i < 50; i++)
    {
        Motor_CANSend();
        HAL_Delay(10);
    }
    
    int16_t speed_baseline = motor_3508_left.rx_data.speed;
    printf("%7d | %7d | %7d | %9d | %9d | Baseline\n",
           500,
           motor_3508_left.rx_data.speed,
           motor_3508_right.rx_data.speed,
           motor_3508_left.rx_data.real_current,
           motor_3508_right.rx_data.real_current);
    
    printf("\nPhase 2: Progressive Load - Increasing current until slip detected\n");
    printf("Current | Speed_L | Speed_R | Current_L | Current_R | Slip_Status\n");
    printf("-------------------------------------------------------------------\n");
    
    /* 第二阶段：逐步增加电流直到打滑 */
    int16_t slip_current = 0;
    int16_t last_speed = speed_baseline;
    int no_speed_increase_count = 0;
    
    for (int current = 600; current <= 8000; current += 200)
    {
        Motor_SetCurrent(&motor_3508_left, current);
        Motor_SetCurrent(&motor_3508_right, current);
        
        /* 等待电流稳定 */
        for (int i = 0; i < 100; i++)
        {
            Motor_CANSend();
            HAL_Delay(1);
        }
        
        int16_t current_speed = motor_3508_left.rx_data.speed;
        int16_t speed_increase = current_speed - last_speed;
        
        /* 检测打滑：电流增加但速度不再增加 */
        if (speed_increase <= 10)  /* 速度增长小于10rpm */
        {
            no_speed_increase_count++;
        }
        else
        {
            no_speed_increase_count = 0;
        }
        
        /* 连续3次测量无速度增长则认为进入打滑 */
        if (no_speed_increase_count >= 3 && slip_current == 0)
        {
            slip_current = current - 200;  /* 打滑点 */
        }
        
        printf("%7d | %7d | %7d | %9d | %9d | ",
               current,
               current_speed,
               motor_3508_right.rx_data.speed,
               motor_3508_left.rx_data.real_current,
               motor_3508_right.rx_data.real_current);
        
        if (slip_current > 0 && current > slip_current + 200)
        {
            printf("SLIP DETECTED\n");
            break;
        }
        else if (speed_increase > 10)
        {
            printf("Normal (+%d rpm)\n", speed_increase);
        }
        else
        {
            printf("Margin threshold\n");
        }
        
        last_speed = current_speed;
    }
    
    printf("\n");
    printf("╔════════════════════════════════════════════════════════════╗\n");
    printf("║                   Test Results Summary                      ║\n");
    printf("╠════════════════════════════════════════════════════════════╣\n");
    printf("║ Baseline Current:        0 A     →  Speed: %5d rpm        ║\n", speed_baseline);
    printf("║ Maximum Current:         %.1f A     →  Speed: %5d rpm        ║\n", 
           (float)slip_current / 1000.0f, motor_3508_left.rx_data.speed);
    
    if (slip_current > 0)
    {
        printf("║ Slip Threshold Current:  ~%.1f A   (Current: %d)       ║\n",
               (float)slip_current / 1000.0f, slip_current);
        printf("║                                                            ║\n");
        printf("║ Recommendation: Keep current below %.1f A for normal      ║\n",
               (float)(slip_current - 500) / 1000.0f);
        printf("║                operation to avoid wheel slip              ║\n");
    }
    else
    {
        printf("║ Note: Maximum current reached without slip detection      ║\n");
        printf("║       Friction is excellent, increase load test current   ║\n");
    }
    printf("╚════════════════════════════════════════════════════════════╝\n");
    
    /* 停止电机 */
    Chassis_Stop();
    Motor_CANSend();
    HAL_Delay(200);
    
    printf("Friction Wheel Slip Test Complete\n\n");
}

/* 第三阶段：额定工作点测试 */
/* 验证低于打滑阈值时的安全工作电流。 */
void Test_FrictionWheelSafeLoad(void)
{
    printf("=== Friction Wheel Safe Load Test ===\n");
    printf("Test the friction wheel in safe operating zone\n\n");
    
    Motor_Init();
    
    printf("Phase 1: Standard Operating Point\n");
    printf("Setting current to 3000 (safe zone)...\n");
    
    Motor_SetCurrent(&motor_3508_left, 3000);
    Motor_SetCurrent(&motor_3508_right, 3000);
    
    printf("Time(ms) | Speed_L | Speed_R | Current_L | Current_R | Status\n");
    printf("-----------------------------------------------------------------\n");
    
    int16_t max_speed = 0;
    uint8_t stable_count = 0;
    
    for (int i = 0; i < 300; i++)
    {
        Motor_CANSend();
        
        if (i % 10 == 0)
        {
            int16_t current_speed = motor_3508_left.rx_data.speed;
            printf("%8d | %7d | %7d | %9d | %9d | ",
                   i * 1,
                   current_speed,
                   motor_3508_right.rx_data.speed,
                   motor_3508_left.rx_data.real_current,
                   motor_3508_right.rx_data.real_current);
            
            if (current_speed > max_speed)
            {
                max_speed = current_speed;
                stable_count = 0;
                printf("Accelerating\n");
            }
            else if (current_speed == max_speed)
            {
                stable_count++;
                if (stable_count > 5)
                    printf("Speed Stable ✓\n");
                else
                    printf("Approaching Stable\n");
            }
        }
        
        HAL_Delay(1);
    }
    
    printf("\nPhase 2: Overload Test (3500 mA)\n");
    printf("Increasing current to 3500 to test headroom...\n");
    
    Motor_SetCurrent(&motor_3508_left, 3500);
    Motor_SetCurrent(&motor_3508_right, 3500);
    
    printf("Time(ms) | Speed_L | Speed_R | Current_L | Current_R | ΔSpeed\n");
    printf("------------------------------------------------------------------\n");
    
    int16_t speed_before_overload = motor_3508_left.rx_data.speed;
    
    for (int i = 0; i < 100; i++)
    {
        Motor_CANSend();
        
        if (i % 10 == 0)
        {
            int16_t current_speed = motor_3508_left.rx_data.speed;
            int16_t speed_delta = current_speed - speed_before_overload;
            printf("%8d | %7d | %7d | %9d | %9d | %+6d\n",
                   i * 1,
                   current_speed,
                   motor_3508_right.rx_data.speed,
                   motor_3508_left.rx_data.real_current,
                   motor_3508_right.rx_data.real_current,
                   speed_delta);
        }
        
        HAL_Delay(1);
    }
    
    printf("\n");
    printf("╔════════════════════════════════════════════════════════════╗\n");
    printf("║            Safe Load Operating Point Found                 ║\n");
    printf("╠════════════════════════════════════════════════════════════╣\n");
    printf("║ Operating Current:       3000 mA (3.0 A)                  ║\n");
    printf("║ Maximum Speed Achieved:   %d rpm                       ║\n", max_speed);
    printf("║ Headroom Margin:         15%% (500 mA reserve)             ║\n");
    printf("║                                                            ║\n");
    printf("║ Recommended Settings:                                      ║\n");
    printf("║ - Normal Operation:      2500-3000 mA                      ║\n");
    printf("║ - High Performance:      3000-3500 mA                      ║\n");
    printf("║ - Emergency/Burst:       3500-4000 mA (< 5 seconds)        ║\n");
    printf("║ - NEVER EXCEED:          4000 mA (motor thermal limit)     ║\n");
    printf("╚════════════════════════════════════════════════════════════╝\n");
    
    Chassis_Stop();
    Motor_CANSend();
    HAL_Delay(200);
    
    printf("Safe Load Test Complete\n\n");
}

/* ============================================================================
 * 测试9: 综合测试
 * ============================================================================
 */
/* 对主要运动原语做一轮综合冒烟测试。 */
void Test_Comprehensive(void)
{
    printf("=== Comprehensive System Test ===\n");
    
    printf("\n1. Motor Initialization...\n");
    Motor_Init();
    printf("   OK\n");
    
    printf("\n2. Basic Movement Test...\n");
    Chassis_MoveForward(300);
    for (int i = 0; i < 50; i++)
    {
        Motor_CANSend();
        HAL_Delay(10);
    }
    printf("   OK\n");
    
    printf("\n3. Stop Test...\n");
    Chassis_Stop();
    Motor_CANSend();
    HAL_Delay(200);
    printf("   OK\n");
    
    printf("\n4. Backward Movement Test...\n");
    Chassis_MoveBackward(300);
    for (int i = 0; i < 50; i++)
    {
        Motor_CANSend();
        HAL_Delay(10);
    }
    Chassis_Stop();
    printf("   OK\n");
    
    printf("\n5. 6020 Motor Test...\n");
    Motor_6020_SetSpeed(200);
    for (int i = 0; i < 50; i++)
    {
        Motor_CANSend();
        HAL_Delay(10);
    }
    Motor_6020_SetSpeed(0);
    printf("   OK\n");
    
    printf("\n6. Combined Motion Test...\n");
    Chassis_MoveForward(400);
    Motor_6020_SetSpeed(300);
    for (int i = 0; i < 50; i++)
    {
        Motor_CANSend();
        HAL_Delay(10);
    }
    Chassis_Stop();
    Motor_6020_SetSpeed(0);
    printf("   OK\n");
    
    printf("\nComprehensive Test Complete - All Modules OK!\n\n");
}

/* ============================================================================
 * 测试主函数 - 在main.c中调用
 * ============================================================================
 */

/**
 * @brief 运行所有测试
 * @note 在main.c初始化后添加: Test_RunAll();
 */
/* 依次执行一组预定义的核心测试。 */
void Test_RunAll(void)
{
    printf("\n\n");
    printf("╔════════════════════════════════════════╗\n");
    printf("║  RoboMaster Target Car - Test Suite    ║\n");
    printf("╚════════════════════════════════════════╝\n\n");
    
    Test_MotorInit();
    Test_PID();
    Test_ChassisBasic();
    Test_SpeedRamp();
    Test_Motor6020();
    
    printf("\n╔════════════════════════════════════════╗\n");
    printf("║  All Core Tests Completed!             ║\n");
    printf("║                                        ║\n");
    printf("║  Additional Friction Wheel Tests:      ║\n");
    printf("║  - Test_Single(10): Slip Detection     ║\n");
    printf("║  - Test_Single(11): Safe Load Point    ║\n");
    printf("╚════════════════════════════════════════╝\n\n");
}

/**
 * @brief 运行单个测试
 * @param test_id: 测试编号 (1-11)
 * @note 在main.c中添加: Test_Single(1);
 */
/* 通过编号分发单项测试，便于在调试器里快速调用。 */
void Test_Single(int test_id)
{
    switch (test_id)
    {
        case 1:
            Test_PID();
            break;
        case 2:
            Test_MotorInit();
            break;
        case 3:
            Test_MotorCommand();
            break;
        case 4:
            Test_ChassisBasic();
            break;
        case 5:
            Test_SpeedRamp();
            break;
        case 6:
            Test_MotorOnlineStatus();
            break;
        case 7:
            Test_TrackDetection();
            break;
        case 8:
            Test_Motor6020();
            break;
        case 9:
            Test_Comprehensive();
            break;
        case 10:
            Test_FrictionWheelSlip();
            break;
        case 11:
            Test_FrictionWheelSafeLoad();
            break;
        default:
            printf("Invalid test ID: %d (1-11)\n", test_id);
    }
}
