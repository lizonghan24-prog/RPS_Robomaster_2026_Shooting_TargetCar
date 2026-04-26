# RoboMaster靶车控制框架 - API快速参考

## 目录
1. [底盘控制API](#底盘控制api)
2. [单电机控制API](#单电机控制api)
3. [电机查询API](#电机查询api)
4. [PID相关API](#pid相关api)
5. [系统初始化API](#系统初始化api)

---

## 底盘控制API

### 前进
```c
void Chassis_MoveForward(int16_t speed);
```
- **功能**：控制底盘（两个3508电机）前进
- **参数**：`speed` - 目标速度 (rpm)，范围0~8000
- **返回值**：无
- **示例**：
  ```c
  Chassis_MoveForward(500);  // 前进，速度500rpm
  ```

### 后退
```c
void Chassis_MoveBackward(int16_t speed);
```
- **功能**：控制底盘后退
- **参数**：`speed` - 目标速度 (rpm)，绝对值
- **返回值**：无
- **示例**：
  ```c
  Chassis_MoveBackward(300);  // 后退，速度300rpm
  ```

### 停止
```c
void Chassis_Stop(void);
```
- **功能**：停止底盘
- **参数**：无
- **返回值**：无
- **示例**：
  ```c
  Chassis_Stop();
  ```

### 通用控制
```c
void Chassis_Control(int16_t target_speed);
```
- **功能**：通用底盘速度控制（正数前进，负数后退）
- **参数**：`target_speed` - 目标速度 (rpm)，正数前进，负数后退
- **返回值**：无
- **示例**：
  ```c
  Chassis_Control(500);   // 前进500rpm
  Chassis_Control(-300);  // 后退300rpm
  Chassis_Control(0);     // 停止
  ```

---

## 单电机控制API

### 设置电机速度（PID模式）
```c
void Motor_SetSpeed(Motor_TypeDef *motor, int16_t speed);
```
- **功能**：设置电机目标速度，使用PID控制
- **参数**：
  - `motor` - 电机结构体指针（`&motor_3508_left` 或 `&motor_3508_right` 或 `&motor_6020`）
  - `speed` - 目标速度 (rpm)
- **返回值**：无
- **示例**：
  ```c
  Motor_SetSpeed(&motor_3508_left, 600);   // 左电机600rpm
  Motor_SetSpeed(&motor_6020, 400);        // 6020电机400rpm
  ```

### 设置电机电流（电流模式）
```c
void Motor_SetCurrent(Motor_TypeDef *motor, int16_t current);
```
- **功能**：直接设置电机电流，不使用PID
- **参数**：
  - `motor` - 电机结构体指针
  - `current` - 目标电流 (-8191~8191)
- **返回值**：无
- **说明**：用于需要直接控制电流的场景
- **示例**：
  ```c
  Motor_SetCurrent(&motor_3508_left, 1000);  // 左电机1000电流值
  ```

### 6020电机速度设置
```c
void Motor_6020_SetSpeed(int16_t speed);
```
- **功能**：快速设置6020电机速度
- **参数**：`speed` - 目标速度 (rpm)
- **返回值**：无
- **示例**：
  ```c
  Motor_6020_SetSpeed(500);   // 6020电机500rpm
  Motor_6020_SetSpeed(0);     // 停止6020
  ```

---

## 电机查询API

### 查询电机在线状态
```c
uint8_t Motor_IsOnline(Motor_TypeDef *motor);
```
- **功能**：检查电机是否在线（500ms无反馈判定为离线）
- **参数**：`motor` - 电机结构体指针
- **返回值**：1-在线，0-离线
- **示例**：
  ```c
  if (Motor_IsOnline(&motor_3508_left))
  {
      printf("Motor is online\n");
  }
  else
  {
      printf("Motor is offline\n");
      Chassis_Stop();
  }
  ```

### 获取当前速度
```c
int16_t Motor_GetSpeed(Motor_TypeDef *motor);
```
- **功能**：获取电机当前实际速度（来自反馈）
- **参数**：`motor` - 电机结构体指针
- **返回值**：当前速度 (rpm)
- **示例**：
  ```c
  int16_t speed = Motor_GetSpeed(&motor_3508_left);
  printf("Left motor speed: %d rpm\n", speed);
  ```

---

## PID相关API

### 初始化PID
```c
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd, 
              float dt, float output_max);
```
- **功能**：初始化PID控制器
- **参数**：
  - `pid` - PID结构体指针
  - `kp` - 比例系数
  - `ki` - 积分系数
  - `kd` - 微分系数
  - `dt` - 控制周期(秒)，通常0.01秒
  - `output_max` - 输出上限（绝对值）
- **返回值**：无
- **示例**：
  ```c
  PID_Init(&motor_3508_left.speed_pid, 5.0f, 0.1f, 0.5f, 0.01f, 8191.0f);
  ```

### 设置PID目标值
```c
void PID_SetTarget(PID_TypeDef *pid, float target);
```
- **功能**：设置PID控制器的目标值
- **参数**：
  - `pid` - PID结构体指针
  - `target` - 目标值
- **返回值**：无
- **示例**：
  ```c
  PID_SetTarget(&motor_3508_left.speed_pid, 500.0f);
  ```

### 计算PID输出
```c
float PID_Calculate(PID_TypeDef *pid, float feedback);
```
- **功能**：计算PID输出（通常由电机驱动内部调用）
- **参数**：
  - `pid` - PID结构体指针
  - `feedback` - 反馈值
- **返回值**：PID输出
- **示例**：
  ```c
  float output = PID_Calculate(&motor_3508_left.speed_pid, current_speed);
  ```

### 复位PID
```c
void PID_Reset(PID_TypeDef *pid);
```
- **功能**：清空PID的积分项和错误历史
- **参数**：`pid` - PID结构体指针
- **返回值**：无
- **示例**：
  ```c
  PID_Reset(&motor_3508_left.speed_pid);
  ```

---

## 系统初始化API

### 应用层初始化
```c
void App_Init(void);
```
- **功能**：初始化整个应用系统（包括所有电机）
- **参数**：无
- **返回值**：无
- **调用位置**：在main()函数初始化部分
- **示例**：
  ```c
  int main(void)
  {
      HAL_Init();
      SystemClock_Config();
      MX_GPIO_Init();
      MX_CAN1_Init();
      MX_USART6_UART_Init();
      
      // 应用层初始化
      App_Init();
      
      while (1)
      {
          App_Control();
      }
  }
  ```

### 应用层主控制循环
```c
void App_Control(void);
```
- **功能**：应用层主循环，处理所有实时控制逻辑
- **参数**：无
- **返回值**：无
- **调用频率**：最好在主循环中无条件循环调用
- **处理内容**：
  - 电机在线状态检查
  - PID计算
  - CAN数据发送
  - 轨道检测处理
- **示例**：
  ```c
  while (1)
  {
      App_Control();  // 持续调用
  }
  ```

### 电机初始化
```c
void Motor_Init(void);
```
- **功能**：初始化所有电机和CAN通信
- **参数**：无
- **返回值**：无
- **说明**：由App_Init()内部调用
- **示例**：
  ```c
  Motor_Init();
  ```

### CAN发送
```c
void Motor_CANSend(void);
```
- **功能**：发送CAN指令给所有电机
- **参数**：无
- **返回值**：无
- **说明**：由App_Control()内部调用
- **调用频率**：10ms一次
- **示例**：
  ```c
  Motor_CANSend();
  ```

---

## 全局变量

### 电机实例
```c
extern Motor_TypeDef motor_3508_left;   /* 左摩擦轮 */
extern Motor_TypeDef motor_3508_right;  /* 右摩擦轮 */
extern Motor_TypeDef motor_6020;        /* 6020电机 */
```

### 轨道检测标志
```c
extern uint8_t track_end_detected;  /* 检测到轨道尽头 */
```

---

## 常用代码片段

### 片段1：初始化和前进
```c
void main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_CAN1_Init();
    MX_USART6_UART_Init();
    
    App_Init();
    
    Chassis_MoveForward(500);
    
    while (1)
    {
        App_Control();
    }
}
```

### 片段2：监测电机速度并停止
```c
Chassis_MoveForward(400);

while (1)
{
    App_Control();
    
    int16_t speed = Motor_GetSpeed(&motor_3508_left);
    if (speed >= 400)
    {
        printf("Reached target speed!\n");
        break;
    }
}

Chassis_Stop();
```

### 片段3：轨道检测自动停止
```c
Chassis_MoveForward(500);

while (1)
{
    App_Control();  // 会自动检查轨道信号
    
    if (track_end_detected == 0 && Motor_GetSpeed(&motor_3508_left) == 0)
    {
        printf("Stopped at track end\n");
        break;
    }
}
```

### 片段4：动态调整PID参数
```c
// 重新调整左电机PID
PID_Init(&motor_3508_left.speed_pid, 6.0f, 0.12f, 0.6f, 0.01f, 8191.0f);

Motor_SetSpeed(&motor_3508_left, 600);

while (1)
{
    App_Control();
}
```

### 片段5：查询电机健康状态
```c
if (!Motor_IsOnline(&motor_3508_left) || 
    !Motor_IsOnline(&motor_3508_right) ||
    !Motor_IsOnline(&motor_6020))
{
    printf("Some motor offline!\n");
    Chassis_Stop();
}
```

---

## 参数范围表

| 参数 | 最小值 | 最大值 | 单位 | 说明 |
|------|--------|--------|------|------|
| speed | -8000 | 8000 | rpm | 电机速度 |
| current | -8191 | 8191 | 无 | 电流命令 |
| Kp | 0.1 | 100.0 | - | 比例系数 |
| Ki | 0.0 | 10.0 | - | 积分系数 |
| Kd | 0.0 | 10.0 | - | 微分系数 |
| dt | 0.001 | 0.1 | s | 控制周期 |

---

## 调试技巧

### 1. 打印当前速度
```c
printf("Speed: L=%d, R=%d, Load=%d\n",
       Motor_GetSpeed(&motor_3508_left),
       Motor_GetSpeed(&motor_3508_right),
       Motor_GetSpeed(&motor_6020));
```

### 2. 检查电机状态
```c
printf("Online: L=%d, R=%d, Load=%d\n",
       Motor_IsOnline(&motor_3508_left),
       Motor_IsOnline(&motor_3508_right),
       Motor_IsOnline(&motor_6020));
```

### 3. 监测PID输出
```c
printf("PID Output: %.0f\n", motor_3508_left.speed_pid.output);
```

### 4. 轨道检测调试
```c
if (track_end_detected)
{
    printf("Track detected!\n");
    track_end_detected = 0;
}
```

---

版本：v1.0  
最后更新：2026年4月
