# 代码实现总结

## 当前架构

工程已经从早期的 `while(1)` 轮询控制，改成了下面这套结构：

1. `TIM6` 每 `1ms` 调一次 `App_1kHzTask()`
2. `App_1kHzTask()` 统一处理：
   - `UART6` 蓝牙接收同步
   - 蓝牙协议解析
   - 蓝牙心跳超时保护
   - 设备状态更新
   - 限位 / 校准状态机
   - 三电机控制输出
   - `100Hz` 状态回包
3. `main()` 的 `while(1)` 只保留 `__WFI()`

## 电机与 CAN

### 电机分工

- 左 `3508`：平移左侧摩擦轮
- 右 `3508`：平移右侧摩擦轮
- `6020`：旋转负载电机

### 平移方向

两个 `3508` 是镜像机构，平移时必须反向输出：

- 左 `3508`：符号 `-1`
- 右 `3508`：符号 `+1`

这样“正平移”才会让两边摩擦轮夹着滑轨做同向平移。

### CAN 协议

当前按标准大疆反馈协议处理：

- 控制指令
  - `3508`：`0x200`
  - `6020`：`0x1FF`
- 反馈 ID
  - 左 `3508`：`0x201`
  - 右 `3508`：`0x202`
  - `6020`：`0x205`
- 反馈字节
  - `Byte0-1 = ecd`
  - `Byte2-3 = speed`
  - `Byte4-5 = current`
  - `Byte6 = temp`

### 3508 多圈解算

`3508` 原始反馈只有单圈 `ecd`，工程里已经做了多圈展开：

- 单圈分辨率：`8192`
- 过半圈阈值：`4096`
- 累计结果保存为
  - `total_ecd`
  - `total_angle_deg_x100`

校准、限位记录和平移坐标重建都基于这个多圈角。

## 限位与校准

### 限位输入

- `PA2`
- `PA3`

两路都通过 `EXTI` 进入 `TrackEnd_Callback()`

### 正常运行

正常模式下触发限位会：

1. 立即切断运动输出
2. 锁存限位故障
3. 把设备状态置成 `ERROR`
4. 继续通过蓝牙状态包上报异常

### 校准模式

校准模式下会分别记录两个限位点的 `3508` 多圈角和投影平移坐标，然后：

1. 得到实际总行程
2. 用 `总行程 - 2000 度` 得到正常运行可用行程
3. 第二次触发后，自动退回安全区
4. 回退距离为 `正常行程 + 1000 度`

相关调试量：

- `g_app_translation_deg_x100`
- `g_app_calib_measured_travel_deg_x100`
- `g_app_normal_travel_deg_x100`
- `g_app_calib_return_travel_deg_x100`
- `g_app_calib_target_translation_deg_x100`

## UART6 蓝牙链路

### 接收结构

当前 `UART6 RX` 是：

- `USART6 + RX DMA`
- `DMA Circular`
- `ReceiveToIdle DMA`
- 软件环形缓冲区
- `TIM6 1kHz` 周期消费

也就是：

1. DMA 持续把串口字节写进 DMA 缓冲区
2. 空闲中断或 DMA 写指针变化时，把新增数据同步到软件环形缓冲区
3. 协议解析统一在 `App_1kHzTask()` 完成

调试变量：

- `g_app_uart6_ring_count`
- `g_app_uart6_ring_overflow_count`

### 蓝牙协议

#### 控制包

```text
A5 mode d1 d2 d3 d4 checksum 5A
```

#### 专用心跳包

```text
A5 7F seq 00 00 00 checksum 5A
```

#### 状态回包

```text
A5 10 state hb_seq_echo active_mode flags checksum 5A
```

字段说明：

- `state`
  - `0`：未知
  - `1`：正常
  - `2`：异常
- `active_mode`
  - 当前 STM32 实际生效的蓝牙子模式
- `flags`
  - `bit0 = 1`：蓝牙心跳在线
  - `bit1 = 1`：限位故障锁存

### 掉线保护

现在蓝牙在线判定不再依赖“有控制包”，而是依赖专用心跳。

满足超时条件后会：

1. `g_app_ble_link_online = 0`
2. `g_app_active_ble_mode = STOP`
3. 清空当前遥控目标
4. 三电机立即停机

如果 `UART6` 出错，也会执行停机和接收链路重建。

## BLE05 初次配置模式

### 顶层模式

新增了一个独立运行模式：

- `APP_RUN_MODE_BLE_CONFIG = 4`

这个模式用于给还没配置过的 `BLE05` 发送 AT 命令，不参与正常运动控制。

### 发送的命令

进入模式 `4` 后，会按顺序发送并检查回包：

```text
+++atk
AT
AT+NAME=RPS
AT+MODE=0
AT+NAME?
AT+MODE?
AT+RESET
```

实现特点：

- 每次“进入模式 4”只自动跑一轮
- 每条命令都等待模块 `OK`
- 会查询并确认 `NAME / MODE / UART` 是否真的写进去
- 超时或收到 `ERROR` 会停在失败态
- 模式 4 下暂停普通蓝牙状态回包，避免和 AT 命令冲突

### 观察变量

- `g_app_run_mode`
- `g_app_ble_config_step`
- `g_app_ble_config_done`
- `g_app_ble_config_result`

含义：

- `step = 0`：空闲
- `step = 1~7`：当前执行到哪一条 AT 指令
- `step = 8`：整个流程完成
- `done = 1`：整套配置已完成
- `result = 0`：空闲
- `result = 1`：进行中
- `result = 2`：成功
- `result = 3`：超时
- `result = 4`：收到 `ERROR` 或串口出错

## 顶层运行模式

- `APP_RUN_MODE_STOP = 0`
- `APP_RUN_MODE_BLE_REMOTE = 1`
- `APP_RUN_MODE_DEBUG_NORMAL = 2`
- `APP_RUN_MODE_DEBUG_SLIP = 3`
- `APP_RUN_MODE_BLE_CONFIG = 4`

## BLE 遥控子模式

- `BLE_CTRL_STOP = 0x00`
- `BLE_CTRL_CONST = 0x01`
- `BLE_CTRL_SWEEP = 0x02`
- `BLE_CTRL_CALIB = 0x03`
- `BLE_CTRL_HEARTBEAT = 0x7F`

## 建议在 Keil 里优先观察的变量

蓝牙联调优先看：

- `g_app_run_mode`
- `g_app_active_ble_mode`
- `g_app_ble_link_online`
- `g_device_state`
- `g_ble_cmd_updated`
- `g_app_uart6_ring_count`
- `g_app_uart6_ring_overflow_count`
- `g_app_limit_fault_active`
- `g_app_last_limit_pin`

配置 `BLE05` 时看：

- `g_app_ble_config_step`
- `g_app_ble_config_done`

电机联调再补这些：

- `motor_3508_left.current_speed`
- `motor_3508_right.current_speed`
- `motor_6020.current_speed`
- `motor_3508_left.rx_data.real_current`
- `motor_3508_right.rx_data.real_current`
- `motor_6020.rx_data.real_current`

## 当前版本已经具备的能力

- `TIM6 1kHz` 主调度
- 标准大疆 CAN 反馈解析
- `3508` 多圈角解算
- `PA2 / PA3` 限位与校准状态机
- `UART6 DMA Circular + 环形缓冲区`
- 专用蓝牙心跳与掉线停机
- `100Hz` 状态回包
- `BLE05` 初次配置模式
