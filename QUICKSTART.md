# 快速启动指南

## 先看结论

这套工程现在的主控制结构是：

- `TIM6`：`1kHz` 主调度
- `CAN1`：三个电机控制与反馈
- `USART6`：BLE05 蓝牙透传
- `PA2 / PA3`：两端限位开关
- `while(1)`：只保留 `__WFI()`

如果你现在要联调，建议按下面顺序走：

1. 先做 `BLE05` 初次配置
2. 再测蓝牙连接、心跳和掉线停机
3. 再测打滑电流
4. 再调平移 `PID`
5. 最后调 `6020` 的恒速/变速 `PID`

## CubeMX 需要确认的设置

重新生成代码后，至少检查这几项没有被改回去：

1. `TIM6`
   - `Prescaler = 83`
   - `Period = 999`
   - 对应 `1kHz`
2. `CAN1`
   - `Auto Retransmission = Enable`
3. `USART6`
   - 波特率和蓝牙模块一致
   - `USART6 global interrupt = Enable`
4. `USART6 RX DMA`
   - `Mode = Circular`
5. `PA2 / PA3`
   - 外部中断开启

## BLE05 初次配置模式

### 作用

给还没配置过的 `BLE05` 发送下面这组 AT 命令：

```text
+++atk
AT
AT+NAME=RPS
AT+MODE=0
AT+NAME?
AT+MODE?
AT+RESET
```

对应含义：

- `AT`：确认已经进入 AT 模式
- `AT+NAME=RPS`：改广播名
- `AT+MODE=0`：设成从机
- `AT+NAME? / AT+MODE?`：查询确认是否真的写进去
- `AT+RESET`：复位模块，让配置稳定生效

### 如何使用

1. 把 `BLE05` 接到板子的 `UART6`
2. 上电后进入 `Keil Debug`
3. 在 `Watch` 里加入下面几个变量
   - `g_app_run_mode`
   - `g_app_ble_config_step`
   - `g_app_ble_config_done`
   - `g_app_ble_config_result`
4. 把 `g_app_run_mode` 改成 `4`
   - 也就是 `APP_RUN_MODE_BLE_CONFIG`
5. 等待 `g_app_ble_config_step` 按顺序推进，最终到 `8`
6. 当 `g_app_ble_config_done = 1` 且 `g_app_ble_config_result = 2` 时，表示配置已查询确认成功
7. 建议给 `BLE05` 重新上电一次
8. 然后把 `g_app_run_mode` 改回 `1` 或 `0`

### 进度变量说明

- `g_app_ble_config_step = 0`：空闲
- `g_app_ble_config_step = 1`：进入 AT 模式 `+++atk`
- `g_app_ble_config_step = 2`：测试指令 `AT`
- `g_app_ble_config_step = 3`：设置名称 `AT+NAME=RPS`
- `g_app_ble_config_step = 4`：设置模式 `AT+MODE=0`
- `g_app_ble_config_step = 5`：查询名称 `AT+NAME?`
- `g_app_ble_config_step = 6`：查询模式 `AT+MODE?`
- `g_app_ble_config_step = 7`：复位模块 `AT+RESET`
- `g_app_ble_config_step = 8`：整套流程完成

`g_app_ble_config_result` 含义：

- `0`：空闲
- `1`：配置进行中
- `2`：配置成功，且查询值匹配
- `3`：等待回包超时
- `4`：模块返回 `ERROR` 或串口出错
- `5`：预留给查询校验失败

补充说明：

- 模式 `4` 只会在“每次进入该模式时”自动发一轮
- 如果你想重发一次，先把 `g_app_run_mode` 改成别的值，再改回 `4`
- 这个模式现在会检查 `OK / ERROR`，并用查询指令确认名称、模式、串口参数

## 当前蓝牙协议

### 1. 控制包

手机发给 STM32：

```text
A5 mode d1 d2 d3 d4 checksum 5A
```

### 2. 专用心跳包

手机发给 STM32：

```text
A5 7F seq 00 00 00 checksum 5A
```

### 3. 状态回包

STM32 回给手机：

```text
A5 10 state hb_seq_echo active_mode flags checksum 5A
```

说明：

- `state`
  - `0`：未知
  - `1`：正常
  - `2`：异常
- `flags`
  - `bit0 = 1`：蓝牙心跳在线
  - `bit1 = 1`：限位故障锁存

## 测蓝牙时怎么在 Keil 里看

### 第一步目标

先确认这四件事：

1. 小程序能连上蓝牙
2. 心跳包能持续到 STM32
3. STM32 能按 `100Hz` 回状态包
4. 断开蓝牙后，STM32 会自动停机

### 建议加入 Watch 的变量

- `g_app_run_mode`
- `g_app_active_ble_mode`
- `g_app_ble_link_online`
- `g_device_state`
- `g_ble_cmd_updated`
- `g_app_uart6_ring_count`
- `g_app_uart6_ring_overflow_count`
- `g_app_limit_fault_active`
- `g_app_last_limit_pin`

如果你还想顺便看输出目标：

- `motor_3508_left.target_speed`
- `motor_3508_right.target_speed`
- `motor_6020.target_speed`

### 蓝牙首测建议

在 `Keil` 里先确认：

- `g_app_run_mode = 1`
- `g_app_ble_timeout_ms = 1000`

然后按这个流程测：

1. 上电但不连手机
   - 预期 `g_app_ble_link_online = 0`
   - 预期 `g_app_active_ble_mode = 0`
2. 小程序连接成功，开始发心跳
   - 预期 `g_app_ble_link_online = 1`
   - 预期 `g_app_uart6_ring_overflow_count = 0`
3. 小程序保持 `mode = 0`
   - 预期三电机目标值保持为 `0`
4. 小程序切到常速或变速
   - 预期 `g_app_active_ble_mode` 变成 `1 / 2 / 3`
5. 断开蓝牙或停止心跳
   - 超时后 `g_app_ble_link_online = 0`
   - 超时后 `g_app_active_ble_mode = 0`
   - 电机自动停机

## 常用入口文件

- 应用主逻辑：[Core/Src/app.c](/c:/Users/makabaka/Desktop/noop/Core/Src/app.c:1)
- 应用头文件：[Core/Inc/app.h](/c:/Users/makabaka/Desktop/noop/Core/Inc/app.h:1)
- 电机驱动：[Core/Src/motor.c](/c:/Users/makabaka/Desktop/noop/Core/Src/motor.c:1)
- 中断回调：[Core/Src/stm32f4xx_it.c](/c:/Users/makabaka/Desktop/noop/Core/Src/stm32f4xx_it.c:1)
- DMA 配置：[Core/Src/stm32f4xx_hal_msp.c](/c:/Users/makabaka/Desktop/noop/Core/Src/stm32f4xx_hal_msp.c:1)
