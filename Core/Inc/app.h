#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 顶层运行模式，可由蓝牙或 Keil 调试变量切换。 */
typedef enum {
    APP_RUN_MODE_STOP = 0U,
    APP_RUN_MODE_BLE_REMOTE = 1U,
    APP_RUN_MODE_DEBUG_NORMAL = 2U,
    APP_RUN_MODE_DEBUG_SLIP = 3U,
    APP_RUN_MODE_BLE_CONFIG = 4U,
    APP_RUN_MODE_DEBUG_TRANSLATION = 5U,
    APP_RUN_MODE_DEBUG_CALIBRATION = 6U,
    APP_RUN_MODE_DEBUG_6020_STEP = 7U,
} App_RunMode_t;

/* 蓝牙遥控模式下使用的子模式。 */
typedef enum {
    BLE_CTRL_STOP = 0x00U,
    BLE_CTRL_CONST = 0x01U,
    BLE_CTRL_SWEEP = 0x02U,
    BLE_CTRL_CALIB = 0x03U,
    BLE_CTRL_HEARTBEAT = 0x7FU,
} BLE_ControlMode_t;

/* 通过 BLE 回传给上位机的最小设备状态集合。 */
typedef enum {
    DEVICE_STATE_UNKNOWN = 0U,
    DEVICE_STATE_OK = 1U,
    DEVICE_STATE_ERROR = 2U,
} DeviceState_t;

/* 校准模式下的状态机阶段。 */
typedef enum {
    APP_CALIB_STATE_IDLE = 0U,
    APP_CALIB_STATE_WAIT_SECOND_LIMIT = 1U,
    APP_CALIB_STATE_RETURN_TO_SAFE_ZONE = 2U,
    APP_CALIB_STATE_DONE = 3U,
} App_CalibState_t;

/* 经过校验后的 8 字节蓝牙控制帧。 */
typedef struct {
    uint8_t mode;
    uint8_t d1;
    uint8_t d2;
    uint8_t d3;
    uint8_t d4;
    uint8_t valid;
} BLE_CmdPacket_t;

/* 供 1kHz 控制任务使用的蓝牙解码结果。 */
typedef struct {
    uint8_t mode;
    int16_t move_speed_cmps;
    int16_t load_radps_x10;
    int16_t load_radps_min_x10;
    int16_t load_radps_max_x10;
    uint16_t period_ms;
} AppRemoteControl_t;

/* 由 EXTI 回调锁存的限位触发标志。 */
extern volatile uint8_t track_end_detected;
/* 供 Keil 在线改值的全局运行模式。 */
extern volatile uint8_t g_app_run_mode;
/* 最新蓝牙包解析后的当前子模式。 */
extern volatile uint8_t g_app_active_ble_mode;
/* 由 TIM6 驱动的 1kHz 调度节拍。 */
extern volatile uint32_t g_app_tick_1khz;
/* 通过 UART6 蓝牙心跳回传的设备状态。 */
extern volatile DeviceState_t g_device_state;
/* 正常运行时触发限位后的故障锁存标志。 */
extern volatile uint8_t g_app_limit_fault_active;
/* 最近一次触发的限位引脚，预期为 PA2 或 PA3。 */
extern volatile uint16_t g_app_last_limit_pin;

/* 收到一帧完整蓝牙命令后置位。 */
extern volatile uint8_t g_ble_cmd_updated;
/* 最近一次校验通过的蓝牙数据包。 */
extern volatile BLE_CmdPacket_t g_ble_cmd;
/* 运行模式逻辑直接使用的解码控制量。 */
extern volatile AppRemoteControl_t g_app_remote_ctrl;

/* 调试用的平移指令，作用于两侧 3508。 */
extern volatile int16_t g_app_debug_normal_move_cmps;
/* 调试用 6020 速度指令，单位与蓝牙协议一致，为 0.1 倍速标量。 */
extern volatile int16_t g_app_debug_6020_radps_x10;
/* 打滑测试模式下给 6020 的独立目标转速。 */
extern volatile int16_t g_app_debug_6020_target_rpm;
/* 调试用直接电流指令，用来寻找两侧 3508 的打滑点。 */
extern volatile int16_t g_app_debug_slip_current;
extern volatile int16_t g_app_debug_translation_move_cmps;
extern volatile int8_t g_app_debug_translation_direction;
extern volatile int64_t g_app_debug_translation_margin_deg_x100;
extern volatile int64_t g_app_debug_translation_left_soft_limit_deg_x100;
extern volatile int64_t g_app_debug_translation_right_soft_limit_deg_x100;
extern volatile int16_t g_app_debug_calibration_move_cmps;
extern volatile uint8_t g_app_debug_calibration_margin_percent;
extern volatile int8_t g_app_debug_calibration_direction;
extern volatile uint8_t g_app_debug_calibration_done;
extern volatile int16_t g_app_debug_6020_step_current;
extern volatile uint16_t g_app_debug_6020_step_duration_ms;
extern volatile uint16_t g_app_debug_6020_step_elapsed_ms;
extern volatile uint8_t g_app_debug_6020_step_active;
/* 将 move_percent 映射为 3508 目标转速的比例系数。 */
/* 将蓝牙 d2/d3 速度单位映射为 6020 rpm 的比例系数。 */
/* 蓝牙看门狗超时，超时后自动停车。 */
extern volatile uint16_t g_app_ble_timeout_ms;
/* 蓝牙链路在线标志，收到有效控制包后置位，超时或掉线后清零。 */
extern volatile uint8_t g_app_ble_link_online;
extern volatile uint8_t g_app_calibration_ready;
/* BLE05 配置模式当前步骤：0空闲，1~5发送命令，6发送完成。 */
extern volatile uint8_t g_app_ble_config_step;
/* BLE05 配置模式发送流程完成标志，仅表示命令已发完。 */
extern volatile uint8_t g_app_ble_config_done;
extern volatile uint8_t g_app_ble_config_result;
/* UART6 环形缓冲区当前积压的字节数，便于在 Keil 中观察串口负载。 */
extern volatile uint16_t g_app_uart6_ring_count;
/* UART6 环形缓冲区溢出计数，非零说明 1kHz 任务处理速度跟不上接收速度。 */
extern volatile uint32_t g_app_uart6_ring_overflow_count;
extern volatile uint8_t g_app_pa2_level;
extern volatile uint8_t g_app_pa3_level;
extern volatile uint32_t g_app_limit_trigger_count;
extern volatile uint8_t g_app_last_limit_level;
extern volatile uint8_t g_app_last_limit_source;
extern volatile int64_t g_app_limit_pa2_translation_deg_x100;
extern volatile int64_t g_app_limit_pa3_translation_deg_x100;
extern volatile int64_t g_app_limit_travel_deg_x100;
extern volatile uint8_t g_app_limit_pa2_valid;
extern volatile uint8_t g_app_limit_pa3_valid;

/* 由两个 3508 多圈角重建出的当前平移坐标。 */
extern volatile int64_t g_app_translation_deg_x100;
/* 校准状态机当前阶段，便于在调试器中观察。 */
extern volatile uint8_t g_app_calib_state;

/* 在每个限位点记录下来的两个 3508 多圈角。 */
extern volatile int64_t g_app_calib_pa2_left_angle_deg_x100;
extern volatile int64_t g_app_calib_pa2_right_angle_deg_x100;
extern volatile int64_t g_app_calib_pa3_left_angle_deg_x100;
extern volatile int64_t g_app_calib_pa3_right_angle_deg_x100;
/* PA2/PA3 触发时记录的平移投影坐标。 */
extern volatile int64_t g_app_calib_pa2_translation_deg_x100;
extern volatile int64_t g_app_calib_pa3_translation_deg_x100;
/* 两个限位点之间实测的总行程，尚未减去安全裕量。 */
extern volatile int64_t g_app_calib_measured_travel_deg_x100;
/* 扣除 2000 度安全裕量后的正常可运行行程。 */
extern volatile int64_t g_app_normal_travel_deg_x100;
/* 第二次触发校准后自动回到安全区的距离：正常行程 + 1000 度。 */
extern volatile int64_t g_app_calib_return_travel_deg_x100;
/* 自动回到安全区时使用的目标平移坐标。 */
extern volatile int64_t g_app_calib_target_translation_deg_x100;
/* 当前校准流程中是否已经记录过 PA2/PA3。 */
extern volatile uint8_t g_app_calib_pa2_valid;
extern volatile uint8_t g_app_calib_pa3_valid;

/* 应用层入口函数。 */
void App_Init(void);
void App_Control(void);
void App_1kHzTask(void);

/* 供 stm32f4xx_it.c 调用的 UART6 中断钩子。 */
void App_UART6_RxEventCallback(uint16_t size);
void App_UART6_TxCpltCallback(void);
void App_UART6_ErrorCallback(void);

/* 由 PA2/PA3 的 EXTI 回调调用。 */
void TrackEnd_Callback(uint16_t pin);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
