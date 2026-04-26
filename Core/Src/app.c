#include "app.h"
#include "motor.h"
#include <string.h>

/* 蓝牙帧格式与周期任务使用的常量。 */
#define APP_BLE_CONTROL_PACKET_SIZE      8U
#define APP_BLE_STATUS_PACKET_SIZE       8U
#define APP_STATUS_HEARTBEAT_DIVIDER     10U
#define APP_DEVICE_STATE_GRACE_MS        1000U
#define APP_MIN_SWEEP_PERIOD_MS          100U
#define APP_UART6_DMA_RX_BUFFER_SIZE     64U
#define APP_UART6_RING_BUFFER_SIZE       256U
#define APP_BLE_STATUS_CMD               0x10U
#define APP_BLE_CONFIG_RESPONSE_SIZE     128U
#define APP_BLE_CONFIG_TIMEOUT_MS        1500U
#define APP_BLE_CONFIG_RETRY_LIMIT       2U

/* 应用层坐标系中，正方向定义为“向前平移”。 */
#define APP_3508_LEFT_TRANSLATION_SIGN   (-1)
#define APP_3508_RIGHT_TRANSLATION_SIGN  (1)

/* 校准后的安全区在轨道两端各预留 1000 度裕量。 */
#define APP_CALIB_TOTAL_MARGIN_DEG_X100      200000LL
#define APP_CALIB_SAFE_OFFSET_DEG_X100       100000LL
#define APP_CALIB_TARGET_TOLERANCE_DEG_X100  1000LL
#define APP_CALIB_DEFAULT_MOVE_CMPS          8
#define APP_LIMIT_DEBOUNCE_MS                10U
#define APP_LIMIT_ACTIVE_LEVEL               GPIO_PIN_SET
#define APP_SOFT_LIMIT_MARGIN_PERCENT_X100   800U
#define APP_TRANSLATION_RPM_PER_MPS_X100     604788L
#define APP_TRANSLATION_TARGET_RPM_LIMIT     12000

/* UART6 DMA 暂存区与软件环形缓冲区。 */
static uint8_t uart6_dma_rx_buf[APP_UART6_DMA_RX_BUFFER_SIZE];
static uint8_t uart6_ring_buf[APP_UART6_RING_BUFFER_SIZE];
static volatile uint16_t uart6_ring_head = 0U;
static volatile uint16_t uart6_ring_tail = 0U;
static volatile uint16_t uart6_dma_last_pos = 0U;
static uint8_t ble_frame_buf[APP_BLE_CONTROL_PACKET_SIZE];
static uint8_t ble_frame_index = 0U;

/* UART6 状态心跳发送状态。 */
static uint8_t ble_status_tx_buf[APP_BLE_STATUS_PACKET_SIZE];
static volatile uint8_t ble_status_tx_busy = 0U;
static volatile uint8_t ble_status_tx_pending = 0U;
static volatile uint8_t ble_status_pending_state = (uint8_t)DEVICE_STATE_UNKNOWN;
static volatile uint8_t ble_status_pending_hb_seq = 0U;
static volatile uint8_t ble_status_pending_mode = BLE_CTRL_STOP;
static volatile uint8_t ble_status_pending_flags = 0U;

static const uint8_t ble05_cmd_enter_at[] = "+++atk";
static const uint8_t ble05_cmd_test[] = "AT\r\n";
static const uint8_t ble05_cmd_set_mode[] = "AT+MODE=0\r\n";
static const uint8_t ble05_cmd_set_name[] = "AT+NAME=RPS\r\n";
static const uint8_t ble05_cmd_query_name[] = "AT+NAME?\r\n";
static const uint8_t ble05_cmd_query_mode[] = "AT+MODE?\r\n";
static const uint8_t ble05_cmd_reset[] = "AT+RESET\r\n";

/* 1kHz 控制任务共享的时间与停车锁存状态。 */
static uint32_t app_start_ms = 0U;
static uint32_t last_ble_rx_ms = 0U;
static uint8_t app_limit_stop_latched = 0U;
static volatile uint32_t limit_pa2_last_irq_ms = 0U;
static volatile uint32_t limit_pa3_last_irq_ms = 0U;
static uint8_t ble_last_heartbeat_seq = 0U;
static uint8_t ble_config_mode_latched = 0U;
static uint8_t debug_calibration_mode_latched = 0U;
static uint8_t debug_6020_step_mode_latched = 0U;
static uint32_t debug_6020_step_start_ms = 0U;
static uint8_t debug_6020_step_translation_pid_saved = 0U;
static float debug_6020_step_prev_translation_kp = 0.0f;
static float debug_6020_step_prev_translation_ki = 0.0f;
static float debug_6020_step_prev_translation_kd = 0.0f;
static int8_t app_normal_translation_direction = 1;
static uint8_t recalibration_from_limit_latched = 0U;
static uint8_t recalibration_restore_run_mode = APP_RUN_MODE_STOP;
static uint8_t recalibration_restore_ble_mode = BLE_CTRL_STOP;
static int16_t recalibration_move_cmps_latched = APP_CALIB_DEFAULT_MOVE_CMPS;
static uint8_t ble_config_sequence_index = 0U;
static uint8_t ble_config_retry_count = 0U;
static uint8_t ble_config_waiting_response = 0U;
static uint32_t ble_config_next_send_ms = 0U;
static uint32_t ble_config_deadline_ms = 0U;
static char ble_config_response_buf[APP_BLE_CONFIG_RESPONSE_SIZE];
static uint16_t ble_config_response_len = 0U;
static uint8_t ble_config_seen_ok = 0U;
static uint8_t ble_config_seen_error = 0U;
static uint8_t ble_config_seen_name = 0U;
static uint8_t ble_config_seen_mode = 0U;

static uint8_t App_IsBleCalibrationMode(void);
static uint8_t App_IsAutoCalibrationMode(void);
static void App_ApplyDebugCalibrationMode(void);
static void App_ApplyDebug6020StepMode(void);
static uint8_t App_GetDynamicMarginWindow(int16_t move_speed_cmps,
                                          int64_t *left_limit,
                                          int64_t *right_limit);
static void App_StartAutoRecalibration(uint16_t limit_pin);
static uint8_t App_ShouldRestartCalibrationOnLimit(void);
static void App_RestorePostRecalibrationMode(void);
static int16_t App_GetMoveCmpsForRecalibrationSource(void);

/* 导出给调试器直接观察的全局状态。 */
volatile uint8_t track_end_detected = 0U;
volatile uint8_t g_app_run_mode = APP_RUN_MODE_BLE_REMOTE;
volatile uint8_t g_app_active_ble_mode = BLE_CTRL_STOP;
volatile uint32_t g_app_tick_1khz = 0U;
volatile DeviceState_t g_device_state = DEVICE_STATE_UNKNOWN;
volatile uint8_t g_app_limit_fault_active = 0U;
volatile uint16_t g_app_last_limit_pin = 0U;

volatile uint8_t g_ble_cmd_updated = 0U;
volatile BLE_CmdPacket_t g_ble_cmd = {0U, 0U, 0U, 0U, 0U, 0U};
volatile AppRemoteControl_t g_app_remote_ctrl = {BLE_CTRL_STOP, 0, 0, 0, 0, 1000U};

volatile int16_t g_app_debug_normal_move_cmps = 40;
volatile int16_t g_app_debug_6020_radps_x10 = 0;
volatile int16_t g_app_debug_6020_target_rpm = 300;
volatile int16_t g_app_debug_slip_current = 1500;
volatile int16_t g_app_debug_translation_move_cmps = 10;
volatile int8_t g_app_debug_translation_direction = 1;
volatile int64_t g_app_debug_translation_margin_deg_x100 = 100000;
volatile int64_t g_app_debug_translation_left_soft_limit_deg_x100 = 0;
volatile int64_t g_app_debug_translation_right_soft_limit_deg_x100 = 0;
volatile int16_t g_app_debug_calibration_move_cmps = APP_CALIB_DEFAULT_MOVE_CMPS;
volatile uint8_t g_app_debug_calibration_margin_percent = 8U;
volatile int8_t g_app_debug_calibration_direction = 1;
volatile uint8_t g_app_debug_calibration_done = 0U;
volatile int16_t g_app_debug_6020_step_current = 16384;
volatile uint16_t g_app_debug_6020_step_duration_ms = 5000U;
volatile uint16_t g_app_debug_6020_step_elapsed_ms = 0U;
volatile uint8_t g_app_debug_6020_step_active = 0U;
volatile uint16_t g_app_ble_timeout_ms = 500U;
volatile uint8_t g_app_ble_link_online = 0U;
volatile uint8_t g_app_calibration_ready = 0U;
volatile uint8_t g_app_ble_config_step = 0U;
volatile uint8_t g_app_ble_config_done = 0U;
volatile uint8_t g_app_ble_config_result = 0U;
volatile uint16_t g_app_uart6_ring_count = 0U;
volatile uint32_t g_app_uart6_ring_overflow_count = 0U;
volatile uint8_t g_app_pa2_level = 0U;
volatile uint8_t g_app_pa3_level = 0U;
volatile uint32_t g_app_limit_trigger_count = 0U;
volatile uint8_t g_app_last_limit_level = 0xFFU;
volatile uint8_t g_app_last_limit_source = 0U;
volatile int64_t g_app_limit_pa2_translation_deg_x100 = 0;
volatile int64_t g_app_limit_pa3_translation_deg_x100 = 0;
volatile int64_t g_app_limit_travel_deg_x100 = 0;
volatile uint8_t g_app_limit_pa2_valid = 0U;
volatile uint8_t g_app_limit_pa3_valid = 0U;
volatile int64_t g_app_translation_deg_x100 = 0;
volatile uint8_t g_app_calib_state = APP_CALIB_STATE_IDLE;
volatile int64_t g_app_calib_pa2_left_angle_deg_x100 = 0;
volatile int64_t g_app_calib_pa2_right_angle_deg_x100 = 0;
volatile int64_t g_app_calib_pa3_left_angle_deg_x100 = 0;
volatile int64_t g_app_calib_pa3_right_angle_deg_x100 = 0;
volatile int64_t g_app_calib_pa2_translation_deg_x100 = 0;
volatile int64_t g_app_calib_pa3_translation_deg_x100 = 0;
volatile int64_t g_app_calib_measured_travel_deg_x100 = 0;
volatile int64_t g_app_normal_travel_deg_x100 = 0;
volatile int64_t g_app_calib_return_travel_deg_x100 = 0;
volatile int64_t g_app_calib_target_translation_deg_x100 = 0;
volatile uint8_t g_app_calib_pa2_valid = 0U;
volatile uint8_t g_app_calib_pa3_valid = 0U;

/* 通用限幅函数，供速度换算和电流限幅共用。 */
static int16_t App_ClampS16(int32_t value, int16_t min_value, int16_t max_value)
{
    if (value > max_value)
    {
        return max_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    return (int16_t)value;
}

/* 校准状态机使用的有符号绝对值函数。 */
static int64_t App_AbsS64(int64_t value)
{
    if (value < 0)
    {
        return -value;
    }

    return value;
}

static void App_UpdateSwitchLevels(void)
{
    g_app_pa2_level = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);
    g_app_pa3_level = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);
}

static void App_LatchLimitEvent(uint16_t pin, uint8_t source)
{
    if ((pin != GPIO_PIN_2) && (pin != GPIO_PIN_3))
    {
        return;
    }

    if (track_end_detected != 0U)
    {
        return;
    }

    g_app_last_limit_pin = pin;
    g_app_last_limit_level = (uint8_t)HAL_GPIO_ReadPin(GPIOA, pin);
    g_app_last_limit_source = source;
    track_end_detected = 1U;
    g_app_limit_trigger_count++;
}

static void App_RecordLimitPosition(uint16_t pin)
{
    if ((pin == GPIO_PIN_2) &&
        (((g_app_run_mode != APP_RUN_MODE_DEBUG_TRANSLATION) &&
          (App_IsAutoCalibrationMode() == 0U)) ||
         (g_app_limit_pa2_valid == 0U)))
    {
        g_app_limit_pa2_translation_deg_x100 = g_app_translation_deg_x100;
        g_app_limit_pa2_valid = 1U;
    }
    else if ((pin == GPIO_PIN_3) &&
             (((g_app_run_mode != APP_RUN_MODE_DEBUG_TRANSLATION) &&
               (App_IsAutoCalibrationMode() == 0U)) ||
              (g_app_limit_pa3_valid == 0U)))
    {
        g_app_limit_pa3_translation_deg_x100 = g_app_translation_deg_x100;
        g_app_limit_pa3_valid = 1U;
    }

    if ((g_app_limit_pa2_valid != 0U) && (g_app_limit_pa3_valid != 0U))
    {
        g_app_limit_travel_deg_x100 = App_AbsS64(g_app_limit_pa3_translation_deg_x100 -
                                                 g_app_limit_pa2_translation_deg_x100);
    }
}

static void App_ServiceLimitDebounce(void)
{
    /* Limit switch debounce is handled directly in TrackEnd_Callback(). */
}

/* 蓝牙控制包校验和，规则与手机端协议一致。 */
static uint8_t App_CalcCommandChecksum(uint8_t mode, uint8_t d1, uint8_t d2, uint8_t d3, uint8_t d4)
{
    return (uint8_t)((0xA5U + mode + d1 + d2 + d3 + d4) & 0xFFU);
}

/* 蓝牙状态包校验和，覆盖状态、心跳序号回显、当前模式和链路标志。 */
static uint8_t App_CalcStatusChecksum(uint8_t state, uint8_t hb_seq, uint8_t active_mode, uint8_t flags)
{
    return (uint8_t)((0xA5U + APP_BLE_STATUS_CMD + state + hb_seq + active_mode + flags) & 0xFFU);
}

/* 只有蓝牙遥控模式进入校准子模式时，校准逻辑才生效。 */
static uint8_t App_IsBleCalibrationMode(void)
{
    return (uint8_t)((g_app_run_mode == APP_RUN_MODE_BLE_REMOTE) &&
                     (g_app_active_ble_mode == BLE_CTRL_CALIB));
}

static uint8_t App_IsAutoCalibrationMode(void)
{
    return (uint8_t)((g_app_run_mode == APP_RUN_MODE_DEBUG_CALIBRATION) ||
                     (App_IsBleCalibrationMode() != 0U));
}

/* 状态回包中的标志位：bit0 表示心跳在线，bit1 表示限位故障锁存。 */
static uint8_t App_GetBleStatusFlags(void)
{
    uint8_t flags = 0U;

    if (g_app_ble_link_online != 0U)
    {
        flags |= 0x01U;
    }

    if (g_app_limit_fault_active != 0U)
    {
        flags |= 0x02U;
    }

    return flags;
}

/* UART6 DMA 先写入暂存区，再由软件环形缓冲区按顺序喂给协议解析器。 */
static void App_ResetBleConfigSequence(void)
{
    ble_config_sequence_index = 0U;
    ble_config_retry_count = 0U;
    ble_config_waiting_response = 0U;
    ble_config_next_send_ms = 0U;
    ble_config_deadline_ms = 0U;
    ble_config_response_len = 0U;
    ble_config_response_buf[0] = '\0';
    ble_config_seen_ok = 0U;
    ble_config_seen_error = 0U;
    ble_config_seen_name = 0U;
    ble_config_seen_mode = 0U;
    g_app_ble_config_step = 0U;
    g_app_ble_config_done = 0U;
    g_app_ble_config_result = 0U;
}

static void App_DisarmBleConfigMode(void)
{
    ble_config_mode_latched = 0U;
}

static void App_ResetBleConfigResponseFlags(void)
{
    ble_config_response_len = 0U;
    ble_config_response_buf[0] = '\0';
    ble_config_seen_ok = 0U;
    ble_config_seen_error = 0U;
    ble_config_seen_name = 0U;
    ble_config_seen_mode = 0U;
}

static uint8_t App_GetBleConfigCommand(uint8_t index, const uint8_t **data, uint16_t *size)
{
    switch (index)
    {
    case 0U:
        *data = ble05_cmd_enter_at;
        *size = (uint16_t)(sizeof(ble05_cmd_enter_at) - 1U);
        return 1U;

    case 1U:
        *data = ble05_cmd_test;
        *size = (uint16_t)(sizeof(ble05_cmd_test) - 1U);
        return 1U;

    case 2U:
        *data = ble05_cmd_set_name;
        *size = (uint16_t)(sizeof(ble05_cmd_set_name) - 1U);
        return 1U;

    case 3U:
        *data = ble05_cmd_set_mode;
        *size = (uint16_t)(sizeof(ble05_cmd_set_mode) - 1U);
        return 1U;

    case 4U:
        *data = ble05_cmd_query_name;
        *size = (uint16_t)(sizeof(ble05_cmd_query_name) - 1U);
        return 1U;

    case 5U:
        *data = ble05_cmd_query_mode;
        *size = (uint16_t)(sizeof(ble05_cmd_query_mode) - 1U);
        return 1U;

    case 6U:
        *data = ble05_cmd_reset;
        *size = (uint16_t)(sizeof(ble05_cmd_reset) - 1U);
        return 1U;

    default:
        *data = NULL;
        *size = 0U;
        return 0U;
    }
}

static void App_UpdateBleConfigResponseFlags(void)
{
    if (strstr(ble_config_response_buf, "OK") != NULL)
    {
        ble_config_seen_ok = 1U;
    }

    if (strstr(ble_config_response_buf, "ERROR") != NULL)
    {
        ble_config_seen_error = 1U;
    }

    if (strstr(ble_config_response_buf, "+NAME:RPS") != NULL)
    {
        ble_config_seen_name = 1U;
    }

    if (strstr(ble_config_response_buf, "+MODE:0") != NULL)
    {
        ble_config_seen_mode = 1U;
    }

}

static void App_ParseBleConfigByte(uint8_t byte)
{
    if ((byte == 0U) || (byte > 0x7FU))
    {
        return;
    }

    if (ble_config_response_len >= (APP_BLE_CONFIG_RESPONSE_SIZE - 1U))
    {
        memmove(ble_config_response_buf,
                &ble_config_response_buf[1],
                APP_BLE_CONFIG_RESPONSE_SIZE - 2U);
        ble_config_response_len = APP_BLE_CONFIG_RESPONSE_SIZE - 2U;
    }

    ble_config_response_buf[ble_config_response_len++] = (char)byte;
    ble_config_response_buf[ble_config_response_len] = '\0';
    App_UpdateBleConfigResponseFlags();
}

static uint8_t App_IsBleConfigResponseMatched(uint8_t index)
{
    switch (index)
    {
    case 0U:
    case 1U:
    case 2U:
    case 3U:
        return ble_config_seen_ok;

    case 4U:
        return (uint8_t)(ble_config_seen_name && ble_config_seen_ok);

    case 5U:
        return (uint8_t)(ble_config_seen_mode && ble_config_seen_ok);

    case 6U:
        return (uint8_t)(ble_config_seen_ok ||
                         (strstr(ble_config_response_buf, "+RST:OK") != NULL));

    default:
        return 0U;
    }
}

static uint16_t App_GetUart6RingNextIndex(uint16_t index)
{
    index++;

    if (index >= APP_UART6_RING_BUFFER_SIZE)
    {
        index = 0U;
    }

    return index;
}



/* 返回当前环形缓冲区中尚未被 1kHz 任务消费的字节数。 */
static uint16_t App_GetUart6RingCount(void)
{
    if (uart6_ring_head >= uart6_ring_tail)
    {
        return (uint16_t)(uart6_ring_head - uart6_ring_tail);
    }

    return (uint16_t)((APP_UART6_RING_BUFFER_SIZE - uart6_ring_tail) + uart6_ring_head);
}

/* 把 DMA 一次收到的数据块推入环形缓冲区，缓冲区满时丢弃最新字节并累计溢出计数。 */
static void App_Uart6RingPushBytes(const uint8_t *data, uint16_t size)
{
    uint16_t index;

    for (index = 0U; index < size; index++)
    {
        uint16_t next_head = App_GetUart6RingNextIndex(uart6_ring_head);

        if (next_head == uart6_ring_tail)
        {
            g_app_uart6_ring_overflow_count++;
            continue;
        }

        uart6_ring_buf[uart6_ring_head] = data[index];
        uart6_ring_head = next_head;
    }

    g_app_uart6_ring_count = App_GetUart6RingCount();
}

/* 按 DMA 环形缓冲区当前写指针同步新收到的字节，必要时显式处理整圈回绕。 */
static void App_SyncUart6DmaToRing(uint16_t dma_write_pos, uint8_t wrapped_once)
{
    if (dma_write_pos > APP_UART6_DMA_RX_BUFFER_SIZE)
    {
        return;
    }

    if ((wrapped_once != 0U) && (dma_write_pos == APP_UART6_DMA_RX_BUFFER_SIZE))
    {
        App_Uart6RingPushBytes(&uart6_dma_rx_buf[uart6_dma_last_pos],
                               (uint16_t)(APP_UART6_DMA_RX_BUFFER_SIZE - uart6_dma_last_pos));
        uart6_dma_last_pos = 0U;
        return;
    }

    if (dma_write_pos == APP_UART6_DMA_RX_BUFFER_SIZE)
    {
        dma_write_pos = 0U;
    }

    if (dma_write_pos == uart6_dma_last_pos)
    {
        return;
    }

    if (dma_write_pos > uart6_dma_last_pos)
    {
        App_Uart6RingPushBytes(&uart6_dma_rx_buf[uart6_dma_last_pos],
                               (uint16_t)(dma_write_pos - uart6_dma_last_pos));
    }
    else
    {
        App_Uart6RingPushBytes(&uart6_dma_rx_buf[uart6_dma_last_pos],
                               (uint16_t)(APP_UART6_DMA_RX_BUFFER_SIZE - uart6_dma_last_pos));

        if (dma_write_pos > 0U)
        {
            App_Uart6RingPushBytes(uart6_dma_rx_buf, dma_write_pos);
        }
    }

    uart6_dma_last_pos = dma_write_pos;
}

/* 1kHz 任务从环形缓冲区中取出一个字节，保证协议解析始终在主控制节拍下运行。 */
static uint8_t App_Uart6RingPopByte(uint8_t *byte)
{
    if (uart6_ring_head == uart6_ring_tail)
    {
        return 0U;
    }

    *byte = uart6_ring_buf[uart6_ring_tail];
    uart6_ring_tail = App_GetUart6RingNextIndex(uart6_ring_tail);
    g_app_uart6_ring_count = App_GetUart6RingCount();

    return 1U;
}

/* 启动 UART6 的环形 DMA 接收，由空闲中断和 DMA 指针共同驱动数据同步。 */
static void App_StartUartReceive(void)
{
    uart6_dma_last_pos = 0U;

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, uart6_dma_rx_buf, APP_UART6_DMA_RX_BUFFER_SIZE) != HAL_OK)
    {
        (void)HAL_UART_AbortReceive(&huart6);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart6, uart6_dma_rx_buf, APP_UART6_DMA_RX_BUFFER_SIZE);
    }

    if (huart6.hdmarx != NULL)
    {
        __HAL_DMA_DISABLE_IT(huart6.hdmarx, DMA_IT_HT);
    }
}

/* 强制停车时同步清空三个速度环 PID 的积分状态。 */
static void App_ResetSpeedControllers(void)
{
    Motor_ResetTranslationController();
    PID_Reset(&motor_3508_left.speed_pid);
    PID_Reset(&motor_3508_right.speed_pid);
    PID_Reset(&motor_6020.speed_pid);
}

/* 让三个电机全部进入零电流输出。 */
static void App_StopAllMotors(void)
{
    Motor_SetCurrent(&motor_3508_left, 0);
    Motor_SetCurrent(&motor_3508_right, 0);
    Motor_SetCurrent(&motor_6020, 0);
    App_ResetSpeedControllers();
}

/* 在 EXTI 触发后可安全调用的立即停车路径。 */
/* 清除正常运行时用于限位保护的停车锁存。 */
static void App_ClearLimitState(void)
{
    track_end_detected = 0U;
    app_limit_stop_latched = 0U;
    g_app_limit_fault_active = 0U;
    g_app_last_limit_pin = 0U;
}

/* 将两个 3508 的多圈角投影成一个平移坐标。 */
static int64_t App_GetTranslationAngleDegX100(void)
{
    int64_t right_projection = (int64_t)APP_3508_RIGHT_TRANSLATION_SIGN *
                               Motor_GetMultiTurnAngleDegX100(&motor_3508_right);

    return right_projection;
}

/* 实时更新当前平移坐标，方便在调试器中观察。 */
static void App_UpdateTranslationFeedback(void)
{
    g_app_translation_deg_x100 = App_GetTranslationAngleDegX100();
}

/* 开始新一轮校准前，清空整套校准记录。 */
static void App_ResetCalibrationState(void)
{
    g_app_calib_state = APP_CALIB_STATE_IDLE;
    g_app_calib_pa2_left_angle_deg_x100 = 0;
    g_app_calib_pa2_right_angle_deg_x100 = 0;
    g_app_calib_pa3_left_angle_deg_x100 = 0;
    g_app_calib_pa3_right_angle_deg_x100 = 0;
    g_app_calib_pa2_translation_deg_x100 = 0;
    g_app_calib_pa3_translation_deg_x100 = 0;
    g_app_calib_measured_travel_deg_x100 = 0;
    g_app_normal_travel_deg_x100 = 0;
    g_app_calib_return_travel_deg_x100 = 0;
    g_app_calib_target_translation_deg_x100 = 0;
    g_app_calib_pa2_valid = 0U;
    g_app_calib_pa3_valid = 0U;
}

static void App_ResetDebugCalibrationState(void)
{
    App_ResetCalibrationState();
    recalibration_from_limit_latched = 0U;
    recalibration_restore_run_mode = APP_RUN_MODE_STOP;
    recalibration_restore_ble_mode = BLE_CTRL_STOP;
    recalibration_move_cmps_latched = APP_CALIB_DEFAULT_MOVE_CMPS;
    g_app_calibration_ready = 0U;
    g_app_limit_pa2_translation_deg_x100 = 0;
    g_app_limit_pa3_translation_deg_x100 = 0;
    g_app_limit_travel_deg_x100 = 0;
    g_app_limit_pa2_valid = 0U;
    g_app_limit_pa3_valid = 0U;
    g_app_debug_translation_left_soft_limit_deg_x100 = 0;
    g_app_debug_translation_right_soft_limit_deg_x100 = 0;
    g_app_debug_calibration_direction = 1;
    g_app_debug_calibration_done = 0U;
    g_app_limit_trigger_count = 0U;
}

static int16_t App_GetMoveCmpsForRecalibrationSource(void)
{
    int16_t move_cmps = 0;

    if (g_app_run_mode == APP_RUN_MODE_BLE_REMOTE)
    {
        move_cmps = g_app_remote_ctrl.move_speed_cmps;
    }
    else if (g_app_run_mode == APP_RUN_MODE_DEBUG_NORMAL)
    {
        move_cmps = g_app_debug_normal_move_cmps;
    }
    else if (g_app_run_mode == APP_RUN_MODE_DEBUG_TRANSLATION)
    {
        move_cmps = g_app_debug_translation_move_cmps;
    }

    if (move_cmps < 0)
    {
        move_cmps = (int16_t)(-move_cmps);
    }

    if (move_cmps == 0)
    {
        move_cmps = g_app_debug_calibration_move_cmps;
    }

    return move_cmps;
}

static void App_UpdateDebugCalibrationWindow(void)
{
    int64_t left_limit;
    int64_t right_limit;
    int64_t travel_deg_x100;
    int64_t margin_deg_x100;

    if ((g_app_limit_pa2_valid == 0U) || (g_app_limit_pa3_valid == 0U))
    {
        g_app_limit_travel_deg_x100 = 0;
        g_app_calib_measured_travel_deg_x100 = 0;
        g_app_normal_travel_deg_x100 = 0;
        g_app_debug_translation_left_soft_limit_deg_x100 = 0;
        g_app_debug_translation_right_soft_limit_deg_x100 = 0;
        return;
    }

    left_limit = g_app_limit_pa2_translation_deg_x100;
    right_limit = g_app_limit_pa3_translation_deg_x100;

    if (left_limit > right_limit)
    {
        int64_t temp = left_limit;
        left_limit = right_limit;
        right_limit = temp;
    }

    travel_deg_x100 = right_limit - left_limit;
    g_app_limit_travel_deg_x100 = travel_deg_x100;
    g_app_calib_measured_travel_deg_x100 = travel_deg_x100;
    margin_deg_x100 = (travel_deg_x100 * (int64_t)APP_SOFT_LIMIT_MARGIN_PERCENT_X100) / 10000LL;
    g_app_debug_translation_margin_deg_x100 = margin_deg_x100;
    g_app_debug_translation_left_soft_limit_deg_x100 = left_limit + margin_deg_x100;
    g_app_debug_translation_right_soft_limit_deg_x100 = right_limit - margin_deg_x100;
    g_app_normal_travel_deg_x100 = g_app_debug_translation_right_soft_limit_deg_x100 -
                                   g_app_debug_translation_left_soft_limit_deg_x100;
}

/* 根据两个限位点记录值计算安全工作行程。 */
static void App_UpdateCalibrationWindow(void)
{
    int64_t measured_travel_deg_x100;
    int64_t return_travel_deg_x100;

    if ((g_app_calib_pa2_valid == 0U) || (g_app_calib_pa3_valid == 0U))
    {
        g_app_calib_measured_travel_deg_x100 = 0;
        g_app_normal_travel_deg_x100 = 0;
        g_app_calib_return_travel_deg_x100 = 0;
        return;
    }

    measured_travel_deg_x100 = App_AbsS64(g_app_calib_pa3_translation_deg_x100 -
                                          g_app_calib_pa2_translation_deg_x100);
    g_app_calib_measured_travel_deg_x100 = measured_travel_deg_x100;

    if (measured_travel_deg_x100 > APP_CALIB_TOTAL_MARGIN_DEG_X100)
    {
        g_app_normal_travel_deg_x100 = measured_travel_deg_x100 - APP_CALIB_TOTAL_MARGIN_DEG_X100;
    }
    else
    {
        g_app_normal_travel_deg_x100 = 0;
    }

    return_travel_deg_x100 = g_app_normal_travel_deg_x100 + APP_CALIB_SAFE_OFFSET_DEG_X100;
    if (return_travel_deg_x100 > measured_travel_deg_x100)
    {
        return_travel_deg_x100 = measured_travel_deg_x100;
    }

    g_app_calib_return_travel_deg_x100 = return_travel_deg_x100;
}

/* 前向声明：下面的辅助函数会复用同一套速度换算规则。 */
static int16_t App_ScaleMoveCmpsToRpm(int16_t move_speed_cmps);

/* 将蓝牙 move 百分比换算成校准自动回退时使用的平移速度。 */
static int16_t App_GetCalibrationReturnMoveRpm(void)
{
    int16_t move_cmps = g_app_remote_ctrl.move_speed_cmps;

    if (move_cmps < 0)
    {
        move_cmps = (int16_t)-move_cmps;
    }

    if (move_cmps == 0)
    {
        move_cmps = APP_CALIB_DEFAULT_MOVE_CMPS;
    }

    return App_ScaleMoveCmpsToRpm(move_cmps);
}

/* 将蓝牙 move 百分比换算成两侧 3508 的平移目标转速。 */
static int16_t App_ScaleMoveCmpsToRpm(int16_t move_speed_cmps)
{
    int32_t rpm = ((int32_t)move_speed_cmps * APP_TRANSLATION_RPM_PER_MPS_X100) / 10000L;

    return App_ClampS16(rpm,
                        (int16_t)-APP_TRANSLATION_TARGET_RPM_LIMIT,
                        (int16_t)APP_TRANSLATION_TARGET_RPM_LIMIT);
}

static uint16_t App_GetDynamicMarginPercentX100(int16_t move_speed_cmps)
{
    (void)move_speed_cmps;
    return APP_SOFT_LIMIT_MARGIN_PERCENT_X100;
}

static uint8_t App_GetDynamicMarginWindow(int16_t move_speed_cmps,
                                          int64_t *left_limit,
                                          int64_t *right_limit)
{
    int64_t raw_left_limit;
    int64_t raw_right_limit;
    int64_t travel_deg_x100;
    int64_t margin_deg_x100;
    uint16_t margin_percent_x100;

    if ((g_app_calibration_ready == 0U) ||
        (g_app_limit_pa2_valid == 0U) ||
        (g_app_limit_pa3_valid == 0U))
    {
        g_app_debug_translation_margin_deg_x100 = 0;
        g_app_debug_translation_left_soft_limit_deg_x100 = 0;
        g_app_debug_translation_right_soft_limit_deg_x100 = 0;
        g_app_normal_travel_deg_x100 = 0;
        return 0U;
    }

    raw_left_limit = g_app_limit_pa2_translation_deg_x100;
    raw_right_limit = g_app_limit_pa3_translation_deg_x100;

    if (raw_left_limit > raw_right_limit)
    {
        int64_t temp = raw_left_limit;
        raw_left_limit = raw_right_limit;
        raw_right_limit = temp;
    }

    travel_deg_x100 = raw_right_limit - raw_left_limit;
    if (travel_deg_x100 <= 0)
    {
        g_app_debug_translation_margin_deg_x100 = 0;
        g_app_debug_translation_left_soft_limit_deg_x100 = 0;
        g_app_debug_translation_right_soft_limit_deg_x100 = 0;
        g_app_normal_travel_deg_x100 = 0;
        return 0U;
    }

    margin_percent_x100 = App_GetDynamicMarginPercentX100(move_speed_cmps);
    margin_deg_x100 = (travel_deg_x100 * (int64_t)margin_percent_x100) / 10000LL;

    *left_limit = raw_left_limit + margin_deg_x100;
    *right_limit = raw_right_limit - margin_deg_x100;

    g_app_debug_translation_margin_deg_x100 = margin_deg_x100;
    g_app_debug_translation_left_soft_limit_deg_x100 = *left_limit;
    g_app_debug_translation_right_soft_limit_deg_x100 = *right_limit;
    g_app_normal_travel_deg_x100 = *right_limit - *left_limit;

    if (*right_limit <= *left_limit)
    {
        g_app_debug_translation_left_soft_limit_deg_x100 = 0;
        g_app_debug_translation_right_soft_limit_deg_x100 = 0;
        g_app_normal_travel_deg_x100 = 0;
        return 0U;
    }

    return 1U;
}

/* 将蓝牙 d2/d3 的速度单位换算成 6020 的目标 rpm。 */
static int16_t App_Scale6020RadpsX10ToRpm(int16_t load_radps_x10)
{
    int32_t rpm = ((int32_t)load_radps_x10 * 60L) / 628L;

    return App_ClampS16(rpm, -8000, 8000);
}

/* 为 6020 变速模式生成三角波速度指令。 */
static int16_t App_ComputeSweep6020RadpsX10(uint16_t period_ms, int16_t load_radps_min_x10, int16_t load_radps_max_x10)
{
    uint32_t phase_ms;
    uint32_t half_period;
    int32_t span;

    if (period_ms < APP_MIN_SWEEP_PERIOD_MS)
    {
        period_ms = APP_MIN_SWEEP_PERIOD_MS;
    }

    if (load_radps_max_x10 < load_radps_min_x10)
    {
        int16_t temp = load_radps_min_x10;
        load_radps_min_x10 = load_radps_max_x10;
        load_radps_max_x10 = temp;
    }

    phase_ms = g_app_tick_1khz % period_ms;
    half_period = period_ms / 2U;
    if (half_period == 0U)
    {
        half_period = 1U;
    }

    span = (int32_t)load_radps_max_x10 - (int32_t)load_radps_min_x10;

    if (phase_ms < half_period)
    {
        return (int16_t)(load_radps_min_x10 + ((span * (int32_t)phase_ms) / (int32_t)half_period));
    }

    return (int16_t)(load_radps_max_x10 - ((span * (int32_t)(phase_ms - half_period)) / (int32_t)(period_ms - half_period)));
}

/* 给镜像布置的 3508 双电机下发平移速度，同时给 6020 下发转速。 */
static void App_ApplyTranslationAndLoadTargets(int16_t move_rpm, int16_t load_rpm)
{
    int16_t clamped_move_rpm = App_ClampS16(move_rpm,
                                            (int16_t)-APP_TRANSLATION_TARGET_RPM_LIMIT,
                                            (int16_t)APP_TRANSLATION_TARGET_RPM_LIMIT);

    Motor_SetTranslationSpeed(clamped_move_rpm);
    Motor_SetSpeed(&motor_6020, App_ClampS16(load_rpm, -8000, 8000));
}

static void App_ApplyNormalSoftLimitedTranslation(int16_t move_speed_cmps, int16_t load_rpm)
{
    int16_t move_rpm;
    int16_t magnitude_rpm;
    int64_t left_limit;
    int64_t right_limit;

    move_rpm = App_ScaleMoveCmpsToRpm(move_speed_cmps);

    if (move_rpm == 0)
    {
        app_normal_translation_direction = 1;
        App_ApplyTranslationAndLoadTargets(0, load_rpm);
        return;
    }

    if (move_rpm < 0)
    {
        magnitude_rpm = (int16_t)(-move_rpm);
        app_normal_translation_direction = -1;
    }
    else
    {
        magnitude_rpm = move_rpm;
        if (app_normal_translation_direction == 0)
        {
            app_normal_translation_direction = 1;
        }
    }

    if (App_GetDynamicMarginWindow(move_speed_cmps, &left_limit, &right_limit) != 0U)
    {
        if (g_app_translation_deg_x100 >= right_limit)
        {
            app_normal_translation_direction = -1;
        }
        else if (g_app_translation_deg_x100 <= left_limit)
        {
            app_normal_translation_direction = 1;
        }
    }

    if (app_normal_translation_direction < 0)
    {
        magnitude_rpm = (int16_t)(-magnitude_rpm);
    }

    App_ApplyTranslationAndLoadTargets(magnitude_rpm, load_rpm);
}

/* 在限位触发时记录两个 3508 的多圈角和平移投影坐标。 */
static void App_RecordCalibrationAngle(uint16_t pin)
{
    int64_t left_angle_deg_x100 = Motor_GetMultiTurnAngleDegX100(&motor_3508_left);
    int64_t right_angle_deg_x100 = Motor_GetMultiTurnAngleDegX100(&motor_3508_right);
    int64_t translation_deg_x100 = App_GetTranslationAngleDegX100();

    if (pin == GPIO_PIN_2)
    {
        g_app_calib_pa2_left_angle_deg_x100 = left_angle_deg_x100;
        g_app_calib_pa2_right_angle_deg_x100 = right_angle_deg_x100;
        g_app_calib_pa2_translation_deg_x100 = translation_deg_x100;
        g_app_calib_pa2_valid = 1U;
    }
    else if (pin == GPIO_PIN_3)
    {
        g_app_calib_pa3_left_angle_deg_x100 = left_angle_deg_x100;
        g_app_calib_pa3_right_angle_deg_x100 = right_angle_deg_x100;
        g_app_calib_pa3_translation_deg_x100 = translation_deg_x100;
        g_app_calib_pa3_valid = 1U;
    }

    App_UpdateCalibrationWindow();

    if ((g_app_calib_pa2_valid != 0U) && (g_app_calib_pa3_valid != 0U))
    {
        if (pin == GPIO_PIN_2)
        {
            g_app_calib_target_translation_deg_x100 = translation_deg_x100 + g_app_calib_return_travel_deg_x100;
        }
        else
        {
            g_app_calib_target_translation_deg_x100 = translation_deg_x100 - g_app_calib_return_travel_deg_x100;
        }

        g_app_calib_state = APP_CALIB_STATE_RETURN_TO_SAFE_ZONE;
    }
    else
    {
        g_app_calib_state = APP_CALIB_STATE_WAIT_SECOND_LIMIT;
    }
}

static void App_RecordDebugCalibrationPoint(uint16_t pin)
{
    int64_t left_angle_deg_x100 = Motor_GetMultiTurnAngleDegX100(&motor_3508_left);
    int64_t right_angle_deg_x100 = Motor_GetMultiTurnAngleDegX100(&motor_3508_right);
    int64_t translation_deg_x100 = App_GetTranslationAngleDegX100();

    if ((pin == GPIO_PIN_2) && (g_app_calib_pa2_valid == 0U))
    {
        g_app_calib_pa2_left_angle_deg_x100 = left_angle_deg_x100;
        g_app_calib_pa2_right_angle_deg_x100 = right_angle_deg_x100;
        g_app_calib_pa2_translation_deg_x100 = translation_deg_x100;
        g_app_calib_pa2_valid = 1U;
        g_app_limit_pa2_translation_deg_x100 = translation_deg_x100;
        g_app_limit_pa2_valid = 1U;
    }
    else if ((pin == GPIO_PIN_3) && (g_app_calib_pa3_valid == 0U))
    {
        g_app_calib_pa3_left_angle_deg_x100 = left_angle_deg_x100;
        g_app_calib_pa3_right_angle_deg_x100 = right_angle_deg_x100;
        g_app_calib_pa3_translation_deg_x100 = translation_deg_x100;
        g_app_calib_pa3_valid = 1U;
        g_app_limit_pa3_translation_deg_x100 = translation_deg_x100;
        g_app_limit_pa3_valid = 1U;
    }

    App_UpdateDebugCalibrationWindow();
}

static uint8_t App_ShouldRestartCalibrationOnLimit(void)
{
    if (g_app_run_mode == APP_RUN_MODE_BLE_REMOTE)
    {
        return (uint8_t)(g_app_active_ble_mode != BLE_CTRL_STOP);
    }

    return (uint8_t)((g_app_run_mode == APP_RUN_MODE_DEBUG_NORMAL) ||
                     (g_app_run_mode == APP_RUN_MODE_DEBUG_TRANSLATION));
}

static void App_StartAutoRecalibration(uint16_t limit_pin)
{
    App_ResetDebugCalibrationState();
    recalibration_from_limit_latched = 1U;
    recalibration_restore_run_mode = g_app_run_mode;
    recalibration_restore_ble_mode = g_app_active_ble_mode;
    recalibration_move_cmps_latched = App_GetMoveCmpsForRecalibrationSource();
    App_RecordDebugCalibrationPoint(limit_pin);

    if (limit_pin == GPIO_PIN_2)
    {
        g_app_debug_calibration_direction = 1;
    }
    else if (limit_pin == GPIO_PIN_3)
    {
        g_app_debug_calibration_direction = -1;
    }
    else
    {
        g_app_debug_calibration_direction = 1;
    }
    Motor_ResetTranslationController();

    debug_calibration_mode_latched = 1U;
    App_ClearLimitState();

    if (g_app_run_mode == APP_RUN_MODE_BLE_REMOTE)
    {
        g_app_active_ble_mode = BLE_CTRL_CALIB;
        g_app_remote_ctrl.mode = BLE_CTRL_CALIB;
    }
    else
    {
        g_app_run_mode = APP_RUN_MODE_DEBUG_CALIBRATION;
    }
}

static void App_RestorePostRecalibrationMode(void)
{
    if (recalibration_from_limit_latched == 0U)
    {
        return;
    }

    if (recalibration_restore_run_mode == APP_RUN_MODE_BLE_REMOTE)
    {
        g_app_run_mode = APP_RUN_MODE_BLE_REMOTE;
        g_app_active_ble_mode = recalibration_restore_ble_mode;
        g_app_remote_ctrl.mode = recalibration_restore_ble_mode;
    }
    else if (recalibration_restore_run_mode != APP_RUN_MODE_STOP)
    {
        g_app_run_mode = recalibration_restore_run_mode;
    }

    recalibration_from_limit_latched = 0U;
    recalibration_restore_run_mode = APP_RUN_MODE_STOP;
    recalibration_restore_ble_mode = BLE_CTRL_STOP;
    recalibration_move_cmps_latched = APP_CALIB_DEFAULT_MOVE_CMPS;
}

/* 发送 UART 状态包前，填好状态、心跳回显、当前模式和链路标志。 */
static void App_FillStatusPacket(uint8_t state, uint8_t hb_seq, uint8_t active_mode, uint8_t flags)
{
    ble_status_tx_buf[0] = 0xA5U;
    ble_status_tx_buf[1] = APP_BLE_STATUS_CMD;
    ble_status_tx_buf[2] = state;
    ble_status_tx_buf[3] = hb_seq;
    ble_status_tx_buf[4] = active_mode;
    ble_status_tx_buf[5] = flags;
    ble_status_tx_buf[6] = App_CalcStatusChecksum(state, hb_seq, active_mode, flags);
    ble_status_tx_buf[7] = 0x5AU;
}

/* 如果上一帧已经发完，则启动下一次 UART6 心跳发送。 */
static void App_TryStartStatusTx(void)
{
    if (ble_status_tx_busy != 0U)
    {
        return;
    }

    App_FillStatusPacket(ble_status_pending_state,
                         ble_status_pending_hb_seq,
                         ble_status_pending_mode,
                         ble_status_pending_flags);
    ble_status_tx_busy = 1U;
    ble_status_tx_pending = 0U;

    if (HAL_UART_Transmit_DMA(&huart6, ble_status_tx_buf, APP_BLE_STATUS_PACKET_SIZE) != HAL_OK)
    {
        ble_status_tx_busy = 0U;
        ble_status_tx_pending = 1U;
    }
}

/* 如果蓝牙链路正忙，只保留最新的一份心跳状态。 */
static void App_QueueStatusTx(uint8_t state, uint8_t hb_seq, uint8_t active_mode, uint8_t flags)
{
    ble_status_pending_state = state;
    ble_status_pending_hb_seq = hb_seq;
    ble_status_pending_mode = active_mode;
    ble_status_pending_flags = flags;
    ble_status_tx_pending = 1U;
    App_TryStartStatusTx();
}

/* 收到上位机心跳后，只刷新链路在线状态和最新心跳序号，不改变控制模式。 */
static void App_HandleHeartbeatFrame(uint8_t hb_seq)
{
    last_ble_rx_ms = HAL_GetTick();
    g_app_ble_link_online = 1U;
    ble_last_heartbeat_seq = hb_seq;
}

/* 按字节解析手机侧发来的 8 字节协议帧，既支持控制命令也支持专门的心跳帧。 */
static void App_ParseBleByte(uint8_t byte)
{
    uint8_t mode;
    uint8_t d1;
    uint8_t d2;
    uint8_t d3;
    uint8_t d4;
    uint8_t checksum;

    if (ble_frame_index == 0U)
    {
        if (byte == 0xA5U)
        {
            ble_frame_buf[0] = byte;
            ble_frame_index = 1U;
        }
        return;
    }

    ble_frame_buf[ble_frame_index++] = byte;

    if (ble_frame_index < APP_BLE_CONTROL_PACKET_SIZE)
    {
        return;
    }

    ble_frame_index = 0U;

    if (ble_frame_buf[7] != 0x5AU)
    {
        return;
    }

    mode = ble_frame_buf[1];
    d1 = ble_frame_buf[2];
    d2 = ble_frame_buf[3];
    d3 = ble_frame_buf[4];
    d4 = ble_frame_buf[5];
    checksum = ble_frame_buf[6];

    if (checksum != App_CalcCommandChecksum(mode, d1, d2, d3, d4))
    {
        return;
    }

    if (mode == BLE_CTRL_HEARTBEAT)
    {
        App_HandleHeartbeatFrame(d1);
        return;
    }

    if (mode > BLE_CTRL_CALIB)
    {
        return;
    }

    g_ble_cmd.mode = mode;
    g_ble_cmd.d1 = d1;
    g_ble_cmd.d2 = d2;
    g_ble_cmd.d3 = d3;
    g_ble_cmd.d4 = d4;
    g_ble_cmd.valid = 1U;
    g_ble_cmd_updated = 1U;
}

/* 由 TIM6 的 1kHz 任务统一消费 UART6 环形缓冲区，避免在串口中断里直接跑协议状态机。 */
static void App_ProcessUart6Ring(void)
{
    uint8_t byte;

    while (App_Uart6RingPopByte(&byte) != 0U)
    {
        if (g_app_run_mode == APP_RUN_MODE_BLE_CONFIG)
        {
            App_ParseBleConfigByte(byte);
        }
        else
        {
            App_ParseBleByte(byte);
        }
    }
}

/* 蓝牙链路超时后强制进入停机态，避免掉线后仍保留上一条运动命令。 */
static void App_HandleBleLinkTimeout(void)
{
    if (g_app_run_mode != APP_RUN_MODE_BLE_REMOTE)
    {
        g_app_ble_link_online = 0U;
        return;
    }

    if ((HAL_GetTick() - last_ble_rx_ms) <= g_app_ble_timeout_ms)
    {
        return;
    }

    g_app_ble_link_online = 0U;
    g_app_active_ble_mode = BLE_CTRL_STOP;
    g_app_remote_ctrl.mode = BLE_CTRL_STOP;
    g_ble_cmd_updated = 0U;
    g_ble_cmd.valid = 0U;
    g_app_remote_ctrl.move_speed_cmps = 0;
    g_app_remote_ctrl.load_radps_x10 = 0;
    g_app_remote_ctrl.load_radps_min_x10 = 0;
    g_app_remote_ctrl.load_radps_max_x10 = 0;
    g_app_remote_ctrl.period_ms = 1000U;
    App_StopAllMotors();
}

/* 将最近一次通过校验的蓝牙包搬到本地栈变量。 */
static uint8_t App_ConsumeBleCommand(BLE_CmdPacket_t *packet)
{
    if (g_ble_cmd_updated == 0U)
    {
        return 0U;
    }

    packet->mode = g_ble_cmd.mode;
    packet->d1 = g_ble_cmd.d1;
    packet->d2 = g_ble_cmd.d2;
    packet->d3 = g_ble_cmd.d3;
    packet->d4 = g_ble_cmd.d4;
    packet->valid = g_ble_cmd.valid;
    g_ble_cmd_updated = 0U;

    return 1U;
}

/* 用最新蓝牙包刷新当前运行控制参数。 */
static void App_UpdateRemoteControlFromPacket(const BLE_CmdPacket_t *packet)
{
    uint16_t period_ms = (uint16_t)packet->d4 * 100U;
    uint8_t previous_mode = g_app_active_ble_mode;

    if (period_ms < APP_MIN_SWEEP_PERIOD_MS)
    {
        period_ms = APP_MIN_SWEEP_PERIOD_MS;
    }

    g_app_remote_ctrl.mode = packet->mode;
    g_app_remote_ctrl.move_speed_cmps = (int16_t)packet->d1;
    g_app_remote_ctrl.load_radps_x10 = (int16_t)packet->d2 - 100;
    g_app_remote_ctrl.load_radps_min_x10 = (int16_t)packet->d2 - 100;
    g_app_remote_ctrl.load_radps_max_x10 = (int16_t)packet->d3 - 100;
    g_app_remote_ctrl.period_ms = period_ms;
    g_app_active_ble_mode = packet->mode;

    if (packet->mode == BLE_CTRL_STOP)
    {
        App_ClearLimitState();
    }

    if ((packet->mode == BLE_CTRL_CALIB) && (previous_mode != BLE_CTRL_CALIB))
    {
        App_ResetDebugCalibrationState();
        App_ClearLimitState();
    }
}

/* 每个 1kHz 周期取走一帧待处理的蓝牙命令。 */
static void App_ProcessPendingBleCommand(void)
{
    BLE_CmdPacket_t packet;

    if (App_ConsumeBleCommand(&packet) == 0U)
    {
        return;
    }

    if (packet.valid == 0U)
    {
        return;
    }

    App_UpdateRemoteControlFromPacket(&packet);
}

/* 只有所有电机在线且未锁存限位故障时，心跳状态才判定为正常。 */
static void App_UpdateDeviceState(void)
{
    uint8_t left_online = Motor_IsOnline(&motor_3508_left);
    uint8_t right_online = Motor_IsOnline(&motor_3508_right);
    uint8_t load_online = Motor_IsOnline(&motor_6020);
    uint32_t uptime_ms = HAL_GetTick() - app_start_ms;
    uint8_t ble_required_online = 1U;

    if (g_app_run_mode == APP_RUN_MODE_BLE_REMOTE)
    {
        ble_required_online = g_app_ble_link_online;
    }

    if (g_app_limit_fault_active != 0U)
    {
        g_device_state = DEVICE_STATE_ERROR;
    }
    else if ((g_app_run_mode == APP_RUN_MODE_BLE_REMOTE) &&
             (ble_required_online == 0U) &&
             (uptime_ms >= APP_DEVICE_STATE_GRACE_MS))
    {
        g_device_state = DEVICE_STATE_ERROR;
    }
    else if ((left_online != 0U) && (right_online != 0U) && (load_online != 0U))
    {
        g_device_state = DEVICE_STATE_OK;
    }
    else if (uptime_ms < APP_DEVICE_STATE_GRACE_MS)
    {
        g_device_state = DEVICE_STATE_UNKNOWN;
    }
    else
    {
        g_device_state = DEVICE_STATE_ERROR;
    }
}

/* 第二次触发校准后，自动退回到安全行程范围内。 */
static void App_ApplyCalibrationReturn(int16_t load_rpm)
{
    int64_t remaining_deg_x100 = g_app_calib_target_translation_deg_x100 - g_app_translation_deg_x100;
    int16_t move_rpm = App_GetCalibrationReturnMoveRpm();

    if (App_AbsS64(remaining_deg_x100) <= APP_CALIB_TARGET_TOLERANCE_DEG_X100)
    {
        g_app_calib_state = APP_CALIB_STATE_DONE;
        App_ApplyTranslationAndLoadTargets(0, load_rpm);
        return;
    }

    if (remaining_deg_x100 < 0)
    {
        move_rpm = (int16_t)-move_rpm;
    }

    App_ApplyTranslationAndLoadTargets(move_rpm, load_rpm);
}

/* 根据当前运行模式处理 PA2/PA3 的触发。 */
static uint8_t App_HandleLimitState(void)
{
    if (g_app_run_mode == APP_RUN_MODE_STOP)
    {
        App_ClearLimitState();
        return 0U;
    }

    if (track_end_detected != 0U)
    {
        uint16_t limit_pin = g_app_last_limit_pin;

        track_end_detected = 0U;
        App_RecordLimitPosition(limit_pin);

        if (App_IsAutoCalibrationMode() != 0U)
        {
            if (debug_calibration_mode_latched == 0U)
            {
                debug_calibration_mode_latched = 1U;
                App_ResetDebugCalibrationState();
            }

            App_RecordDebugCalibrationPoint(limit_pin);

            if ((g_app_calib_pa2_valid != 0U) && (g_app_calib_pa3_valid != 0U))
            {
                g_app_debug_calibration_done = 1U;
                g_app_calibration_ready = 1U;
                App_RestorePostRecalibrationMode();
                App_ClearLimitState();
                App_StopAllMotors();
                return 1U;
            }

            if (limit_pin == GPIO_PIN_2)
            {
                g_app_debug_calibration_direction = 1;
            }
            else if (limit_pin == GPIO_PIN_3)
            {
                g_app_debug_calibration_direction = -1;
            }
            Motor_ResetTranslationController();

            App_ClearLimitState();
            return 0U;
        }
        else if (App_ShouldRestartCalibrationOnLimit() != 0U)
        {
            App_StartAutoRecalibration(limit_pin);
            return 0U;
        }
        else if (g_app_run_mode != APP_RUN_MODE_DEBUG_SLIP)
        {
            app_limit_stop_latched = 1U;
            g_app_limit_fault_active = 1U;
            g_device_state = DEVICE_STATE_ERROR;
        }
    }

    if ((app_limit_stop_latched != 0U) || (g_app_limit_fault_active != 0U))
    {
        App_StopAllMotors();
        return 1U;
    }

    return 0U;
}

/* 蓝牙遥控模式负责正常运行时的平移与 6020 转速控制。 */
static void App_ApplyBleRemoteMode(void)
{
    int16_t load_rpm;
    int16_t load_radps_x10;

    if (g_app_active_ble_mode == BLE_CTRL_STOP)
    {
        App_StopAllMotors();
        return;
    }

    if (g_app_ble_link_online == 0U)
    {
        App_StopAllMotors();
        return;
    }

    if ((g_app_active_ble_mode != BLE_CTRL_CALIB) && (g_app_calibration_ready == 0U))
    {
        App_StopAllMotors();
        return;
    }

    switch (g_app_active_ble_mode)
    {
    case BLE_CTRL_CONST:
        load_rpm = App_Scale6020RadpsX10ToRpm(g_app_remote_ctrl.load_radps_x10);
        App_ApplyNormalSoftLimitedTranslation(g_app_remote_ctrl.move_speed_cmps, load_rpm);
        break;

    case BLE_CTRL_SWEEP:
        load_radps_x10 = App_ComputeSweep6020RadpsX10(g_app_remote_ctrl.period_ms,
                                                      g_app_remote_ctrl.load_radps_min_x10,
                                                      g_app_remote_ctrl.load_radps_max_x10);
        load_rpm = App_Scale6020RadpsX10ToRpm(load_radps_x10);
        App_ApplyNormalSoftLimitedTranslation(g_app_remote_ctrl.move_speed_cmps, load_rpm);
        break;

    case BLE_CTRL_CALIB:
        App_ApplyDebugCalibrationMode();
        break;

    default:
        App_StopAllMotors();
        break;
    }
}

/* 无需蓝牙也能运行的正常调试模式。 */
static void App_ApplyDebugNormalMode(void)
{
    int16_t load_rpm = App_Scale6020RadpsX10ToRpm(g_app_debug_6020_radps_x10);

    App_ApplyNormalSoftLimitedTranslation((int16_t)g_app_debug_normal_move_cmps, load_rpm);
}

/* 直接给 3508 双电机灌电流、用于寻找打滑点的调试模式。 */
static void App_ApplyDebugSlipMode(void)
{
    Motor_SetTranslationCurrent(g_app_debug_slip_current);

    if (g_app_debug_6020_target_rpm == 0)
    {
        Motor_SetCurrent(&motor_6020, 0);
    }
    else
    {
        Motor_SetSpeed(&motor_6020, g_app_debug_6020_target_rpm);
    }
}

static void App_ApplyDebug6020StepMode(void)
{
    uint32_t now_ms = HAL_GetTick();
    uint32_t elapsed_ms;

    if (debug_6020_step_mode_latched == 0U)
    {
        debug_6020_step_mode_latched = 1U;
        debug_6020_step_start_ms = now_ms;
        g_app_debug_6020_step_elapsed_ms = 0U;
        g_app_debug_6020_step_active = 1U;
        debug_6020_step_translation_pid_saved = 1U;
        debug_6020_step_prev_translation_kp = motor_translation_pid.kp;
        debug_6020_step_prev_translation_ki = motor_translation_pid.ki;
        debug_6020_step_prev_translation_kd = motor_translation_pid.kd;
        Motor_ResetTranslationController();
    }

    motor_translation_pid.kp = 66.0f;
    motor_translation_pid.ki = 26.0f;
    motor_translation_pid.kd = 0.06f;
    Motor_SetTranslationSpeed(0);

    elapsed_ms = now_ms - debug_6020_step_start_ms;
    if (elapsed_ms > 0xFFFFU)
    {
        elapsed_ms = 0xFFFFU;
    }
    g_app_debug_6020_step_elapsed_ms = (uint16_t)elapsed_ms;

    if (elapsed_ms < g_app_debug_6020_step_duration_ms)
    {
        g_app_debug_6020_step_active = 1U;
        Motor_SetCurrent(&motor_6020, g_app_debug_6020_step_current);
    }
    else
    {
        g_app_debug_6020_step_active = 0U;
        Motor_SetCurrent(&motor_6020, 0);
    }
}

static void App_ApplyDebugCalibrationMode(void)
{
    int16_t move_rpm;
    int16_t calibration_move_cmps;

    if (debug_calibration_mode_latched == 0U)
    {
        debug_calibration_mode_latched = 1U;
        App_ResetDebugCalibrationState();
    }

    if (g_app_debug_calibration_done != 0U)
    {
        App_StopAllMotors();
        return;
    }

    if (recalibration_from_limit_latched != 0U)
    {
        calibration_move_cmps = recalibration_move_cmps_latched;
    }
    else
    {
        calibration_move_cmps = g_app_debug_calibration_move_cmps;
    }

    move_rpm = App_ScaleMoveCmpsToRpm(calibration_move_cmps);
    if (g_app_debug_calibration_direction < 0)
    {
        move_rpm = (int16_t)(-move_rpm);
    }
    else
    {
        g_app_debug_calibration_direction = 1;
    }

    App_ApplyTranslationAndLoadTargets(move_rpm, 0);
}

static void App_ApplyDebugTranslationMode(void)
{
    int64_t left_limit;
    int64_t right_limit;
    int16_t move_rpm = App_ScaleMoveCmpsToRpm((int16_t)g_app_debug_translation_move_cmps);

    if (App_GetDynamicMarginWindow((int16_t)g_app_debug_translation_move_cmps,
                                   &left_limit,
                                   &right_limit) != 0U)
    {
        if (g_app_translation_deg_x100 >= right_limit)
        {
            g_app_debug_translation_direction = -1;
        }
        else if (g_app_translation_deg_x100 <= left_limit)
        {
            g_app_debug_translation_direction = 1;
        }
    }

    if (g_app_debug_translation_direction < 0)
    {
        move_rpm = (int16_t)(-move_rpm);
    }
    else
    {
        g_app_debug_translation_direction = 1;
    }

    App_ApplyTranslationAndLoadTargets(move_rpm, 0);
}

/* 1kHz 控制任务使用的顶层运行模式分发器。 */
static void App_ApplyBleConfigMode(void)
{
    const uint8_t *command = NULL;
    uint16_t command_size = 0U;
    uint32_t now_ms = HAL_GetTick();

    App_StopAllMotors();
    g_app_ble_link_online = 0U;
    g_app_active_ble_mode = BLE_CTRL_STOP;

    if (ble_config_mode_latched == 0U)
    {
        ble_config_mode_latched = 1U;
        App_ResetBleConfigSequence();
        ble_status_tx_pending = 0U;
        ble_status_tx_busy = 0U;
        ble_frame_index = 0U;
        g_ble_cmd_updated = 0U;
        g_ble_cmd.valid = 0U;
        g_app_remote_ctrl.mode = BLE_CTRL_STOP;
        g_app_remote_ctrl.move_speed_cmps = 0;
        g_app_remote_ctrl.load_radps_x10 = 0;
        g_app_remote_ctrl.load_radps_min_x10 = 0;
        g_app_remote_ctrl.load_radps_max_x10 = 0;
        g_app_remote_ctrl.period_ms = 1000U;
        last_ble_rx_ms = now_ms;
        ble_config_next_send_ms = now_ms + 100U;
        g_app_ble_config_result = 1U;
        g_app_ble_config_step = 1U;
        return;
    }

    if (g_app_ble_config_done != 0U)
    {
        g_app_ble_config_step = 8U;
        return;
    }

    if (ble_config_waiting_response != 0U)
    {
        if (ble_config_seen_error != 0U)
        {
            g_app_ble_config_result = 4U;
            ble_config_waiting_response = 0U;
            return;
        }

        if (App_IsBleConfigResponseMatched(ble_config_sequence_index) != 0U)
        {
            ble_config_waiting_response = 0U;
            ble_config_retry_count = 0U;
            ble_config_sequence_index++;
            ble_config_next_send_ms = now_ms + 100U;

            if (ble_config_sequence_index >= 7U)
            {
                g_app_ble_config_step = 8U;
                g_app_ble_config_done = 1U;
                g_app_ble_config_result = 2U;
            }
            else
            {
                g_app_ble_config_step = (uint8_t)(ble_config_sequence_index + 1U);
            }
            return;
        }

        if (now_ms < ble_config_deadline_ms)
        {
            return;
        }

        ble_config_waiting_response = 0U;

        if (ble_config_retry_count < APP_BLE_CONFIG_RETRY_LIMIT)
        {
            ble_config_retry_count++;
            ble_config_next_send_ms = now_ms + 100U;
            return;
        }

        g_app_ble_config_result = 3U;
        return;
    }

    if (now_ms < ble_config_next_send_ms)
    {
        return;
    }

    if (App_GetBleConfigCommand(ble_config_sequence_index, &command, &command_size) == 0U)
    {
        g_app_ble_config_step = 8U;
        g_app_ble_config_done = 1U;
        g_app_ble_config_result = 2U;
        return;
    }

    g_app_ble_config_step = (uint8_t)(ble_config_sequence_index + 1U);
    App_ResetBleConfigResponseFlags();

    if (HAL_UART_Transmit_DMA(&huart6, (uint8_t *)command, command_size) != HAL_OK)
    {
        return;
    }

    ble_config_waiting_response = 1U;
    ble_config_deadline_ms = now_ms + APP_BLE_CONFIG_TIMEOUT_MS;
}

static void App_ExecuteRunMode(void)
{
    switch (g_app_run_mode)
    {
    case APP_RUN_MODE_STOP:
        App_StopAllMotors();
        break;

    case APP_RUN_MODE_BLE_REMOTE:
        App_ApplyBleRemoteMode();
        break;

    case APP_RUN_MODE_DEBUG_NORMAL:
        App_ApplyDebugNormalMode();
        break;

    case APP_RUN_MODE_DEBUG_SLIP:
        App_ApplyDebugSlipMode();
        break;

    case APP_RUN_MODE_BLE_CONFIG:
        App_ApplyBleConfigMode();
        break;

    case APP_RUN_MODE_DEBUG_TRANSLATION:
        App_ApplyDebugTranslationMode();
        break;

    case APP_RUN_MODE_DEBUG_CALIBRATION:
        App_ApplyDebugCalibrationMode();
        break;

    case APP_RUN_MODE_DEBUG_6020_STEP:
        App_ApplyDebug6020StepMode();
        break;

    default:
        App_StopAllMotors();
        break;
    }
}

/* 初始化电机、蓝牙通信状态、校准状态和超时计时器。 */
void App_Init(void)
{
    Motor_Init();

    track_end_detected = 0U;
    g_app_active_ble_mode = BLE_CTRL_STOP;
    g_app_tick_1khz = 0U;
    g_device_state = DEVICE_STATE_UNKNOWN;
    g_app_ble_link_online = 0U;
    g_app_calibration_ready = 0U;
    ble_last_heartbeat_seq = 0U;
    g_app_ble_config_step = 0U;
    g_app_ble_config_done = 0U;
    g_app_ble_config_result = 0U;
    g_ble_cmd_updated = 0U;

    g_ble_cmd.mode = BLE_CTRL_STOP;
    g_ble_cmd.d1 = 0U;
    g_ble_cmd.d2 = 0U;
    g_ble_cmd.d3 = 0U;
    g_ble_cmd.d4 = 0U;
    g_ble_cmd.valid = 0U;

    g_app_remote_ctrl.mode = BLE_CTRL_STOP;
    g_app_remote_ctrl.move_speed_cmps = 0;
    g_app_remote_ctrl.load_radps_x10 = 0;
    g_app_remote_ctrl.load_radps_min_x10 = 0;
    g_app_remote_ctrl.load_radps_max_x10 = 0;
    g_app_remote_ctrl.period_ms = 1000U;
    g_app_translation_deg_x100 = 0;
    App_ResetCalibrationState();
    g_app_debug_calibration_direction = 1;
    g_app_debug_calibration_done = 0U;
    g_app_debug_6020_step_elapsed_ms = 0U;
    g_app_debug_6020_step_active = 0U;
    g_app_debug_translation_left_soft_limit_deg_x100 = 0;
    g_app_debug_translation_right_soft_limit_deg_x100 = 0;

    uart6_ring_head = 0U;
    uart6_ring_tail = 0U;
    g_app_uart6_ring_count = 0U;
    g_app_uart6_ring_overflow_count = 0U;
    g_app_limit_trigger_count = 0U;
    g_app_last_limit_level = 0xFFU;
    g_app_last_limit_source = 0U;
    g_app_limit_pa2_translation_deg_x100 = 0;
    g_app_limit_pa3_translation_deg_x100 = 0;
    g_app_limit_travel_deg_x100 = 0;
    g_app_limit_pa2_valid = 0U;
    g_app_limit_pa3_valid = 0U;
    ble_frame_index = 0U;
    ble_status_tx_busy = 0U;
    ble_status_tx_pending = 0U;
    ble_status_pending_state = (uint8_t)DEVICE_STATE_UNKNOWN;
    ble_status_pending_hb_seq = 0U;
    ble_status_pending_mode = BLE_CTRL_STOP;
    ble_status_pending_flags = 0U;
    ble_config_mode_latched = 0U;
    ble_config_sequence_index = 0U;
    ble_config_retry_count = 0U;
    ble_config_waiting_response = 0U;
    ble_config_next_send_ms = 0U;
    ble_config_deadline_ms = 0U;
    debug_calibration_mode_latched = 0U;
    debug_6020_step_mode_latched = 0U;
    debug_6020_step_start_ms = 0U;
    app_normal_translation_direction = 1;
    App_ResetBleConfigResponseFlags();
    limit_pa2_last_irq_ms = 0U;
    limit_pa3_last_irq_ms = 0U;
    g_app_last_limit_level = 0xFFU;
    g_app_last_limit_source = 0U;

    app_start_ms = HAL_GetTick();
    last_ble_rx_ms = app_start_ms;

    App_ClearLimitState();
    App_UpdateSwitchLevels();
    App_StopAllMotors();
    App_StartUartReceive();
}

/* 为旧版示例和测试代码保留的兼容封装。 */
void App_Control(void)
{
    App_1kHzTask();
}

/* TIM6 驱动的 1kHz 主任务：蓝牙解码、限位处理、运动更新、CAN 发送、状态心跳。 */
void App_1kHzTask(void)
{
    g_app_tick_1khz++;
    App_UpdateSwitchLevels();
    App_ServiceLimitDebounce();
    App_UpdateTranslationFeedback();

    if (huart6.hdmarx != NULL)
    {
        App_SyncUart6DmaToRing((uint16_t)(APP_UART6_DMA_RX_BUFFER_SIZE -
                                          __HAL_DMA_GET_COUNTER(huart6.hdmarx)),
                               0U);
    }

    App_ProcessUart6Ring();
    App_ProcessPendingBleCommand();
    App_HandleBleLinkTimeout();
    App_UpdateDeviceState();

    if (g_app_run_mode != APP_RUN_MODE_BLE_CONFIG)
    {
        App_DisarmBleConfigMode();
    }

    if (App_IsAutoCalibrationMode() == 0U)
    {
        debug_calibration_mode_latched = 0U;
    }

    if (g_app_run_mode != APP_RUN_MODE_DEBUG_6020_STEP)
    {
        if (debug_6020_step_translation_pid_saved != 0U)
        {
            motor_translation_pid.kp = debug_6020_step_prev_translation_kp;
            motor_translation_pid.ki = debug_6020_step_prev_translation_ki;
            motor_translation_pid.kd = debug_6020_step_prev_translation_kd;
            debug_6020_step_translation_pid_saved = 0U;
        }
        debug_6020_step_mode_latched = 0U;
        debug_6020_step_start_ms = 0U;
        g_app_debug_6020_step_elapsed_ms = 0U;
        g_app_debug_6020_step_active = 0U;
    }

    if (App_HandleLimitState() == 0U)
    {
        App_ExecuteRunMode();
    }

    Motor_CANSend();

    if ((g_app_run_mode != APP_RUN_MODE_BLE_CONFIG) &&
        ((g_app_tick_1khz % APP_STATUS_HEARTBEAT_DIVIDER) == 0U))
    {
        App_QueueStatusTx((uint8_t)g_device_state,
                          ble_last_heartbeat_seq,
                          g_app_active_ble_mode,
                          App_GetBleStatusFlags());
    }
}

/* UART6 在空闲中断或 DMA 环形缓冲区整段写满时进入回调，按写指针同步新增字节。 */
void App_UART6_RxEventCallback(uint16_t size)
{
    uint8_t wrapped_once = 0U;

    if ((HAL_UARTEx_GetRxEventType(&huart6) == HAL_UART_RXEVENT_TC) &&
        (size == APP_UART6_DMA_RX_BUFFER_SIZE))
    {
        wrapped_once = 1U;
    }

    App_SyncUart6DmaToRing(size, wrapped_once);
}

/* UART6 发送完成回调：若有待发状态包，则继续发送下一帧。 */
void App_UART6_TxCpltCallback(void)
{
    ble_status_tx_busy = 0U;

    if (ble_status_tx_pending != 0U)
    {
        App_TryStartStatusTx();
    }
}

/* UART6 出错恢复回调：BLE 遥控时立即停机并重建接收链路，避免掉线后保留旧命令。 */
void App_UART6_ErrorCallback(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    g_app_ble_link_online = 0U;
    uart6_dma_last_pos = 0U;

    if (g_app_run_mode == APP_RUN_MODE_BLE_REMOTE)
    {
        g_app_active_ble_mode = BLE_CTRL_STOP;
        g_app_remote_ctrl.mode = BLE_CTRL_STOP;
        g_ble_cmd_updated = 0U;
        g_ble_cmd.valid = 0U;
        g_app_remote_ctrl.move_speed_cmps = 0;
        g_app_remote_ctrl.load_radps_x10 = 0;
        g_app_remote_ctrl.load_radps_min_x10 = 0;
        g_app_remote_ctrl.load_radps_max_x10 = 0;
        g_app_remote_ctrl.period_ms = 1000U;
        App_StopAllMotors();
    }
    else if (g_app_run_mode == APP_RUN_MODE_BLE_CONFIG)
    {
        ble_config_waiting_response = 0U;
        g_app_ble_config_result = 4U;
    }

    (void)HAL_UART_AbortReceive(&huart6);
    App_StartUartReceive();
}

/* EXTI 侧的限位回调：记录触发引脚并立刻切断运动输出。 */
void TrackEnd_Callback(uint16_t pin)
{
    GPIO_PinState pin_level;
    uint32_t now_ms;
    volatile uint32_t *last_irq_ms;

    if ((pin != GPIO_PIN_2) && (pin != GPIO_PIN_3))
    {
        return;
    }

    pin_level = HAL_GPIO_ReadPin(GPIOA, pin);

    if (pin_level == APP_LIMIT_ACTIVE_LEVEL)
    {
        now_ms = HAL_GetTick();
        last_irq_ms = (pin == GPIO_PIN_2) ? &limit_pa2_last_irq_ms : &limit_pa3_last_irq_ms;

        if ((*last_irq_ms == 0U) || ((now_ms - *last_irq_ms) >= APP_LIMIT_DEBOUNCE_MS))
        {
            *last_irq_ms = now_ms;
            App_LatchLimitEvent(pin, 1U);
        }
    }
}
