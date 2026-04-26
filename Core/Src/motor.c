#include "motor.h"

/* 应用层持有的三个电机对象。 */
Motor_TypeDef motor_3508_left;
Motor_TypeDef motor_3508_right;
Motor_TypeDef motor_6020;
PID_TypeDef motor_translation_pid;

volatile uint16_t g_motor_last_rx_stdid = 0U;
volatile uint32_t g_motor_rx_count = 0U;
volatile uint8_t g_motor_last_rx_data[8] = {0U};
volatile float g_motor_translation_feedforward_gain = 2.0f;
volatile int16_t g_motor_translation_feedforward_command = 0;
volatile int16_t g_motor_translation_target_speed = 0;
volatile int16_t g_motor_translation_feedback_speed = 0;
volatile int16_t g_motor_translation_feedback_speed_avg = 0;
volatile int16_t g_motor_translation_command = 0;
volatile int16_t g_motor_6020_feedback_speed_avg = 0;
volatile uint16_t g_motor_translation_output_usage_permille = 0U;
volatile uint16_t g_motor_translation_output_peak_usage_permille = 0U;
volatile uint8_t g_motor_translation_at_limit = 0U;
volatile uint16_t g_motor_6020_output_usage_permille = 0U;
volatile uint16_t g_motor_6020_output_peak_usage_permille = 0U;
volatile uint8_t g_motor_6020_at_limit = 0U;

/* 正向平移时，两侧 3508 轴向转动方向相反。 */
static int16_t chassis_target_speed = 0;
#define CHASSIS_LEFT_TRANSLATION_SIGN   (-1)
#define CHASSIS_RIGHT_TRANSLATION_SIGN  (1)

/* DJI 电机编码器是 13 位单圈值，每圈范围 0..8191。 */
#define MOTOR_ECD_RESOLUTION      8192
#define MOTOR_ECD_WRAP_THRESHOLD  (MOTOR_ECD_RESOLUTION / 2)
#define MOTOR_TRANSLATION_COMMAND_LIMIT    9000
#define MOTOR_6020_COMMAND_LIMIT          16384
#define MOTOR_TRANSLATION_FEEDBACK_FILTER_SIZE   8
#define MOTOR_6020_FEEDBACK_FILTER_SIZE        20

static int16_t translation_feedback_filter_buf[MOTOR_TRANSLATION_FEEDBACK_FILTER_SIZE] = {0};
static uint8_t translation_feedback_filter_index = 0U;
static uint8_t translation_feedback_filter_count = 0U;
static int16_t motor_6020_feedback_filter_buf[MOTOR_6020_FEEDBACK_FILTER_SIZE] = {0};
static uint8_t motor_6020_feedback_filter_index = 0U;
static uint8_t motor_6020_feedback_filter_count = 0U;

static int16_t Motor_FilterTranslationFeedback(int16_t sample)
{
    int32_t sum = 0;
    uint8_t i;

    translation_feedback_filter_buf[translation_feedback_filter_index] = sample;
    translation_feedback_filter_index++;
    if (translation_feedback_filter_index >= MOTOR_TRANSLATION_FEEDBACK_FILTER_SIZE)
    {
        translation_feedback_filter_index = 0U;
    }

    if (translation_feedback_filter_count < MOTOR_TRANSLATION_FEEDBACK_FILTER_SIZE)
    {
        translation_feedback_filter_count++;
    }

    for (i = 0U; i < translation_feedback_filter_count; i++)
    {
        sum += translation_feedback_filter_buf[i];
    }

    return (int16_t)(sum / (int32_t)translation_feedback_filter_count);
}

static int16_t Motor_Filter6020Feedback(int16_t sample)
{
    int32_t sum = 0;
    uint8_t i;

    motor_6020_feedback_filter_buf[motor_6020_feedback_filter_index] = sample;
    motor_6020_feedback_filter_index++;
    if (motor_6020_feedback_filter_index >= MOTOR_6020_FEEDBACK_FILTER_SIZE)
    {
        motor_6020_feedback_filter_index = 0U;
    }

    if (motor_6020_feedback_filter_count < MOTOR_6020_FEEDBACK_FILTER_SIZE)
    {
        motor_6020_feedback_filter_count++;
    }

    for (i = 0U; i < motor_6020_feedback_filter_count; i++)
    {
        sum += motor_6020_feedback_filter_buf[i];
    }

    return (int16_t)(sum / (int32_t)motor_6020_feedback_filter_count);
}

static int16_t Motor_ClampTranslationCommand(int32_t value);
static int16_t Motor_Clamp6020Command(int32_t value);
static uint16_t Motor_GetUsagePermille(int16_t command, int16_t limit);
static void Motor_UpdateTranslationOutputState(int16_t command);
static void Motor_Update6020OutputState(int16_t command);

static uint16_t Motor_GetUsagePermille(int16_t command, int16_t limit)
{
    int32_t abs_command = command;

    if (abs_command < 0)
    {
        abs_command = -abs_command;
    }

    if (abs_command >= limit)
    {
        return 1000U;
    }

    return (uint16_t)(((uint32_t)abs_command * 1000U) / (uint32_t)limit);
}

static void Motor_UpdateTranslationOutputState(int16_t command)
{
    uint16_t usage_permille = Motor_GetUsagePermille(command, MOTOR_TRANSLATION_COMMAND_LIMIT);

    g_motor_translation_output_usage_permille = usage_permille;
    g_motor_translation_at_limit = (uint8_t)(usage_permille >= 1000U);
    if (usage_permille > g_motor_translation_output_peak_usage_permille)
    {
        g_motor_translation_output_peak_usage_permille = usage_permille;
    }
}

static void Motor_Update6020OutputState(int16_t command)
{
    uint16_t usage_permille = Motor_GetUsagePermille(command, MOTOR_6020_COMMAND_LIMIT);

    g_motor_6020_output_usage_permille = usage_permille;
    g_motor_6020_at_limit = (uint8_t)(usage_permille >= 1000U);
    if (usage_permille > g_motor_6020_output_peak_usage_permille)
    {
        g_motor_6020_output_peak_usage_permille = usage_permille;
    }
}

static int16_t Motor_GetTranslationFeedbackSpeed(void)
{
    int32_t left_projection = (int32_t)CHASSIS_LEFT_TRANSLATION_SIGN * motor_3508_left.current_speed;
    int32_t right_projection = (int32_t)CHASSIS_RIGHT_TRANSLATION_SIGN * motor_3508_right.current_speed;

    return (int16_t)((left_projection + right_projection) / 2);
}

static void Motor_UpdateTranslationControl(void)
{
    int16_t feedforward_command;
    int16_t translation_command;

    if ((motor_3508_left.mode != MOTOR_MODE_SPEED) || (motor_3508_right.mode != MOTOR_MODE_SPEED))
    {
        return;
    }

    if ((Motor_IsOnline(&motor_3508_left) == 0U) || (Motor_IsOnline(&motor_3508_right) == 0U))
    {
        g_motor_translation_feedback_speed = 0;
        g_motor_translation_feedback_speed_avg = 0;
        g_motor_translation_feedforward_command = 0;
        g_motor_translation_command = 0;
        g_motor_translation_output_usage_permille = 0U;
        g_motor_translation_at_limit = 0U;
        motor_3508_left.command = 0;
        motor_3508_right.command = 0;
        return;
    }

    g_motor_translation_feedback_speed = Motor_GetTranslationFeedbackSpeed();
    g_motor_translation_feedback_speed_avg = Motor_FilterTranslationFeedback(g_motor_translation_feedback_speed);
    feedforward_command = Motor_ClampTranslationCommand((int32_t)(g_motor_translation_feedforward_gain *
                                                                  (float)g_motor_translation_target_speed));
    g_motor_translation_feedforward_command = feedforward_command;
    translation_command = Motor_ClampTranslationCommand((int32_t)PID_Calculate(&motor_translation_pid,
                                                                               (float)g_motor_translation_feedback_speed) +
                                                        (int32_t)feedforward_command);
    g_motor_translation_command = translation_command;
    Motor_UpdateTranslationOutputState(translation_command);
    motor_3508_left.command = Motor_ClampTranslationCommand((int32_t)(CHASSIS_LEFT_TRANSLATION_SIGN * translation_command));
    motor_3508_right.command = Motor_ClampTranslationCommand((int32_t)(CHASSIS_RIGHT_TRANSLATION_SIGN * translation_command));
}


/* 将 CAN 电流指令限制在控制器允许的有符号范围内。 */
static int16_t Motor_ClampTranslationCommand(int32_t value)
{
    if (value > MOTOR_TRANSLATION_COMMAND_LIMIT)
    {
        return MOTOR_TRANSLATION_COMMAND_LIMIT;
    }

    if (value < -MOTOR_TRANSLATION_COMMAND_LIMIT)
    {
        return -MOTOR_TRANSLATION_COMMAND_LIMIT;
    }

    return (int16_t)value;
}

static int16_t Motor_Clamp6020Command(int32_t value)
{
    if (value > MOTOR_6020_COMMAND_LIMIT)
    {
        return MOTOR_6020_COMMAND_LIMIT;
    }

    if (value < -MOTOR_6020_COMMAND_LIMIT)
    {
        return -MOTOR_6020_COMMAND_LIMIT;
    }

    return (int16_t)value;
}

static Motor_TypeDef *Motor_GetByFeedbackStdId(uint16_t std_id)
{
    if (std_id == MOTOR_3508_LEFT_FEEDBACK_STDID)
    {
        return &motor_3508_left;
    }

    if (std_id == MOTOR_3508_RIGHT_FEEDBACK_STDID)
    {
        return &motor_3508_right;
    }

    if (std_id == MOTOR_6020_FEEDBACK_STDID)
    {
        return &motor_6020;
    }

    return NULL;
}

/* 初始化三个电机对象，并配置 CAN 接收过滤器。 */
void Motor_Init(void)
{
    CAN_FilterTypeDef sFilterConfig;

    Motor_InitMotor(&motor_3508_left, MOTOR_3508_LEFT_ID, 5.0f, 0.1f, 0.5f);
    Motor_InitMotor(&motor_3508_right, MOTOR_3508_RIGHT_ID, 5.0f, 0.1f, 0.5f);
    Motor_InitMotor(&motor_6020, MOTOR_6020_LOAD_ID, 8.0f, 0.2f, 0.8f);
    PID_Init(&motor_translation_pid, 66.0f, 26.0f, 0.06f, 0.001f, (float)MOTOR_TRANSLATION_COMMAND_LIMIT);

    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

/* 初始化单个电机对象及其速度环 PID。 */
void Motor_InitMotor(Motor_TypeDef *motor, uint16_t id, float kp, float ki, float kd)
{
    motor->id = id;
    motor->target_speed = 0;
    motor->current_speed = 0;
    motor->command = 0;
    motor->mode = MOTOR_MODE_SPEED;
    motor->online = 0U;
    motor->last_rx_tick = HAL_GetTick();
    motor->last_ecd = 0U;
    motor->total_ecd = 0;
    motor->total_angle_deg_x100 = 0;
    motor->ecd_valid = 0U;

    motor->rx_data.id = id;
    motor->rx_data.ecd = 0U;
    motor->rx_data.speed = 0;
    motor->rx_data.real_current = 0;
    motor->rx_data.temp = 0U;
    motor->rx_data.error = 0U;

    if (id == MOTOR_6020_LOAD_ID)
    {
        PID_Init(&motor->speed_pid, kp, ki, kd, 0.001f, (float)MOTOR_6020_COMMAND_LIMIT);
    }
    else
    {
        PID_Init(&motor->speed_pid, kp, ki, kd, 0.001f, (float)MOTOR_TRANSLATION_COMMAND_LIMIT);
    }
}

/* 速度模式下，电机在每次 CAN 发送前都会执行一次 PID 计算。 */
void Motor_SetSpeed(Motor_TypeDef *motor, int16_t speed)
{
    motor->target_speed = speed;
    motor->mode = MOTOR_MODE_SPEED;
    PID_SetTarget(&motor->speed_pid, (float)speed);
}

/* 除非当前通道处于直接电流模式，否则执行一次速度环更新。 */
void Motor_SpeedControl(Motor_TypeDef *motor)
{
    if (motor->mode != MOTOR_MODE_SPEED)
    {
        return;
    }

    if (Motor_IsOnline(motor) == 0U)
    {
        motor->command = 0;
        if (motor == &motor_6020)
        {
            g_motor_6020_output_usage_permille = 0U;
            g_motor_6020_at_limit = 0U;
        }
        return;
    }

    if (motor == &motor_6020)
    {
        motor->command = Motor_Clamp6020Command((int32_t)PID_Calculate(&motor->speed_pid, (float)motor->current_speed));
        Motor_Update6020OutputState(motor->command);
    }
    else
    {
        motor->command = Motor_ClampTranslationCommand((int32_t)PID_Calculate(&motor->speed_pid, (float)motor->current_speed));
    }
}

/* 电流模式会绕过 PID，直接下发目标电流。 */
void Motor_SetCurrent(Motor_TypeDef *motor, int16_t current)
{
    motor->mode = MOTOR_MODE_CURRENT;
    motor->target_speed = 0;
    if (motor == &motor_6020)
    {
        motor->command = Motor_Clamp6020Command(current);
        Motor_Update6020OutputState(motor->command);
    }
    else
    {
        motor->command = Motor_ClampTranslationCommand(current);
    }
}

void Motor_SetTranslationSpeed(int16_t speed)
{
    chassis_target_speed = speed;
    g_motor_translation_target_speed = speed;

    motor_3508_left.target_speed = (int16_t)(CHASSIS_LEFT_TRANSLATION_SIGN * speed);
    motor_3508_right.target_speed = (int16_t)(CHASSIS_RIGHT_TRANSLATION_SIGN * speed);
    motor_3508_left.mode = MOTOR_MODE_SPEED;
    motor_3508_right.mode = MOTOR_MODE_SPEED;

    PID_SetTarget(&motor_translation_pid, (float)speed);
}

void Motor_SetTranslationCurrent(int16_t current)
{
    chassis_target_speed = 0;
    g_motor_translation_target_speed = 0;
    g_motor_translation_command = current;
    Motor_UpdateTranslationOutputState(current);

    motor_3508_left.mode = MOTOR_MODE_CURRENT;
    motor_3508_right.mode = MOTOR_MODE_CURRENT;
    motor_3508_left.target_speed = 0;
    motor_3508_right.target_speed = 0;
    motor_3508_left.command = Motor_ClampTranslationCommand((int32_t)(CHASSIS_LEFT_TRANSLATION_SIGN * current));
    motor_3508_right.command = Motor_ClampTranslationCommand((int32_t)(CHASSIS_RIGHT_TRANSLATION_SIGN * current));
}

void Motor_ResetTranslationController(void)
{
    PID_Reset(&motor_translation_pid);
    g_motor_translation_target_speed = 0;
    g_motor_translation_feedback_speed = 0;
    g_motor_translation_feedback_speed_avg = 0;
    g_motor_translation_feedforward_command = 0;
    g_motor_translation_command = 0;
    g_motor_translation_output_usage_permille = 0U;
    g_motor_translation_at_limit = 0U;
    translation_feedback_filter_index = 0U;
    translation_feedback_filter_count = 0U;
}

/* 前进时，两侧 3508 由于抱紧滑轨，必须反向转动。 */
void Chassis_MoveForward(int16_t speed)
{
    Motor_SetTranslationSpeed(speed);
}

/* 后退时仍沿用同一套镜像符号映射。 */
void Chassis_MoveBackward(int16_t speed)
{
    Motor_SetTranslationSpeed((int16_t)(-speed));
}

/* 这里只停止平移用的双 3508，6020 由上层单独管理。 */
void Chassis_Stop(void)
{
    Motor_SetTranslationCurrent(0);
}

/* 对带符号平移目标的便捷封装。 */
void Chassis_Control(int16_t target_speed)
{
    if (target_speed > 0)
    {
        Chassis_MoveForward(target_speed);
    }
    else if (target_speed < 0)
    {
        Chassis_MoveBackward(-target_speed);
    }
    else
    {
        Chassis_Stop();
    }
}

/* 6020 负载电机专用简化接口。 */
void Motor_6020_SetSpeed(int16_t speed)
{
    Motor_SetSpeed(&motor_6020, speed);
}

/* 每个控制周期打包并发送 3508/6020 的 CAN 指令。 */
void Motor_CANSend(void)
{
    CAN_TxHeaderTypeDef pHeader;
    uint8_t pData[8];
    uint32_t pTxMailbox;

    Motor_UpdateTranslationControl();
    Motor_SpeedControl(&motor_6020);

    pHeader.StdId = MOTOR_COMMAND_3508_STDID;
    pHeader.IDE = CAN_ID_STD;
    pHeader.RTR = CAN_RTR_DATA;
    pHeader.DLC = 8;

    pData[0] = (uint8_t)((motor_3508_left.command >> 8) & 0xFF);
    pData[1] = (uint8_t)(motor_3508_left.command & 0xFF);
    pData[2] = (uint8_t)((motor_3508_right.command >> 8) & 0xFF);
    pData[3] = (uint8_t)(motor_3508_right.command & 0xFF);
    pData[4] = 0U;
    pData[5] = 0U;
    pData[6] = 0U;
    pData[7] = 0U;

    HAL_CAN_AddTxMessage(&hcan1, &pHeader, pData, &pTxMailbox);

    pHeader.StdId = MOTOR_COMMAND_6020_STDID;
    pData[0] = (uint8_t)((motor_6020.command >> 8) & 0xFF);
    pData[1] = (uint8_t)(motor_6020.command & 0xFF);
    pData[2] = 0U;
    pData[3] = 0U;
    pData[4] = 0U;
    pData[5] = 0U;
    pData[6] = 0U;
    pData[7] = 0U;

    HAL_CAN_AddTxMessage(&hcan1, &pHeader, pData, &pTxMailbox);
}

/* 解析 CAN 反馈，并把单圈 ECD 展开成多圈角。 */
void Motor_CANReceive(CAN_RxHeaderTypeDef *pHeader, uint8_t *pData)
{
    Motor_TypeDef *motor = NULL;
    int16_t speed;
    int16_t current;
    uint16_t ecd;
    uint8_t index;

    if ((pHeader->IDE != CAN_ID_STD) || (pHeader->RTR != CAN_RTR_DATA))
    {
        return;
    }

    g_motor_last_rx_stdid = pHeader->StdId;
    g_motor_rx_count++;
    for (index = 0U; index < 8U; index++)
    {
        g_motor_last_rx_data[index] = pData[index];
    }

    motor = Motor_GetByFeedbackStdId(pHeader->StdId);

    if (motor == NULL)
    {
        return;
    }

    ecd = (uint16_t)(((uint16_t)pData[0] << 8) | pData[1]);
    speed = (int16_t)(((uint16_t)pData[2] << 8) | pData[3]);
    current = (int16_t)(((uint16_t)pData[4] << 8) | pData[5]);

    if (motor->ecd_valid == 0U)
    {
        motor->last_ecd = ecd;
        motor->total_ecd = 0;
        motor->total_angle_deg_x100 = 0;
        motor->ecd_valid = 1U;
    }
    else
    {
        int32_t delta_ecd = (int32_t)ecd - (int32_t)motor->last_ecd;

        /* 跨过半圈阈值，说明 13 位单圈编码器发生了回绕。 */
        if (delta_ecd > MOTOR_ECD_WRAP_THRESHOLD)
        {
            delta_ecd -= MOTOR_ECD_RESOLUTION;
        }
        else if (delta_ecd < -MOTOR_ECD_WRAP_THRESHOLD)
        {
            delta_ecd += MOTOR_ECD_RESOLUTION;
        }

        /* 将展开后的 ECD 增量累计，得到连续的多圈位置。 */
        motor->total_ecd += delta_ecd;
        motor->total_angle_deg_x100 = (motor->total_ecd * 36000LL) / MOTOR_ECD_RESOLUTION;
        motor->last_ecd = ecd;
    }

    motor->rx_data.id = motor->id;
    motor->rx_data.ecd = ecd;
    motor->rx_data.speed = speed;
    motor->rx_data.real_current = current;
    motor->rx_data.temp = pData[6];
    motor->rx_data.error = pData[7];

    motor->current_speed = speed;
    if (motor == &motor_6020)
    {
        g_motor_6020_feedback_speed_avg = Motor_Filter6020Feedback(speed);
    }
    motor->online = 1U;
    motor->last_rx_tick = HAL_GetTick();

    if (motor->mode == MOTOR_MODE_OFFLINE)
    {
        motor->mode = MOTOR_MODE_SPEED;
    }
}

/* 500ms 内没有收到 CAN 反馈，则认为该电机离线。 */
uint8_t Motor_IsOnline(Motor_TypeDef *motor)
{
    if ((HAL_GetTick() - motor->last_rx_tick) > 500U)
    {
        motor->online = 0U;
        if (motor == &motor_6020)
        {
            g_motor_6020_feedback_speed_avg = 0;
            motor_6020_feedback_filter_index = 0U;
            motor_6020_feedback_filter_count = 0U;
        }
        return 0U;
    }

    return motor->online;
}

/* 读取当前速度，单位 rpm。 */
int16_t Motor_GetSpeed(Motor_TypeDef *motor)
{
    return motor->current_speed;
}

/* 读取当前重建出的多圈角，单位 0.01 度。 */
int64_t Motor_GetMultiTurnAngleDegX100(Motor_TypeDef *motor)
{
    return motor->total_angle_deg_x100;
}
