#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "pid.h"

/* DJI 电机协议使用的 CAN 收发数据长度。 */
#define MOTOR_RX_BUFF_SIZE  8U
#define MOTOR_TX_BUFF_SIZE  8U

/* 应用层定义的逻辑电机 ID。 */
#define MOTOR_3508_LEFT_ID      1U
#define MOTOR_3508_RIGHT_ID     2U
#define MOTOR_6020_LOAD_ID      5U

#define MOTOR_3508_LEFT_FEEDBACK_STDID   0x201U
#define MOTOR_3508_RIGHT_FEEDBACK_STDID  0x202U
#define MOTOR_6020_FEEDBACK_STDID        0x209U

#define MOTOR_COMMAND_3508_STDID         0x200U
#define MOTOR_COMMAND_6020_STDID         0x2FEU

/* 电机反馈帧解码结果，其中 ecd 本身仍是单圈编码器值。 */
typedef struct {
    uint16_t id;
    uint16_t ecd;
    int16_t speed;
    int16_t real_current;
    uint8_t temp;
    uint8_t error;
} Motor_RxData_TypeDef;

/* 每个电机通道当前采用的输出模式。 */
typedef enum {
    MOTOR_MODE_OFFLINE = 0U,
    MOTOR_MODE_CURRENT = 1U,
    MOTOR_MODE_SPEED = 2U,
} Motor_Mode_TypeDef;

/* 单个电机的运行时状态，包含多圈角重建所需的数据。 */
typedef struct {
    uint16_t id;
    Motor_RxData_TypeDef rx_data;

    int16_t target_speed;
    int16_t current_speed;
    int16_t command;

    /* 这些字段用于把单圈 ECD 反馈展开成多圈角。 */
    uint16_t last_ecd;
    int64_t total_ecd;
    int64_t total_angle_deg_x100;
    uint8_t ecd_valid;

    PID_TypeDef speed_pid;
    Motor_Mode_TypeDef mode;

    uint8_t online;
    uint32_t last_rx_tick;
} Motor_TypeDef;

extern Motor_TypeDef motor_3508_left;
extern Motor_TypeDef motor_3508_right;
extern Motor_TypeDef motor_6020;
extern PID_TypeDef motor_translation_pid;
extern volatile float g_motor_translation_feedforward_gain;
extern volatile int16_t g_motor_translation_feedforward_command;
extern volatile int16_t g_motor_translation_target_speed;
extern volatile int16_t g_motor_translation_feedback_speed;
extern volatile int16_t g_motor_translation_feedback_speed_avg;
extern volatile int16_t g_motor_translation_command;
extern volatile int16_t g_motor_6020_feedback_speed_avg;
extern volatile uint16_t g_motor_translation_output_usage_permille;
extern volatile uint16_t g_motor_translation_output_peak_usage_permille;
extern volatile uint8_t g_motor_translation_at_limit;
extern volatile uint16_t g_motor_6020_output_usage_permille;
extern volatile uint16_t g_motor_6020_output_peak_usage_permille;
extern volatile uint8_t g_motor_6020_at_limit;

extern volatile uint16_t g_motor_last_rx_stdid;
extern volatile uint32_t g_motor_rx_count;
extern volatile uint8_t g_motor_last_rx_data[8];

/* 电机对象和 CAN 通信初始化接口。 */
void Motor_Init(void);
void Motor_InitMotor(Motor_TypeDef *motor, uint16_t id, float kp, float ki, float kd);

/* 单个电机的控制接口。 */
void Motor_SetSpeed(Motor_TypeDef *motor, int16_t speed);
void Motor_SpeedControl(Motor_TypeDef *motor);
void Motor_SetCurrent(Motor_TypeDef *motor, int16_t current);
void Motor_SetTranslationSpeed(int16_t speed);
void Motor_SetTranslationCurrent(int16_t current);
void Motor_ResetTranslationController(void);

/* 针对镜像布置的 3508 摩擦轮双电机的平移控制接口。 */
void Chassis_MoveForward(int16_t speed);
void Chassis_MoveBackward(int16_t speed);
void Chassis_Stop(void);
void Chassis_Control(int16_t target_speed);

/* 6020 负载电机的简化控制接口。 */
void Motor_6020_SetSpeed(int16_t speed);

/* 供应用层与中断层调用的 CAN 收发接口。 */
void Motor_CANSend(void);
void Motor_CANReceive(CAN_RxHeaderTypeDef *pHeader, uint8_t *pData);

/* 反馈读取接口。 */
uint8_t Motor_IsOnline(Motor_TypeDef *motor);
int16_t Motor_GetSpeed(Motor_TypeDef *motor);
/* 返回重建后的多圈角，单位为 0.01 度。 */
int64_t Motor_GetMultiTurnAngleDegX100(Motor_TypeDef *motor);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
