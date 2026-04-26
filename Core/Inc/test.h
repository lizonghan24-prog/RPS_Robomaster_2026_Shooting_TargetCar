#ifndef __TEST_H
#define __TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 各子模块的单项自检接口。 */
void Test_PID(void);
void Test_MotorInit(void);
void Test_MotorCommand(void);
void Test_ChassisBasic(void);
void Test_SpeedRamp(void);
void Test_MotorOnlineStatus(void);
void Test_TrackDetection(void);
void Test_Motor6020(void);
void Test_Comprehensive(void);
void Test_FrictionWheelSlip(void);
void Test_FrictionWheelSafeLoad(void);

/* 组合测试入口。 */
void Test_RunAll(void);
void Test_Single(int test_id);

#ifdef __cplusplus
}
#endif

#endif /* __TEST_H */
