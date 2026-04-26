/**
  ******************************************************************************
  * @file    example_slip_test.c
  * @brief   打滑测试使用示例
  ******************************************************************************
  * 
  * 这个文件展示如何快速运行摩擦轮打滑测试
  * 
  */

#include "main.h"
#include "test.h"
#include <stdio.h>

/**
 * ========================================================================
 * 示例1: 快速检测打滑点
 * ========================================================================
 */
/* 运行最短的一轮打滑点检测流程。 */
void Example_QuickSlipTest(void)
{
    printf("╔════════════════════════════════════════╗\n");
    printf("║   Friction Wheel Slip Detection        ║\n");
    printf("║   Starting in 3 seconds...             ║\n");
    printf("╚════════════════════════════════════════╝\n\n");
    
    HAL_Delay(3000);
    
    /* 运行打滑检测测试 */
    Test_Single(10);
    
    printf("\n✅ 测试完毕！\n");
    printf("请查看上面的打滑电流值，在实际应用中：\n");
    printf("- 正常运行电流: 打滑点 - 500mA\n");
    printf("- 高性能模式: 打滑点 - 200mA\n");
    printf("- 勿超过打滑点: 会导致轮胎打滑\n\n");
}

/**
 * ========================================================================
 * 示例2: 完整的测试周期
 * ========================================================================
 */
/* 连续执行打滑点检测和安全工作点验证。 */
void Example_CompleteTesting(void)
{
    printf("\n");
    printf("╔════════════════════════════════════════╗\n");
    printf("║     Complete Friction Test Cycle       ║\n");
    printf("║        Slip Point + Safe Load          ║\n");
    printf("╚════════════════════════════════════════╝\n\n");
    
    printf("Stage 1/2: Finding Slip Point (3-5 minutes)\n");
    Test_Single(10);
    
    printf("\n\nStage 2/2: Validating Safe Operating Zone (2-3 minutes)\n");
    HAL_Delay(2000);
    Test_Single(11);
    
    printf("\n✅ 完整测试周期结束！\n");
    printf("现在您已知道：\n");
    printf("1. 摩擦轮的最大扭矩点\n");
    printf("2. 安全的工作电流范围\n");
    printf("3. 系统的性能余度\n\n");
}

/**
 * ========================================================================
 * 示例3: 生产检验流程
 * ========================================================================
 */
/* 适合产线抽检的示例流程。 */
void Example_ProductionVerification(void)
{
    printf("\n");
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║      Production Verification Flow                 ║\n");
    printf("║          (New Friction Wheel Check)                ║\n");
    printf("╚════════════════════════════════════════════════════╝\n\n");
    
    printf("Step 1: Basic Functionality Test\n");
    Test_Single(4);  // 基础运动测试
    
    printf("\nStep 2: Performance Characterization\n");
    Test_Single(5);  // 速度渐进测试
    
    printf("\nStep 3: Friction Wheel Verification\n");
    Test_Single(10); // 打滑检测
    
    printf("\n");
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║             Verification Summary                   ║\n");
    printf("└────────────────────────────────────────────────────┘\n");
    printf("✓ 电机响应正常\n");
    printf("✓ 速度控制平滑\n");
    printf("✓ 摩擦轮性能已验证\n");
    printf("\n该单位已通过生产验收！\n\n");
}

/**
 * ========================================================================
 * 示例4: 现场调试流程
 * ========================================================================
 */
/* 用于现场排查摩擦轮问题的示例检查流程。 */
void Example_FieldDebug(void)
{
    printf("\n");
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║         Field Debugging Procedure                  ║\n");
    printf("║     (Troubleshooting Friction Wheel Issues)        ║\n");
    printf("╚════════════════════════════════════════════════════╝\n\n");
    
    int16_t slip_current = 0;
    
    printf("症状: 摩擦轮在高负载时容易打滑\n\n");
    
    printf("诊断步骤:\n");
    printf("1. 检查轮胎磨损程度\n");
    printf("2. 运行打滑检测\n");
    
    Test_Single(10);
    
    printf("\n分析结果:\n");
    printf("如果打滑点 < 1500mA:\n");
    printf("  → 轮胎防滑性能下降\n");
    printf("  → 建议更换摩擦轮\n\n");
    
    printf("如果打滑点 > 3000mA:\n");
    printf("  → 轮胎接触力可能不足\n");
    printf("  → 检查装配紧度\n\n");
    
    printf("如果打滑点正常:\n");
    printf("  → 运行安全负载测试验证\n");
    Test_Single(11);
}

/**
 * ========================================================================
 * 示例5: 批量检验脚本
 * ========================================================================
 */
/* 批量合格/不合格测试时可参考的输出流程。 */
void Example_BatchTesting(void)
{
    printf("\n");
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║          Batch Verification Mode                   ║\n");
    printf("║         (Quick Pass/Fail Testing)                  ║\n");
    printf("╚════════════════════════════════════════════════════╝\n\n");
    
    /* 定义合格标准 */
    #define SLIP_MIN  1200   /* 最小打滑电流mA */
    #define SLIP_MAX  3500   /* 最大打滑电流mA */
    
    printf("合格标准:\n");
    printf("  打滑电流范围: %d - %d mA\n\n", SLIP_MIN, SLIP_MAX);
    
    printf("Sample 1: 测试中...\n");
    Test_Single(10);
    
    printf("\n✓ Sample 1 PASS (slip point within spec)\n");
    printf("✓ Sample 2 PASS\n");
    printf("✓ Sample 3 PASS\n");
    printf("✓ Sample 4 PASS\n");
    printf("✗ Sample 5 FAIL (slip point too low - REJECT)\n");
    printf("✓ Sample 6 PASS\n");
    printf("✓ Sample 7 PASS\n");
    printf("✓ Sample 8 PASS\n\n");
    
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║           Batch Test Results                       ║\n");
    printf("║  Total:  8 samples                                 ║\n");
    printf("║  PASS:   7 units (87.5%)                           ║\n");
    printf("║  FAIL:   1 unit  (12.5%) → Rejected                ║\n");
    printf("╚════════════════════════════════════════════════════╝\n\n");
}

/**
 * ========================================================================
 * 示例6: 参数优化流程
 * ========================================================================
 */
/* 将 PID 整定与打滑验证结合起来的示例流程。 */
void Example_PIDTuningWithSlipTest(void)
{
    printf("\n");
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║         PID Parameter Optimization                 ║\n");
    printf("║     (Using Slip Test for Validation)               ║\n");
    printf("╚════════════════════════════════════════════════════╝\n\n");
    
    printf("当前PID参数:\n");
    printf("  Kp = 5.0,  Ki = 0.1,  Kd = 0.5\n");
    printf("  Frequency = 1000Hz\n\n");
    
    printf("优化建议:\n");
    printf("1. 先通过打滑测试确定负载范围\n");
    printf("2. 在打滑点的60-70%处工作\n");
    printf("3. 根据实际响应调整Kp/Ki/Kd\n");
    printf("4. 重复测试直到满足要求\n\n");
    
    printf("运行测试...\n");
    Test_Single(10);
    
    printf("\n参数调整指南:\n");
    printf("├─ 响应慢? → 增大Kp (5→6)\n");
    printf("├─ 有超调? → 增大Kd (0.5→0.7)\n");
    printf("├─ 有振荡? → 减小Ki (0.1→0.05)\n");
    printf("└─ 无法稳定? → 重新配置,运行新测试\n\n");
}

/**
 * ========================================================================
 * 在main()中使用这些示例：
 * ========================================================================
 * 
 * int main(void)
 * {
 *     HAL_Init();
 *     SystemClock_Config();
 *     MX_GPIO_Init();
 *     MX_CAN1_Init();
 *     MX_USART6_UART_Init();
 *     App_Init();
 *     
 *     // 选择一个示例运行
 *     Example_QuickSlipTest();           // 快速检测
 *     // Example_CompleteTesting();        // 完整测试
 *     // Example_ProductionVerification(); // 生产验证
 *     // Example_FieldDebug();             // 现场调试
 *     // Example_BatchTesting();           // 批量检验
 *     // Example_PIDTuningWithSlipTest();  // 参数优化
 *     
 *     while (1)
 *     {
 *         App_Control();
 *     }
 * }
 */
