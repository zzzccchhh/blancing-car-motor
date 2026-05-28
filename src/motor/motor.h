#ifndef __MOTOR_H
#define __MOTOR_H

#include "zf_common_headfile.h"

/* ===================== 宏定义 ===================== */
#define PPR                 13U         // 编码器每转脉冲数
#define ENCODER_MULTIPLIER  2U          // 编码器模式2 双边沿计数 = 2倍频
#define PULSE_PER_REV       (PPR * ENCODER_MULTIPLIER)  // 电机轴每转硬件脉冲数
#define GEAR_RATIO          28.0f       // 减速比
#define CONTROL_PERIOD_MS   10U         // PID控制周期
#define CONTROL_PERIOD_S    0.01f
#define PWM_PERIOD          7199U       // PWM占空比寄存器上限  7199 -> 20khz

#define SPEED_AVG_N          4          // 速度平均次数
#define MAX_VALID_RPM        10000.0f   // 异常值滤波阈值
#define ENABLE_SPEED_AVG     1          // 1:启用速度平均 0:关闭

#define PWM_SLEW_STEP        4000U      // 每10ms最大PWM变化量 缓启动有效
#define TARGET_RPM_SLEW_STEP 30.0f      // 每10ms最大目标转速变化量(RPM) 平滑过渡

/* ===================== 类型定义 ===================== */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float out_min;
    float out_max;
} PID_t;

typedef struct
{
    float buf[SPEED_AVG_N];
    uint8_t index;
    uint8_t count;
    float sum;
} AvgFilter_t;

/* ===================== 全局变量声明 ===================== */
extern volatile float target_rpm;       // 目标输出轴转速
extern volatile float measured_rpm;     // 当前电机实际转速
extern volatile uint16_t pwm_compare;   // 当前PWM比较值
extern volatile uint8_t report_flag;    // 数据上报标志

/* ===================== 函数声明 ===================== */
void Motor_Init(void);
void Motor_SetTargetRPM(float rpm);
float Motor_GetMeasuredRPM(void);

/*
 * Motor_Control_ISR() — 电机控制中断回调，每10ms执行一次
 *
 * 由 TIM3_IRQHandler 调用:
 *
 *   void TIM3_IRQHandler(void)
 *   {
 *       if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
 *       {
 *           TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
 *           Motor_Control_ISR();
 *       }
 *   }
 */
void Motor_Control_ISR(void);

#endif
