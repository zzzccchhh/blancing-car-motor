#ifndef __BALANCE_H
#define __BALANCE_H

#include <stdint.h>

/* ===================== 控制周期 ===================== */
#define BALANCE_DT              0.01f   // 控制周期 10ms (与 motor/IMU 一致)
#define BALANCE_DT_INV          100.0f  // 1/dt

/* ===================== 默认PID参数 ===================== */
/* 直立环: pitch误差 → base_speed (RPM) */
#define BALANCE_ANGLE_KP        2.0f    // 直立环比例: pitch误差→转速
#define BALANCE_ANGLE_KI        0.0f    // 直立环积分: 通常为0
#define BALANCE_ANGLE_KD        0.0f    // 直立环微分: pitch_rate→转速

/* 速度环: 轮速误差 → 速度修正量 (RPM)，叠加到base_speed
 * 调试初期先关掉，只用直立环站稳
 */
#define BALANCE_SPEED_KP        0.0f    // 速度环比例 (关掉)
#define BALANCE_SPEED_KI        0.0f    // 速度环积分 (关掉)
#define BALANCE_SPEED_KD        0.0f    // 速度环微分 (关掉)

/* ===================== 限幅参数 ===================== */
#define BALANCE_MAX_SPEED       300.0f  // 最大目标转速 (RPM)
#define BALANCE_MAX_PITCH       30.0f   // 最大倾角阈值 (deg), 超过停机
#define BALANCE_INTEGRAL_LIMIT  100.0f  // 积分限幅
#define BALANCE_DEADZONE        0.5f    // 死区: |pitch|<此值时直立环输出0

/* ===================== pitch_rate滤波 ===================== */
#define BALANCE_DERIV_ALPHA     0.7f    // 一阶低通滤波系数 (越大=滤波越强)

/* ===================== 类型定义 ===================== */
typedef struct
{
    float kp, ki, kd;
    float integral;
    float prev_error;
    float out_min, out_max;
} BalancePID_t;

typedef struct
{
    /* 直立环PID */
    BalancePID_t angle_pid;

    /* 速度环PID */
    BalancePID_t speed_pid;

    /* pitch_rate计算状态 */
    float pitch_prev;           // 上一次pitch值 (deg)
    float pitch_rate;           // 当前pitch_rate原始值 (deg/s)
    float pitch_rate_filt;      // 滤波后的pitch_rate (deg/s)
    float deriv_filter_alpha;   // 微分滤波系数

    /* 控制状态 */
    uint8_t enabled;            // 使能标志
    float pitch_ref;            // 目标pitch (deg), 通常=0
    float base_speed;           // 直立环输出 (RPM)
    float speed_correction;     // 速度环修正 (RPM)
    float turn_cmd;             // 转向差速项 (RPM)
    float left_target;          // 最终左轮目标转速 (RPM)
    float right_target;         // 最终右轮目标转速 (RPM)

    /* 限幅 */
    float max_speed;            // 最大转速 (RPM)
    float max_pitch;            // 最大倾角阈值 (deg), 超过停机
    float recover_pitch;        // 恢复阈值 (deg), pitch回到此值内恢复控制
    float integral_limit;       // 积分限幅
    uint8_t faulted;            // 跌倒保护触发标志
} BalanceCtrl_t;

/* ===================== 全局实例 ===================== */
extern BalanceCtrl_t balance;   // 外环控制实例

/* ===================== API ===================== */

/* 初始化与使能 */
void BalanceControl_Init(void);
void BalanceControl_Enable(uint8_t en);

/* 目标值设置 */
void BalanceControl_SetPitchRef(float pitch_ref);
void BalanceControl_SetTurnCmd(float turn);

/* PID参数设置 */
void BalanceControl_SetAnglePID(float kp, float ki, float kd);
void BalanceControl_SetSpeedPID(float kp, float ki, float kd);
void BalanceControl_SetDerivFilter(float alpha);
void BalanceControl_SetLimits(float max_speed, float max_pitch, float integral_limit);

/* 控制主函数: 每10ms调用一次
 * pitch:    当前俯仰角 (deg), 正=前倾
 * speed_l:  左轮实测转速 (RPM)
 * speed_r:  右轮实测转速 (RPM)
 */
void BalanceControl_Update(float pitch, float speed_l, float speed_r);

/* 状态读取 */
float BalanceControl_GetPitchRate(void);
float BalanceControl_GetLeftTargetSpeed(void);
float BalanceControl_GetRightTargetSpeed(void);
float BalanceControl_GetBalanceOutput(void);

#endif
