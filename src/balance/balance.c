#include "balance.h"
#include "motor/motor.h"       // Motor_SetStandby

/* ===================== 全局控制实例 ===================== */
BalanceCtrl_t balance;

/* ===================== PID初始化辅助 ===================== */
static void PID_Init(BalancePID_t *pid, float kp, float ki, float kd,
                      float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_min = out_min;
    pid->out_max = out_max;
}

/* ===================== PID计算 ===================== */
static float PID_Calc(BalancePID_t *pid, float error, float dt)
{
    float p = pid->kp * error;

    /* 积分累加 + 抗饱和 */
    if (pid->ki != 0.0f)
    {
        pid->integral += error * dt;
        float i_limit = pid->out_max / pid->ki;
        if (i_limit < 0.0f) i_limit = -i_limit;
        if (pid->integral > i_limit)  pid->integral = i_limit;
        if (pid->integral < -i_limit) pid->integral = -i_limit;
    }
    float i = pid->ki * pid->integral;

    /* 微分 */
    float d = pid->kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;

    float out = p + i + d;

    /* 输出限幅 */
    if (out > pid->out_max) out = pid->out_max;
    if (out < pid->out_min) out = pid->out_min;

    return out;
}

/* ===================== 清零历史状态 (不清零 IMU) ===================== */
static void State_Reset(void)
{
    balance.pitch_prev = 0.0f;
    balance.pitch_rate = 0.0f;
    balance.pitch_rate_filt = 0.0f;
    balance.angle_pid.integral = 0.0f;
    balance.angle_pid.prev_error = 0.0f;
    balance.speed_pid.integral = 0.0f;
    balance.speed_pid.prev_error = 0.0f;
    balance.base_speed = 0.0f;
    balance.speed_correction = 0.0f;
    balance.left_target = 0.0f;
    balance.right_target = 0.0f;
}

/* ===================== 外环控制初始化 ===================== */
void BalanceControl_Init(void)
{
    PID_Init(&balance.angle_pid,
             BALANCE_ANGLE_KP, BALANCE_ANGLE_KI, BALANCE_ANGLE_KD,
             -BALANCE_MAX_SPEED, BALANCE_MAX_SPEED);

    PID_Init(&balance.speed_pid,
             BALANCE_SPEED_KP, BALANCE_SPEED_KI, BALANCE_SPEED_KD,
             -BALANCE_MAX_SPEED, BALANCE_MAX_SPEED);

    balance.deriv_filter_alpha = BALANCE_DERIV_ALPHA;
    balance.pitch_ref = 0.0f;          // 目标竖直 = 0度
    balance.max_speed = BALANCE_MAX_SPEED;
    balance.max_pitch = BALANCE_MAX_PITCH;
    balance.recover_pitch = BALANCE_MAX_PITCH * 0.5f;  // 恢复阈值 = 最大阈值一半
    balance.integral_limit = BALANCE_INTEGRAL_LIMIT;
    balance.turn_cmd = 0.0f;
    balance.enabled = 0;
    balance.faulted = 0;

    State_Reset();
}

/* ===================== 使能/失能控制 ===================== */
void BalanceControl_Enable(uint8_t en)
{
    balance.enabled = en;
    if (!en)
    {
        State_Reset();     // 关闭时清零，防止下次开启时突变
        balance.left_target = 0.0f;
        balance.right_target = 0.0f;
        balance.faulted = 0;
    }
}

/* ===================== 参数设置接口 ===================== */
void BalanceControl_SetPitchRef(float pitch_ref)
{
    balance.pitch_ref = pitch_ref;
}

void BalanceControl_SetTurnCmd(float turn)
{
    balance.turn_cmd = turn;
}

void BalanceControl_SetAnglePID(float kp, float ki, float kd)
{
    balance.angle_pid.kp = kp;
    balance.angle_pid.ki = ki;
    balance.angle_pid.kd = kd;
    balance.angle_pid.integral = 0.0f;
    balance.angle_pid.prev_error = 0.0f;

    /* 同步更新限幅 */
    balance.angle_pid.out_min = -balance.max_speed;
    balance.angle_pid.out_max =  balance.max_speed;
}

void BalanceControl_SetSpeedPID(float kp, float ki, float kd)
{
    balance.speed_pid.kp = kp;
    balance.speed_pid.ki = ki;
    balance.speed_pid.kd = kd;
    balance.speed_pid.integral = 0.0f;
    balance.speed_pid.prev_error = 0.0f;

    balance.speed_pid.out_min = -balance.max_speed;
    balance.speed_pid.out_max =  balance.max_speed;
}

void BalanceControl_SetDerivFilter(float alpha)
{
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    balance.deriv_filter_alpha = alpha;
}

void BalanceControl_SetLimits(float max_speed, float max_pitch, float integral_limit)
{
    balance.max_speed = max_speed;
    balance.max_pitch = max_pitch;
    balance.integral_limit = integral_limit;

    /* 同步更新PID输出限幅 */
    balance.angle_pid.out_min = -max_speed;
    balance.angle_pid.out_max =  max_speed;
    balance.speed_pid.out_min = -max_speed;
    balance.speed_pid.out_max =  max_speed;
}

/* ===================== 控制主函数 =====================
 * 每10ms由主循环调用一次
 *
 * 控制链路:
 *   1. pitch → 直立环 → base_speed
 *   2. pitch_rate → 直立环微分反馈(已在PID内部)
 *   3. 轮速 → 速度环 → speed_correction
 *   4. turn_cmd → 左右差速
 *   5. left_target  = base_speed - turn_cmd
 *   6. right_target = base_speed + turn_cmd
 */
void BalanceControl_Update(float pitch, float speed_l, float speed_r)
{
    /* ---- 未使能: 输出0 ---- */
    if (!balance.enabled)
    {
        balance.left_target = 0.0f;
        balance.right_target = 0.0f;
        return;
    }

    /* ---- 跌倒保护 ---- */
    if (pitch > balance.max_pitch || pitch < -balance.max_pitch)
    {
        Motor_SetStandby(0);           // STBY=0 硬件停机，不清零 IMU
        State_Reset();                 // 仅清零 PID 状态
        balance.faulted = 1;
        balance.left_target = 0.0f;
        balance.right_target = 0.0f;
        return;
    }

    /* ---- 跌倒恢复: pitch 回到阈值内 → 清积分恢复控制 ---- */
    if (balance.faulted)
    {
        if (pitch > -balance.recover_pitch && pitch < balance.recover_pitch)
        {
            State_Reset();             // 清积分, 防突变
            Motor_SetStandby(1);       // 重新使能电机
            balance.faulted = 0;
        }
        else
        {
            balance.left_target = 0.0f;
            balance.right_target = 0.0f;
            return;
        }
    }

    /* ---- pitch_rate 计算 (离散差分 + 一阶低通) ---- */
    float pitch_delta = pitch - balance.pitch_prev;
    balance.pitch_prev = pitch;

    /* 原始变化率: deg/s */
    float pitch_rate_raw = pitch_delta * BALANCE_DT_INV;

    /* 一阶低通滤波: α * 旧值 + (1-α) * 新值 */
    balance.pitch_rate = pitch_rate_raw;
    balance.pitch_rate_filt = balance.deriv_filter_alpha * balance.pitch_rate_filt
                            + (1.0f - balance.deriv_filter_alpha) * pitch_rate_raw;

    /* pitch_rate 异常限幅: 保护噪声导致控制发散 */
    float rate_limit = 2000.0f;  // deg/s
    if (balance.pitch_rate_filt >  rate_limit) balance.pitch_rate_filt =  rate_limit;
    if (balance.pitch_rate_filt < -rate_limit) balance.pitch_rate_filt = -rate_limit;

    /* ---- 1. 直立环 ----
     * 误差 = pitch_ref - pitch
     * PID 输出 = base_speed (RPM)
     * 其中 Kd 项使用 pitch_rate_filt 作为微分反馈
     * (直立环的PID内部分别使用error和error的微分，
     *  但这里我们手动将微分项替换为 pitch_rate_filt，
     *  因为对误差做差分等价于对 pitch 做差分，符号相反)
     */
    float pitch_error = balance.pitch_ref - pitch;

    /* 死区处理: 接近平衡点时清零，避免低速抖动 */
    if (pitch_error > -BALANCE_DEADZONE && pitch_error < BALANCE_DEADZONE)
    {
        pitch_error = 0.0f;
    }

    /* 直立环: P项 + I项 + D项(pitch_rate) */
    float p_angle = balance.angle_pid.kp * pitch_error;

    /* I项 */
    balance.angle_pid.integral += pitch_error * BALANCE_DT;
    float i_limit = balance.angle_pid.out_max / balance.angle_pid.ki;
    if (i_limit < 0.0f) i_limit = -i_limit;
    if (balance.angle_pid.ki != 0.0f)
    {
        if (balance.angle_pid.integral >  i_limit) balance.angle_pid.integral =  i_limit;
        if (balance.angle_pid.integral < -i_limit) balance.angle_pid.integral = -i_limit;
    }
    float i_angle = balance.angle_pid.ki * balance.angle_pid.integral;

    /* D项: 使用 pitch_rate_filt (deg/s) 作为微分反馈 */
    float d_angle = balance.angle_pid.kd * (-balance.pitch_rate_filt);

    balance.base_speed = p_angle + i_angle + d_angle;

    /* 直立环输出限幅 */
    if (balance.base_speed >  balance.max_speed) balance.base_speed =  balance.max_speed;
    if (balance.base_speed < -balance.max_speed) balance.base_speed = -balance.max_speed;

    /* ---- 2. 速度环 ----
     * 速度误差 = (左轮 + 右轮) / 2 - 0  (目标速度为0, 抑制前冲/后漂)
     * 速度环输出叠加到 base_speed
     */
    float avg_speed = (speed_l + speed_r) * 0.5f;
    float speed_error = avg_speed - 0.0f;   // 目标速度 = 0

    /* 速度环PID */
    float p_speed = balance.speed_pid.kp * speed_error;

    balance.speed_pid.integral += speed_error * BALANCE_DT;
    float si_limit = balance.speed_pid.out_max / balance.speed_pid.ki;
    if (si_limit < 0.0f) si_limit = -si_limit;
    if (balance.speed_pid.ki != 0.0f)
    {
        if (balance.speed_pid.integral >  si_limit) balance.speed_pid.integral =  si_limit;
        if (balance.speed_pid.integral < -si_limit) balance.speed_pid.integral = -si_limit;
    }
    float i_speed = balance.speed_pid.ki * balance.speed_pid.integral;

    float d_speed = balance.speed_pid.kd * (speed_error - balance.speed_pid.prev_error) / BALANCE_DT;
    balance.speed_pid.prev_error = speed_error;

    balance.speed_correction = p_speed + i_speed + d_speed;

    /* 速度环输出限幅 */
    if (balance.speed_correction >  balance.max_speed) balance.speed_correction =  balance.max_speed;
    if (balance.speed_correction < -balance.max_speed) balance.speed_correction = -balance.max_speed;

    /* ---- 3. 合成左右轮目标转速 ---- */
    float cmd = balance.base_speed + balance.speed_correction;

    /* 总输出限幅 */
    if (cmd >  balance.max_speed) cmd =  balance.max_speed;
    if (cmd < -balance.max_speed) cmd = -balance.max_speed;

    balance.left_target  = cmd - balance.turn_cmd;
    balance.right_target = cmd + balance.turn_cmd;

    /* 左右轮分别限幅 */
    if (balance.left_target >  balance.max_speed) balance.left_target =  balance.max_speed;
    if (balance.left_target < -balance.max_speed) balance.left_target = -balance.max_speed;
    if (balance.right_target >  balance.max_speed) balance.right_target =  balance.max_speed;
    if (balance.right_target < -balance.max_speed) balance.right_target = -balance.max_speed;
}

/* ===================== 状态读取接口 ===================== */
float BalanceControl_GetPitchRate(void)
{
    return balance.pitch_rate_filt;
}

float BalanceControl_GetLeftTargetSpeed(void)
{
    return balance.left_target;
}

float BalanceControl_GetRightTargetSpeed(void)
{
    return balance.right_target;
}

float BalanceControl_GetBalanceOutput(void)
{
    return balance.base_speed;
}
