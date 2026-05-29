#include "motor.h"

/* ===================== 电机实例定义 ===================== */
Motor_t motor1 = {
    .last_counter_value = 0,           // 编码器上次计数值，用于计算脉冲增量
    .target_rpm = 0.0f,                 // 目标输出轴转速 (RPM)
    .target_rpm_slew = 0.0f,           // 经斜率限制后的过渡目标转速
    .measured_rpm = 0.0f,              // 当前测量的实际输出轴转速
    .pwm_compare = 0,                  // 当前PWM占空比比较值
    .last_pwm_cmd = 0,                 // 上次PWM命令，用于斜率限制
    .pid = {
        .kp = 10.0f,                   // 比例系数
        .ki = 200.0f,                  // 积分系数
        .kd = 0.5f,                    // 微分系数
        .integral = 0.0f,              // 积分累加器
        .prev_error = 0.0f,            // 上次误差，用于微分计算
        .out_min = -(float)PWM_PERIOD,   // 输出下限，允许反向
        .out_max = (float)PWM_PERIOD   // 输出上限 = 7199
    },
    .speed_filter = {{0}},             // 速度平均滤波器清零
    .encoder = TIM2_ENCOEDER,          // 编码器：TIM2 (A0/A1)
    .pwm = TIM10_PWM_MAP3_CH3_D5,     // PWM：TIM10_CH3 (D5)
    .in1 = E12,
    .in2 = E14,
    .invert_encoder = 0,            // 电机1: 编码器方向不取反
};

Motor_t motor2 = {
    .last_counter_value = 0,           // 编码器上次计数值
    .target_rpm = 0.0f,                 // 目标输出轴转速 (RPM)
    .target_rpm_slew = 0.0f,           // 经斜率限制后的过渡目标转速
    .measured_rpm = 0.0f,              // 当前测量的实际输出轴转速
    .pwm_compare = 0,                  // 当前PWM占空比比较值
    .last_pwm_cmd = 0,                 // 上次PWM命令，用于斜率限制
    .pid = {
        .kp = 10.0f,                   // 比例系数
        .ki = 200.0f,                  // 积分系数
        .kd = 0.5f,                    // 微分系数
        .integral = 0.0f,              // 积分累加器
        .prev_error = 0.0f,            // 上次误差
        .out_min = -(float)PWM_PERIOD,   // 输出下限，允许反向
        .out_max = (float)PWM_PERIOD   // 输出上限 = 7199
    },
    .speed_filter = {{0}},             // 速度平均滤波器清零
    .encoder = TIM4_ENCOEDER,          // 编码器：TIM4 (D12/D13)
    .pwm = TIM10_PWM_MAP3_CH4_D7,     // PWM：TIM10_CH4 (D7)
    .in1 = B2,          // 与电机1方向相反 (对称安装)
    .in2 = B0,
    .invert_encoder = 0,            // 不反转编码器
};

volatile uint8_t report_flag = 0;       // 数据上报标志，ISR中置1

/* ===================== 速度平均滤波 ===================== */
static float AvgFilter_Calc(AvgFilter_t *f, float input)
{
#if ENABLE_SPEED_AVG
    f->sum -= f->buf[f->index];        // 减去最旧的值
    f->buf[f->index] = input;          // 存入新值
    f->sum += input;                   // 累加新值

    f->index++;
    if (f->index >= SPEED_AVG_N) f->index = 0;  // 环形缓冲区

    if (f->count < SPEED_AVG_N) f->count++;      // 未满时递增计数

    return f->sum / f->count;          // 返回平均值
#else
    return input;
#endif
}

/* ===================== PID计算：位置式PID ===================== */
static float PID_Calc(PID_t *pid, float target, float feedback, float dt)
{
    float error = target - feedback;   // 当前误差
    float derivative = (error - pid->prev_error) / dt;  // 误差微分

    float p = pid->kp * error;         // 比例项
    float i = pid->ki * pid->integral; // 积分项
    float d = pid->kd * derivative;    // 微分项

    float out_unsat = p + i + d;
    float out = out_unsat;

    /* 输出限幅 */
    if (out > pid->out_max) out = pid->out_max;
    if (out < pid->out_min) out = pid->out_min;

    /* 抗积分饱和：输出饱和且误差同向时停止积分 */
    if (!((out >= pid->out_max && error > 0.0f) ||
        (out <= pid->out_min && error < 0.0f)))
    {
        pid->integral += error * dt;

        /* 积分限幅 */
        if (pid->ki > 0.0f)
        {
            float integral_limit = pid->out_max / pid->ki;
            if (pid->integral > integral_limit)  pid->integral = integral_limit;
            if (pid->integral < -integral_limit) pid->integral = -integral_limit;
        }
    }

    pid->prev_error = error;
    return out;
}

/* ===================== 单电机控制 (双向) =====================
 * 根据 target_rpm 正负自动切换方向:
 *   target_rpm > 0 → IN1=1, IN2=0 (正转)
 *   target_rpm < 0 → IN1=0, IN2=1 (反转)
 *   pwm_cmd 取绝对值写入硬件
 */
static void Motor_ControlSingle(Motor_t *m)
{
    /* 编码器测速：读取当前计数，计算增量 */
    int16_t current_count = encoder_get_count(m->encoder);
    int16_t delta = current_count - m->last_counter_value;
    m->last_counter_value = current_count;

    /* 编码器方向对齐: 左右电机对称安装，需要取反其中一个 */
    if (m->invert_encoder) delta = -delta;

    /* 转速计算：delta * 6000 / PULSE_PER_REV = 电机轴RPM，再除以减速比得到输出轴RPM */
    float motor_rpm = (float)delta * 6000.0f / (float)PULSE_PER_REV;
    float raw_output_rpm = motor_rpm / GEAR_RATIO;

    /* 异常值滤波：超过阈值时保持上次值 */
    if (raw_output_rpm > MAX_VALID_RPM || raw_output_rpm < -MAX_VALID_RPM)
    {
        raw_output_rpm = m->measured_rpm;
    }

    /* 滑动平均滤波 */
    m->measured_rpm = AvgFilter_Calc(&m->speed_filter, raw_output_rpm);

    /* 目标转速斜率控制：每周期最多变化 TARGET_RPM_SLEW_STEP */
    if (m->target_rpm_slew < m->target_rpm)
    {
        if (m->target_rpm - m->target_rpm_slew > TARGET_RPM_SLEW_STEP)
            m->target_rpm_slew += TARGET_RPM_SLEW_STEP;
        else
            m->target_rpm_slew = m->target_rpm;
    }
    else if (m->target_rpm_slew > m->target_rpm)
    {
        if (m->target_rpm_slew - m->target_rpm > TARGET_RPM_SLEW_STEP)
            m->target_rpm_slew -= TARGET_RPM_SLEW_STEP;
        else
            m->target_rpm_slew = m->target_rpm;
    }

    /* PID计算 (允许负输出 = 反转) */
    float pwm_out = PID_Calc(&m->pid, m->target_rpm_slew, m->measured_rpm, CONTROL_PERIOD_S);

    /* 输出限幅到 [-PWM_PERIOD, PWM_PERIOD] */
    if (pwm_out > (float)PWM_PERIOD) pwm_out = (float)PWM_PERIOD;
    if (pwm_out < -(float)PWM_PERIOD) pwm_out = -(float)PWM_PERIOD;

    /* PWM斜率控制：有符号比较 */
    int32_t pwm_cmd = (int32_t)pwm_out;
    if (pwm_cmd > m->last_pwm_cmd)
    {
        if ((pwm_cmd - m->last_pwm_cmd) > (int32_t)PWM_SLEW_STEP)
            pwm_cmd = m->last_pwm_cmd + (int32_t)PWM_SLEW_STEP;
    }
    else
    {
        if ((m->last_pwm_cmd - pwm_cmd) > (int32_t)PWM_SLEW_STEP)
            pwm_cmd = m->last_pwm_cmd - (int32_t)PWM_SLEW_STEP;
    }

    m->last_pwm_cmd = (int16_t)pwm_cmd;  // 存储有符号值, 供下周期斜率比较

    /* 方向控制 + 取绝对值写PWM */
    if (pwm_cmd >= 0)
    {
        gpio_set_level(m->in1, GPIO_HIGH);   // 正转
        gpio_set_level(m->in2, GPIO_LOW);
    }
    else
    {
        gpio_set_level(m->in1, GPIO_LOW);    // 反转
        gpio_set_level(m->in2, GPIO_HIGH);
        pwm_cmd = -pwm_cmd;                  // 取绝对值写入PWM
    }

    m->pwm_compare = (int16_t)pwm_cmd;       // 正值: 仅记录绝对值
    pwm_set_duty(m->pwm, (uint16_t)pwm_cmd * 10000 / PWM_PERIOD);
}

/* ===================== 电机1 GPIO初始化 ===================== */
static void Motor_GPIO_Init(void)
{
    gpio_init(E12, GPO, GPIO_HIGH, GPO_PUSH_PULL);   // Ain1 = HIGH
    gpio_init(E14, GPO, GPIO_LOW, GPO_PUSH_PULL);    // Ain2 = LOW (正转)
    gpio_init(E10, GPO, GPIO_HIGH, GPO_PUSH_PULL);   // STBY = HIGH (使能)
}

/* ===================== 电机2 GPIO初始化 ===================== */
static void Motor2_GPIO_Init(void)
{
    gpio_init(B2, GPO, GPIO_HIGH, GPO_PUSH_PULL);    // in2 (原BIN1) = HIGH, pwm_cmd>0时输出
    gpio_init(B0, GPO, GPIO_LOW, GPO_PUSH_PULL);     // in1 (原BIN2) = LOW, pwm_cmd>0时输出
}

/* ===================== TIM2 正交编码器初始化 (电机1) ===================== */
static void TIM2_Encoder_Init(void)
{
    encoder_quad_init(TIM2_ENCOEDER,
                    TIM2_ENCOEDER_MAP0_CH1_A0,    // CH1 = A0
                    TIM2_ENCOEDER_MAP0_CH2_A1);   // CH2 = A1
    encoder_clear_count(TIM2_ENCOEDER);
}

/* ===================== TIM4 正交编码器初始化 (电机2) ===================== */
static void TIM4_Encoder_Init(void)
{
    encoder_quad_init(TIM4_ENCOEDER,
                    TIM4_ENCOEDER_MAP1_CH1_D12,   // CH1 = D12
                    TIM4_ENCOEDER_MAP1_CH2_D13);  // CH2 = D13
    encoder_clear_count(TIM4_ENCOEDER);
}

/* ===================== TIM10 CH3 PWM初始化 (电机1) ===================== */
static void TIM10_PWM_Init(void)
{
    pwm_init(TIM10_PWM_MAP3_CH3_D5, 20000, 0);  // D5, 20kHz, 0% 占空比
}

/* ===================== TIM10 CH4 PWM初始化 (电机2) ===================== */
static void TIM10_CH4_PWM_Init(void)
{
    pwm_init(TIM10_PWM_MAP3_CH4_D7, 20000, 0);  // D7, 20kHz, 0% 占空比
}

/* ===================== TIM7 定时器初始化 10ms ===================== */
static void TIM7_Init(void)
{
    pit_ms_init(TIM7_PIT, 10);
}

/* ===================== 滤波器清零 ===================== */
static void Filter_Reset(AvgFilter_t *f)
{
    f->index = 0;
    f->count = 0;
    f->sum = 0.0f;
    for (int i = 0; i < SPEED_AVG_N; i++)
    {
        f->buf[i] = 0.0f;
    }
}

/* ===================== 电机1初始化 ===================== */
void Motor_Init(void)
{
    Motor_GPIO_Init();                 // 配置Ain1/Ain2/STBY引脚
    TIM2_Encoder_Init();               // 配置TIM2正交编码器
    TIM10_PWM_Init();                  // 配置TIM10 CH3 PWM
    TIM7_Init();                       // 配置TIM7 10ms定时中断

    motor1.last_counter_value = 0;
    motor1.last_pwm_cmd = 0;
    motor1.pwm_compare = 0;
    Filter_Reset(&motor1.speed_filter);
    pwm_set_duty(TIM10_PWM_MAP3_CH3_D5, 0);  // 初始占空比0
}

/* ===================== 电机2初始化 ===================== */
void Motor2_Init(void)
{
    Motor2_GPIO_Init();                // 配置BIN1/BIN2引脚
    TIM4_Encoder_Init();               // 配置TIM4正交编码器
    TIM10_CH4_PWM_Init();              // 配置TIM10 CH4 PWM

    motor2.last_counter_value = 0;
    motor2.last_pwm_cmd = 0;
    motor2.pwm_compare = 0;
    Filter_Reset(&motor2.speed_filter);
    pwm_set_duty(TIM10_PWM_MAP3_CH4_D7, 0);  // 初始占空比0
}

/* ===================== 电机1目标转速设置 ===================== */
void Motor_SetTargetRPM(float rpm)
{
    motor1.target_rpm = rpm;
}

/* ===================== 电机2目标转速设置 ===================== */
void Motor2_SetTargetRPM(float rpm)
{
    motor2.target_rpm = rpm;
}

/* ===================== 电机1当前转速获取 ===================== */
float Motor_GetMeasuredRPM(void)
{
    return motor1.measured_rpm;
}

/* ===================== 电机2当前转速获取 ===================== */
float Motor2_GetMeasuredRPM(void)
{
    return motor2.measured_rpm;
}

/* ===================== STBY控制 (0=停机, 1=使能) ===================== */
void Motor_SetStandby(uint8_t en)
{
    if (en)
        gpio_set_level(E10, GPIO_HIGH);   // 使能电机驱动
    else
        gpio_set_level(E10, GPIO_LOW);    // 停机 (所有电机停止)
}

/* ===================== 电机控制中断回调 =====================
 * 由 TIM7_IRQHandler 每10ms调用一次
 * 同时控制电机1和电机2
 */
void Motor_Control_ISR(void)
{
    Motor_ControlSingle(&motor1);
    Motor_ControlSingle(&motor2);
    report_flag = 1;                   // 通知主循环发送数据
}
