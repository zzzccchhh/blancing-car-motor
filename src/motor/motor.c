#include "motor.h"

/* ===================== 全局变量定义 ===================== */
volatile int16_t last_counter_value = 0;
volatile float target_rpm = 300.0f;         // 目标输出轴转速
volatile float target_rpm_slew = 50.0f;    // 斜率控制过渡目标转速
volatile float measured_rpm = 0.0f;        // 当前电机实际转速
volatile uint16_t pwm_compare = 0;
volatile uint8_t report_flag = 0;

/* ===================== PID & 滤波器实例 ===================== */
AvgFilter_t speed_filter = {0};

PID_t motor_pid = {
    .kp = 10.0f,
    .ki = 200.0f,
    .kd = 0.5f,
    .integral = 0.0f,
    .prev_error = 0.0f,
    .out_min = 0.0f,
    .out_max = (float)PWM_PERIOD
};

/* ===================== GPIO初始化 ===================== */
static void Motor_GPIO_Init(void)
{
    gpio_init(E12, GPO, GPIO_HIGH, GPO_PUSH_PULL);   // Ain1
    gpio_init(E14, GPO, GPIO_LOW, GPO_PUSH_PULL);     // Ain2 (正转)
    gpio_init(E10, GPO, GPIO_HIGH, GPO_PUSH_PULL);    // STBY
}

/* ===================== TIM2 正交编码器初始化 ===================== */
static void TIM2_Encoder_Init(void)
{
    encoder_quad_init(TIM2_ENCOEDER,
                    TIM2_ENCOEDER_MAP0_CH1_A0,
                    TIM2_ENCOEDER_MAP0_CH2_A1);
    encoder_clear_count(TIM2_ENCOEDER);
}

/* ===================== TIM10 PWM初始化 ===================== */
static void TIM10_PWM_Init(void)
{
    pwm_init(TIM10_PWM_MAP0_CH3_C3, 20000, 0);  // PC3, 20kHz, 0% 占空比
}

/* ===================== TIM3 定时器初始化 10ms ===================== */
static void TIM3_Init(void)
{
    pit_ms_init(TIM3_PIT, 10);
}

/* ===================== 速度平均滤波 ===================== */
static float AvgFilter_Calc(AvgFilter_t *f, float input)
{
#if ENABLE_SPEED_AVG
    f->sum -= f->buf[f->index];
    f->buf[f->index] = input;
    f->sum += input;

    f->index++;
    if (f->index >= SPEED_AVG_N) f->index = 0;

    if (f->count < SPEED_AVG_N) f->count++;

    return f->sum / f->count;
#else
    return input;
#endif
}

/* ===================== PID计算：位置式PID ===================== */
static float PID_Calc(PID_t *pid, float target, float feedback, float dt)
{
    float error = target - feedback;
    float derivative = (error - pid->prev_error) / dt;

    float p = pid->kp * error;
    float i = pid->ki * pid->integral;
    float d = pid->kd * derivative;

    float out_unsat = p + i + d;
    float out = out_unsat;

    if (out > pid->out_max) out = pid->out_max;
    if (out < pid->out_min) out = pid->out_min;

    if (!((out >= pid->out_max && error > 0.0f) ||
        (out <= pid->out_min && error < 0.0f)))
    {
        pid->integral += error * dt;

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

/* ===================== 电机总初始化 ===================== */
void Motor_Init(void)
{
    Motor_GPIO_Init();
    TIM2_Encoder_Init();
    TIM10_PWM_Init();
    TIM3_Init();

    last_counter_value = 0;

    speed_filter.index = 0;
    speed_filter.count = 0;
    speed_filter.sum = 0.0f;
    for (int i = 0; i < SPEED_AVG_N; i++)
    {
        speed_filter.buf[i] = 0.0f;
    }

    pwm_compare = 0;
    pwm_set_duty(TIM10_PWM_MAP0_CH3_C3, 0);
}

/* ===================== 目标转速设置 ===================== */
void Motor_SetTargetRPM(float rpm)
{
    target_rpm = rpm;
}

/* ===================== 当前转速获取 ===================== */
float Motor_GetMeasuredRPM(void)
{
    return measured_rpm;
}

/* ===================== 电机控制中断回调 =====================
 * 由 TIM3_IRQHandler 每10ms调用一次
 * 调用方式详见 motor.h
 */
void Motor_Control_ISR(void)
{
    static uint16_t last_pwm_cmd = 0;

    int16_t current_count = encoder_get_count(TIM2_ENCOEDER);
    int16_t delta = current_count - last_counter_value;
    last_counter_value = current_count;

    float motor_rpm = (float)delta * 6000.0f / (float)PULSE_PER_REV;
    float raw_output_rpm = motor_rpm / GEAR_RATIO;

    if (raw_output_rpm > MAX_VALID_RPM || raw_output_rpm < -MAX_VALID_RPM)
    {
        raw_output_rpm = measured_rpm;
    }

    measured_rpm = AvgFilter_Calc(&speed_filter, raw_output_rpm);

    /* 目标转速斜率控制：平滑过渡到新目标 */
    if (target_rpm_slew < target_rpm)
    {
        if (target_rpm - target_rpm_slew > TARGET_RPM_SLEW_STEP)
            target_rpm_slew += TARGET_RPM_SLEW_STEP;
        else
            target_rpm_slew = target_rpm;
    }
    else if (target_rpm_slew > target_rpm)
    {
        if (target_rpm_slew - target_rpm > TARGET_RPM_SLEW_STEP)
            target_rpm_slew -= TARGET_RPM_SLEW_STEP;
        else
            target_rpm_slew = target_rpm;
    }

    /* PID计算 */
    float pwm_out = PID_Calc(&motor_pid, target_rpm_slew, measured_rpm, CONTROL_PERIOD_S);

    if (pwm_out < 0.0f) pwm_out = 0.0f;
    if (pwm_out > (float)PWM_PERIOD) pwm_out = (float)PWM_PERIOD;

    /* PWM斜率控制：每10ms最大变化PWM_SLEW_STEP 缓启动减冲击 */
    uint16_t pwm_cmd = (uint16_t)pwm_out;
    if (pwm_cmd > last_pwm_cmd)
    {
        if ((uint32_t)(pwm_cmd - last_pwm_cmd) > PWM_SLEW_STEP)
            pwm_cmd = last_pwm_cmd + PWM_SLEW_STEP;
    }
    else
    {
        if ((uint32_t)(last_pwm_cmd - pwm_cmd) > PWM_SLEW_STEP)
            pwm_cmd = last_pwm_cmd - PWM_SLEW_STEP;
    }

    last_pwm_cmd = pwm_cmd;
    pwm_compare = pwm_cmd;
    pwm_set_duty(TIM10_PWM_MAP0_CH3_C3, pwm_compare * 10000 / PWM_PERIOD);

    report_flag = 1;
}
