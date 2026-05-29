#include "motor.h"
#include "IMU/imu_angle.h"
#include "IMU/imu_timer.h"
#include "balance/balance.h"

/* ===================== 四通道波形发送 =====================
 * 帧格式: 0x03 0xFC d1_lo d1_hi d2_lo d2_hi d3_lo d3_hi d4_lo d4_hi 0xFC 0x03
 * 通道: 1=pitch, 2=pitch_rate, 3=motor1_rpm, 4=motor2_rpm
 */
static void SWD_SendWaveform_Quad(int16_t d1, int16_t d2, int16_t d3, int16_t d4)
{
    uart_write_byte(UART_3, 0x03);
    uart_write_byte(UART_3, 0xFC);
    uart_write_byte(UART_3, (uint8_t)(d1 & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((d1 >> 8) & 0xFF));
    uart_write_byte(UART_3, (uint8_t)(d2 & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((d2 >> 8) & 0xFF));
    uart_write_byte(UART_3, (uint8_t)(d3 & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((d3 >> 8) & 0xFF));
    uart_write_byte(UART_3, (uint8_t)(d4 & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((d4 >> 8) & 0xFF));
    uart_write_byte(UART_3, 0xFC);
    uart_write_byte(UART_3, 0x03);
}

int main(void)
{
    clock_init(SYSTEM_CLOCK_144M);
    debug_init();

    /* 硬件初始化 */
    Motor_Init();
    Motor2_Init();
    imu_angle_init();       // IMU传感器初始化 (含陀螺仪校准)
    imu_angle_reset_zero(); // 将当前姿态设为零点
    imu_timer_init();       // TIM6 10ms 定时中断 → 周期更新角度

    /* 外环控制初始化 (默认未使能, 需手动开启) */
    BalanceControl_Init();
    BalanceControl_Enable(1);  // 调试稳定后再使能

    while (1)
    {
        /* ---- IMU周期更新 ---- */
        if (imu_update_flag)
        {
            imu_update_flag = 0;

            /* 读取pitch和轮速 */
            float pitch = imu_angle_get_pitch();
            float speed_l = Motor_GetMeasuredRPM();
            float speed_r = Motor2_GetMeasuredRPM();

            /* 外环控制: 计算左右轮目标转速 */
            BalanceControl_Update(pitch, speed_l, speed_r);

            /* 将外环输出写入电机速度PID内环 */
            Motor_SetTargetRPM(BalanceControl_GetLeftTargetSpeed());
            Motor2_SetTargetRPM(BalanceControl_GetRightTargetSpeed());
        }

        /* ---- 数据上报 (每10ms) ---- */
        if (report_flag)
        {
            report_flag = 0;
            /* 4通道: pitch(×10), pitch_rate(×10), motor1_rpm, motor2_rpm */
            int16_t ch1 = (int16_t)(imu_angle_get_pitch() * 10.0f);
            int16_t ch2 = (int16_t)(BalanceControl_GetPitchRate() * 10.0f);
            int16_t ch3 = (int16_t)motor1.measured_rpm;
            int16_t ch4 = (int16_t)motor2.measured_rpm;
            SWD_SendWaveform_Quad(ch1, ch2, ch3, ch4);
        }
    }
}
