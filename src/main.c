#include "motor.h"

/* ===================== 双电机波形发送 =====================
 * 帧格式: 0x03 0xFC m1_lo m1_hi m2_lo m2_hi 0xFC 0x03
 */
static void SWD_SendWaveform_Dual(int16_t m1, int16_t m2)
{
    uart_write_byte(UART_3, 0x03);
    uart_write_byte(UART_3, 0xFC);
    uart_write_byte(UART_3, (uint8_t)(m1 & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((m1 >> 8) & 0xFF));
    uart_write_byte(UART_3, (uint8_t)(m2 & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((m2 >> 8) & 0xFF));
    uart_write_byte(UART_3, 0xFC);
    uart_write_byte(UART_3, 0x03);
}

int main(void)
{
    clock_init(SYSTEM_CLOCK_144M);
    debug_init();

    Motor_Init();
    Motor2_Init();

    while (1)
    {
        if (report_flag)
        {
            report_flag = 0;
            SWD_SendWaveform_Dual((int16_t)motor1.measured_rpm,
                                  (int16_t)motor2.measured_rpm);
        }
    }
}
