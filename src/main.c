#include "motor.h"

/* ===================== 波形发送 ===================== */
static void SWD_SendWaveform_Int16(int16_t data)
{
    uart_write_byte(UART_3, 0x03);
    uart_write_byte(UART_3, 0xFC);
    uart_write_byte(UART_3, (uint8_t)(data & 0xFF));
    uart_write_byte(UART_3, (uint8_t)((data >> 8) & 0xFF));
    uart_write_byte(UART_3, 0xFC);
    uart_write_byte(UART_3, 0x03);
}

int main(void)
{
    clock_init(SYSTEM_CLOCK_144M);
    debug_init();

    Motor_Init();

    while (1)
    {
        if (report_flag)
        {
            report_flag = 0;
            SWD_SendWaveform_Int16((int16_t)measured_rpm);
        }
    }
}
