#include "zf_common_headfile.h"
#include "imu_angle.h"
#include "imu_timer.h"

volatile uint8 imu_update_flag = 0;

void imu_timer_init(void)
{
    pit_ms_init(TIM6_PIT, 10);   // TIM6 10ms 周期中断
    interrupt_set_priority(TIM6_IRQn, 0);
}

/* 由 TIM6_IRQHandler 调用 */
void pit_handler(void)
{
    imu_angle_update(0.01f);
    imu_update_flag = 1;
}
