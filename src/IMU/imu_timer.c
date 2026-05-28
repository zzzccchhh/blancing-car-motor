#include "zf_common_headfile.h"
#include "imu_angle.h"
#include "imu_timer.h"

volatile uint8 imu_update_flag = 0;

void imu_timer_init(void)
{
    timer_init(TIM_2, TIMER_MS);
    
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
    
    pit_ms_init(TIM2_PIT, 10);   // TIM2 10ms 周期中断
    interrupt_set_priority(TIM2_IRQn, 0);  
    
    timer_start(TIM_2);

}

void pit_handler (void)
{
    imu_angle_update(0.01f);
    imu_update_flag = 1;                                                            // 周期中断触发 标志位置位
}