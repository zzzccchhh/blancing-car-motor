#ifndef __IMU_TIMER_H
#define __IMU_TIMER_H

#include "zf_common_typedef.h"

extern volatile uint8 imu_update_flag;

void imu_timer_init(void);

#endif