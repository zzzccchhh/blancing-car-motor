#ifndef __IMU_ANGLE_H
#define __IMU_ANGLE_H

#include "zf_common_typedef.h"

void imu_angle_init(void);
void imu_angle_update(float dt_s);
void imu_angle_reset_zero(void);

float imu_angle_get_roll(void);
float imu_angle_get_pitch(void);

#endif