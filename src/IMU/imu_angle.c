#include "imu_angle.h"
#include "zf_common_headfile.h"
#include "zf_device_imu660ra.h"
#include <math.h>

#define IMU_COMP_ALPHA      (0.98f)
#define RAD_TO_DEG          (57.295779513f)

static float imu_roll  = 0.0f;
static float imu_pitch = 0.0f;

static float roll_offset  = 0.0f;
static float pitch_offset = 0.0f;

static float gyro_x_bias = 0.0f;
static float gyro_y_bias = 0.0f;
static float gyro_z_bias = 0.0f;

static void imu_get_phy(float *ax, float *ay, float *az,
                        float *gx, float *gy, float *gz)
{
    imu660ra_get_acc();
    imu660ra_get_gyro();

    *ax = imu660ra_acc_transition(imu660ra_acc_x);
    *ay = imu660ra_acc_transition(imu660ra_acc_y);
    *az = imu660ra_acc_transition(imu660ra_acc_z);

    *gx = imu660ra_gyro_transition(imu660ra_gyro_x);
    *gy = imu660ra_gyro_transition(imu660ra_gyro_y);
    *gz = imu660ra_gyro_transition(imu660ra_gyro_z);
}

static void imu_calibrate(uint16 sample_num)
{
    int32 sum_gx = 0;
    int32 sum_gy = 0;
    int32 sum_gz = 0;

    for (uint16 i = 0; i < sample_num; i++)
    {
        imu660ra_get_gyro();
        sum_gx += imu660ra_gyro_x;
        sum_gy += imu660ra_gyro_y;
        sum_gz += imu660ra_gyro_z;
        system_delay_ms(2);
    }

    gyro_x_bias = (float)sum_gx / sample_num;
    gyro_y_bias = (float)sum_gy / sample_num;
    gyro_z_bias = (float)sum_gz / sample_num;
}

void imu_angle_init(void)
{
    uint16 init_retry = 0;
    while (imu660ra_init() != 0)
    {
        system_delay_ms(10);
        if (++init_retry > 200) break;
    }

    imu_calibrate(200);

    {
        float ax, ay, az, gx, gy, gz;
        float axt, ayt, azt;
        uint16 samples = 50;

        ax = ay = az = 0;
        for (uint16 i = 0; i < samples; i++)
        {
            imu_get_phy(&axt, &ayt, &azt, &gx, &gy, &gz);
            ax += axt; ay += ayt; az += azt;
            system_delay_ms(2);
        }
        ax /= samples; ay /= samples; az /= samples;

        imu_roll  = atan2f(ay, az) * RAD_TO_DEG;
        imu_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    }
}

void imu_angle_reset_zero(void)
{
    roll_offset  = imu_roll;
    pitch_offset = imu_pitch;
}

void imu_angle_update(float dt_s)
{
    float ax, ay, az, gx, gy, gz;
    float roll_acc, pitch_acc;
    float gx_corr, gy_corr;

    imu_get_phy(&ax, &ay, &az, &gx, &gy, &gz);

    gx_corr = gx - gyro_x_bias;
    gy_corr = gy - gyro_y_bias;
    (void)gz;
    (void)gyro_z_bias;

    roll_acc  = atan2f(ay, az) * RAD_TO_DEG;
    pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    imu_roll  = IMU_COMP_ALPHA * (imu_roll  + gx_corr * dt_s) + (1.0f - IMU_COMP_ALPHA) * roll_acc;
    imu_pitch = IMU_COMP_ALPHA * (imu_pitch + gy_corr * dt_s) + (1.0f - IMU_COMP_ALPHA) * pitch_acc;
}

float imu_angle_get_roll(void)
{
    return imu_roll - roll_offset;
}

float imu_angle_get_pitch(void)
{
    return imu_pitch - pitch_offset;
}
