#include "gyro.h"
#include "math.h"

// IMU660RA 默认量程（参见 zf_device_imu660ra.h）：
//   陀螺仪 ±2000 dps -> 16.4 LSB/(°/s)
//   加速度 ±8g       -> 4096.0 LSB/g
#define IMU_GYRO_SENSITIVITY    (16.4f)
#define IMU_ACC_SENSITIVITY     (4096.0f)
#define IMU_GYRO_Z_DEADZONE_DPS (0.35f)     // 静止零漂死区（°/s）
#define IMU_DELTA_T             (0.005f)    // 5ms 固定积分步长（200Hz，由 CPU1 5ms 定时中断驱动）

#define new_weight              (0.35f)
#define old_weight              (0.65f)

#ifndef PI
#define PI                      (3.14159265358979f)
#endif

extern int16 imu660ra_gyro_x, imu660ra_gyro_y, imu660ra_gyro_z;
extern int16 imu660ra_acc_x,  imu660ra_acc_y,  imu660ra_acc_z;

float X_Zero = 0.7f;
float Y_Zero = 2.6f;

double Attitude_Angel_X = 0.0;

float values[6] = {0};
float GyroOffset_Xgyro = 0.0f;
float GyroOffset_Ygyro = 0.0f;
float GyroOffset_Zgyro = 0.0f;
float GyroOffset_Xacc  = 0.0f;
float GyroOffset_Yacc  = 0.0f;
float GyroOffset_Zacc  = 0.0f;

float yaw = 0.0f, pitch = 0.0f, roll = 0.0f;
float yaw1 = 0.0f;              // 连续无跳变积分偏航角（单位：°）
float gyro_z_dps = 0.0f;        // Z轴角速度（单位：°/s）
float yaw1_obstacle = 0.0f;
uint8 gyro_is_active = 0;

int ring = 0;
float yaw_last = 0.0f;

static float I_ex = 0.0f, I_ey = 0.0f, I_ez = 0.0f;
static float Q_info_q0 = 1.0f, Q_info_q1 = 0.0f, Q_info_q2 = 0.0f, Q_info_q3 = 0.0f;
static float param_Kp = 2.0f;   // 加速度计修正比例增益（Mahony标准量级）
static float param_Ki = 0.005f; // 加速度计修正积分增益

float My_sqrt(float number)
{
    if(number <= 0.0f) return 0.0f;
    return sqrtf(number);
}

float InvSqrt(float x)
{
    if(x <= 1e-12f) return 0.0f;
    return 1.0f / sqrtf(x);
}

void gyroOffsetInit(void)
{
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    const uint16_t samples = 200;

    for(uint16_t i = 0; i < samples; ++i)
    {
        imu660ra_get_gyro();
        imu660ra_get_acc();
        sum_gx += (float)imu660ra_gyro_x;
        sum_gy += (float)imu660ra_gyro_y;
        sum_gz += (float)imu660ra_gyro_z;
        system_delay_ms(2);
    }

    GyroOffset_Xgyro = sum_gx / (float)samples;
    GyroOffset_Ygyro = sum_gy / (float)samples;
    GyroOffset_Zgyro = sum_gz / (float)samples;

    // 复位姿态与积分偏航状态
    Q_info_q0 = 1.0f;
    Q_info_q1 = 0.0f;
    Q_info_q2 = 0.0f;
    Q_info_q3 = 0.0f;
    I_ex = I_ey = I_ez = 0.0f;
    yaw = pitch = roll = 0.0f;
    yaw1 = 0.0f;
    yaw_last = 0.0f;
    gyro_z_dps = 0.0f;
    ring = 0;
    gyro_is_active = 0;
}

void IMU_getValues(void)
{
    static float lastaccel[3] = {0.0f, 0.0f, 1.0f};
    const float deg2rad = PI / 180.0f;

    imu660ra_get_gyro();
    imu660ra_get_acc();

    // 加速度计转换为 g 并做一阶低通
    values[0] = ((float)imu660ra_acc_x / IMU_ACC_SENSITIVITY) * new_weight + lastaccel[0] * old_weight;
    values[1] = ((float)imu660ra_acc_y / IMU_ACC_SENSITIVITY) * new_weight + lastaccel[1] * old_weight;
    values[2] = ((float)imu660ra_acc_z / IMU_ACC_SENSITIVITY) * new_weight + lastaccel[2] * old_weight;
    lastaccel[0] = values[0];
    lastaccel[1] = values[1];
    lastaccel[2] = values[2];

    // 陀螺仪扣除零偏并除以灵敏度 16.4 LSB/(°/s)
    float gx_dps = ((float)imu660ra_gyro_x - GyroOffset_Xgyro) / IMU_GYRO_SENSITIVITY;
    float gy_dps = ((float)imu660ra_gyro_y - GyroOffset_Ygyro) / IMU_GYRO_SENSITIVITY;
    float gz_dps = ((float)imu660ra_gyro_z - GyroOffset_Zgyro) / IMU_GYRO_SENSITIVITY;

    if(fabsf(gz_dps) < IMU_GYRO_Z_DEADZONE_DPS)
    {
        gz_dps = 0.0f;
    }
    else if(fabsf(gz_dps) > 3.0f)
    {
        gyro_is_active = 1;
    }

    gyro_z_dps = gz_dps;

    // 转为 rad/s 供四元数解算
    values[3] = gx_dps * deg2rad;
    values[4] = gy_dps * deg2rad;
    values[5] = gz_dps * deg2rad;
}

void my_get_gyro(void)
{
    imu660ra_get_gyro();
    roll  = (float)imu660ra_gyro_x / IMU_GYRO_SENSITIVITY;
    pitch = (float)imu660ra_gyro_y / IMU_GYRO_SENSITIVITY;
    yaw   = (float)imu660ra_gyro_z / IMU_GYRO_SENSITIVITY;
}

// Mahony 无磁力计四元数姿态解算（修复原版重复二次积分及顺序覆盖 Bug）
void IMU_AHRSupdate_noMagnetic(float gx, float gy, float gz, float ax, float ay, float az)
{
    float halfT = 0.5f * IMU_DELTA_T;
    float q0 = Q_info_q0;
    float q1 = Q_info_q1;
    float q2 = Q_info_q2;
    float q3 = Q_info_q3;

    float acc_sq = ax * ax + ay * ay + az * az;
    if(acc_sq > 1e-6f)
    {
        float inv_norm = InvSqrt(acc_sq);
        ax *= inv_norm;
        ay *= inv_norm;
        az *= inv_norm;

        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;

        I_ex += IMU_DELTA_T * ex;
        I_ey += IMU_DELTA_T * ey;
        I_ez += IMU_DELTA_T * ez;

        gx += param_Kp * ex + param_Ki * I_ex;
        gy += param_Kp * ey + param_Ki * I_ey;
        gz += param_Kp * ez + param_Ki * I_ez;
    }

    // 单次二阶毕卡法同步更新四元数（使用旧 q0..q3 计算，绝不重复叠加）
    float delta_2 = (2.0f * halfT * gx) * (2.0f * halfT * gx)
                  + (2.0f * halfT * gy) * (2.0f * halfT * gy)
                  + (2.0f * halfT * gz) * (2.0f * halfT * gz);
    float scale = 1.0f - delta_2 * 0.125f;

    float q0_new = scale * q0 + (-q1 * gx - q2 * gy - q3 * gz) * halfT;
    float q1_new = scale * q1 + ( q0 * gx + q2 * gz - q3 * gy) * halfT;
    float q2_new = scale * q2 + ( q0 * gy - q1 * gz + q3 * gx) * halfT;
    float q3_new = scale * q3 + ( q0 * gz + q1 * gy - q2 * gx) * halfT;

    float q_sq = q0_new * q0_new + q1_new * q1_new + q2_new * q2_new + q3_new * q3_new;
    if(q_sq > 1e-12f)
    {
        float q_inv = InvSqrt(q_sq);
        Q_info_q0 = q0_new * q_inv;
        Q_info_q1 = q1_new * q_inv;
        Q_info_q2 = q2_new * q_inv;
        Q_info_q3 = q3_new * q_inv;
    }
}

void IMU_quaterToEulerianAngles(void)
{
    IMU_getValues();
    IMU_AHRSupdate_noMagnetic(values[3], values[4], values[5], values[0], values[1], values[2]);

    float q0 = Q_info_q0;
    float q1 = Q_info_q1;
    float q2 = Q_info_q2;
    float q3 = Q_info_q3;

    float sin_p = -2.0f * (q1 * q3 - q0 * q2);
    if(sin_p > 1.0f) sin_p = 1.0f;
    if(sin_p < -1.0f) sin_p = -1.0f;

    roll  = atan2f(2.0f * (q2 * q3 + q0 * q1), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * (180.0f / PI);
    pitch = asinf(sin_p) * (180.0f / PI);
    yaw   = atan2f(2.0f * (q1 * q2 + q0 * q3), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * (180.0f / PI);

    // 真实物理单位的连续积分偏航角（单位：°，每 5ms 精确积分一次，移除原版 /24.6 经验凑数）
    yaw1 += gyro_z_dps * IMU_DELTA_T;

    if(yaw_last >= 120.0f && yaw <= -120.0f) ring++;
    if(yaw_last <= -120.0f && yaw >= 120.0f) ring--;
    yaw_last = yaw;
}
