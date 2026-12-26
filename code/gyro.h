#ifndef CODE_GYRO_H_
#define CODE_GYRO_H_

#include "zf_common_headfile.h"

extern float X_Zero;
extern float Y_Zero;
extern float yaw, pitch, roll, yaw1;    // 欧拉角（度），yaw1 为无边界连续积分偏航角（度）
extern float gyro_z_dps;                // Z 轴校准后角速度（°/s）
extern float yaw1_obstacle;             // 遇到障碍第一次记录的 yaw 值
extern uint8 gyro_is_active;            // 陀螺仪有效标志（非零输入时置 1）

void IMU_quaterToEulerianAngles(void);
void IMU_AHRSupdate_noMagnetic(float gx, float gy, float gz, float ax, float ay, float az);
void IMU_getValues(void);
void gyroOffsetInit(void);
void my_get_gyro(void);
float My_sqrt(float number);
float InvSqrt(float x);

#endif /* CODE_GYRO_H_ */
