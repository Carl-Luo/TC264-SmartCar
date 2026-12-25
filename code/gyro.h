#include "zf_common_headfile.h"

#ifndef CODE_GYRO_H_
#define CODE_GYRO_H_

extern float X_Zero;
extern float Y_Zero;
extern float yaw,pitch,roll,yaw1; //欧拉角
extern float yaw1_obstacle;//遇到障碍第一次显示的yaw值
void IMU_quaterToEulerianAngles(void);
void IMU_AHRSupdate_noMagnetic(float gx, float gy, float gz, float ax, float ay, float az);
void IMU_getValues(void);
void gyroOffsetInit(void);
void my_get_gyro(void);
float My_sqrt(float number);
float InvSqrt(float x);


//void KalmanFilter(float ACC_Angle,float Gyro_y);
//void Get_Attitude_Kalman(void);


#endif /* CODE_GYRO_H_ */
