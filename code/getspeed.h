#ifndef CODE_GETSPEED_H_
#define CODE_GETSPEED_H_

#include "zf_common_headfile.h"

// 电机/编码器采样周期为 5ms（与 PIT_NUM1 一致）
// 速度折算系数：把 5ms 编码器脉冲数折算为原 2ms 基准刻度（Target_L=14~28 物理速度量级不变）
#define MOTOR_CTRL_PERIOD_MS    (5.0f)
#define SPEED_UNIT_SCALE        (2.0f / MOTOR_CTRL_PERIOD_MS)
#define SPEED_LPF_ALPHA         (0.65f)     // 一阶低通系数，响应延迟约 5ms（原 20 点均值延迟高达 40ms）

extern float speed_left;
extern float speed_right;
extern float sum_po;
extern float sum_left;
extern float sum_right;
extern float total_distance_pulses;

extern float encoder_left;
extern float encoder_right;
extern int16 Distance_Integral;

void getspeed(void);
void odometry_reset(void);
void pwmset(void);

float smooth_speed_realtime(float current_speed, float *history_speed, int size);
void caculate_left(void);
void caculate_right(void);
void caculate_po(void);

#endif /* CODE_GETSPEED_H_ */
