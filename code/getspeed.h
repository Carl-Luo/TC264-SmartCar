#ifndef CODE_GETSPEED_H_
#define CODE_GETSPEED_H_

#include "zf_common_headfile.h"

// 电机/编码器采样周期为 2ms（与 PIT_NUM1 及 sim_entry.c 严格对齐）
// 1.0f 表示直接使用真实 2ms 编码器脉冲刻度（1.23m/s ≈ 20, 2.04m/s ≈ 33.1）
#define MOTOR_CTRL_PERIOD_MS    (2.0f)
#define SPEED_UNIT_SCALE        (1.0f)
#define SPEED_LPF_ALPHA         (0.45f)     // 2ms 周期轻度一阶低通，等效滞后约 3ms（原 20 点均值高达 40ms）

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
