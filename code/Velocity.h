#ifndef CODE_VELOCITY_H_
#define CODE_VELOCITY_H_

#include "zf_common_headfile.h"

extern float threshold;             // 曲率/直道判定灵敏度阈值（UI可调）
extern float speed_straight_max;    // 长直道最高目标速度
extern float speed_base;            // 标准巡航目标速度
extern float speed_curve_min;       // 急弯安全最低目标速度
extern float target_speed_cmd;      // 视觉规划的目标速度指令（经斜坡限幅后输出到 Target_L/R）
extern float track_curvature;       // 当前前瞻曲率指标（调试观测）
extern int   straight_lookahead;    // 当前有效直道前瞻行数（调试观测）
extern uint8 velocity_auto_enable;  // 1=开启自适应变速，0=手动定速

void velocity(void);
void velocity_ramp_step(void);      // 2ms 定时中断调用：非对称加速度斜坡限幅
void velocity_set_stop(void);       // 斑马线停车接口
void velocity_reset(void);          // 复位速度规划与停车锁存状态

bool check_slope_difference(int diff, int prediff, int scale, int threshold);
bool check_straight_optimized(uint8 imageSide[], int num, int min_points, int scale, int threshold);
bool check_straight(int ImageSide[], int num, int min_points, float k_thres);

#endif /* CODE_VELOCITY_H_ */
