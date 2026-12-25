
#ifndef CODE_GETSPEED_H_
#define CODE_GETSPEED_H_


#include "zf_common_headfile.h"
extern float speed_left;
extern float speed_right;
extern float sum_po;
extern float sum_left;
extern float sum_right;

extern float encoder_left;
extern float encoder_right;
extern int16 Distance_Integral;
void getspeed(void);
void pwmset(void);

float smooth_speed_realtime(float current_speed, float *history_speed, int size);
void caculate_left();
void caculate_right();
void caculate_po();
#endif /* CODE_GETSPEED_H_ */
