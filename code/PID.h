#ifndef CODE_PID_H_
#define CODE_PID_H_

extern float kp_m, kd_m;
extern float E, EC;

float getServoOutput(float Target, float Measure);
float KP_Fuzzy(float E, float EC);
float Kd_Fuzzy(float EC);
void servo_pid_reset(void);

#endif /* CODE_PID_H_ */
