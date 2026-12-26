#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

extern float v;
extern float Target;

extern float Target_L;
extern float Target_R;        // 左右轮基准目标速度（经斜坡限幅平滑后）
extern float servo_Target;    // 舵机图像目标中心（160 宽图像标准中心为 80.0）

extern int measure;

extern float angle_diff;      // 当前等效阿克曼前轮转角（弧度）
extern float diff_gain;       // 阿克曼差速增益系数（默认 0.85）
extern float motor_Kff;       // 电机速度前馈增益（PWM / 速度刻度）
extern float servo_steer_filtered; // 经平滑的实际舵机转角量（供差速解耦使用）
extern float servo_steer_bias;     // 特殊元素（如入出环）柔顺转向偏置

extern boolean motor_open;
extern float right_closed_loop_Kp;
extern float right_closed_loop_Ki;
extern float right_closed_loop_Kd;

extern float left_closed_loop_Kp;
extern float left_closed_loop_Ki;
extern float left_closed_loop_Kd;

extern float pwm_left;
extern float pwm_right;
extern float pwm_servo;

extern float servo_closed_loop_Kp;
extern float servo_closed_loop_Ki;
extern float servo_closed_loop_Kd;

float Incremental_left(float Target, float Measure);
float Incremental_right(float Target, float Measure);
void motor_pid_reset(void);

void motor_control(void);
void motor2_control(void);

void servo_motor_control(void);

void motor_on(void);
void motor_off(void);

float Positional_left(float Target, float Measure);
float Positional_servo(float Target, float Measure);
float error_to_angle(float measure);
float update_left(float angle_rad);
float update_right(float angle_rad);

#endif /* CODE_CONTROL_H_ */
