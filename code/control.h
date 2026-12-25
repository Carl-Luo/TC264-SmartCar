
#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_

extern float v;
extern float Target;

extern float Target_L ;
extern float Target_R ;        //电机目标值
extern float servo_Target;   //舵机目标值

extern int measure;

extern float angle_diff;

extern boolean motor_open;
extern float right_closed_loop_Kp ;     //121 3.11 182
extern float right_closed_loop_Ki ;      //122.3 3.112  183.8
extern float right_closed_loop_Kd ;

extern float left_closed_loop_Kp ;
extern float left_closed_loop_Ki  ;
extern float left_closed_loop_Kd ;

extern float pwm_left;
extern float pwm_right;
extern float pwm_servo;

extern float servo_closed_loop_Kp ;
extern float servo_closed_loop_Ki ;
extern float servo_closed_loop_Kd ;

float Incremental_left(float Target,float Measure);     //增量式左轮
float Incremental_right(float Target,float Measure);    //增量式右轮

void motor_control(void);   //不同驱动下电机控制
void motor2_control(void);  //不同驱动下电机控制

void servo_motor_control(void);  //舵机控制

void motor_on(void);      //检测代码，电机启动，duty为2000，并为正转
void motor_off(void);     //检测代码，电机关闭

float Positional_left(float Target, float Measure);   //位置式pid
float Positional_servo(float Target, float Measure);  //舵机pid（位置式）
float error_to_angle(float measure);//measure转angle
float update_left(float angle);
float update_right(float angle);
#endif /* CODE_CONTROL_H_ */
