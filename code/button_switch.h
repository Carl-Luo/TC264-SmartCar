
#ifndef CODE_BUTTON_SWITCH_H_
#define CODE_BUTTON_SWITCH_H_

extern int motor_button_time_count;    //控制电机的检测时间函数
extern int color_button_time_count;    //控制屏幕的检测时间函数
extern bool color_change;              //判断颜色是否改变函数
extern bool is_motor_on;               //判断电机是否开启函数

//定义按键引脚
#define BUTTON1    P22_0
#define BUTTON2    P22_1
#define BUTTON3    P22_2
#define BUTTON4    P22_3

//定义拨码开关引脚
#define SW1     P33_12
#define SW2     P33_13

//拨码开关状态变量
extern uint8 sw1_status;
extern uint8 sw2_status;

//开关状态变量
extern uint8 key1_status;
extern uint8 key2_status;
extern uint8 key3_status;
extern uint8 key4_status;

//上一次开关状态变量
extern uint8 key1_last_status;
extern uint8 key2_last_status;
extern uint8 key3_last_status;
extern uint8 key4_last_status;

//开关标志位
extern uint8 key1_flag;
extern uint8 key2_flag1;
extern uint8 key2_flag2;
extern uint8 key3_flag;
extern uint8 key4_flag;


extern int kp_button_time_count;
extern int ki_button_time_count;
extern int kd_button_time_count;


void button_switch_init(void);   //按键初始化

void button_state_update(void);  //按键状态更新

void button_motor_control(void);
void text_color_control(void);
void pid_control_button();


#endif /* CODE_BUTTON_SWITCH_H_ */
