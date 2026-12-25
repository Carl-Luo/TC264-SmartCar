#include "zf_common_headfile.h"


int motor_button_time_count = 0;
int color_button_time_count = 0;
bool color_change = 0;
bool is_motor_on;             //判断是否开启电机

//拨码开关状态变量
uint8 sw1_status;
uint8 sw2_status;

//开关状态变量
uint8 key1_status = 1;
uint8 key2_status = 1;
uint8 key3_status = 1;
uint8 key4_status = 1;

//上一次开关状态变量
uint8 key1_last_status;
uint8 key2_last_status;
uint8 key3_last_status;
uint8 key4_last_status;

//开关标志位
uint8 key1_flag;
uint8 key2_flag1;
uint8 key2_flag2;
uint8 key3_flag;
uint8 key4_flag;


int kp_button_time_count = 0;
int ki_button_time_count = 0;
int kd_button_time_count = 0;


void button_switch_init(void){
    gpio_init(BUTTON1,GPI,0,GPO_PUSH_PULL);
    gpio_init(BUTTON2,GPI,0,GPO_PUSH_PULL);
    gpio_init(BUTTON3,GPI,0,GPO_PUSH_PULL);
    gpio_init(BUTTON4,GPI,0,GPO_PUSH_PULL);

//拨码开关初始化
    gpio_init(SW1,GPI,0,GPO_PUSH_PULL);
    gpio_init(SW2,GPI,0,GPO_PUSH_PULL);

}

void button_state_update(void){
    key1_last_status = key1_status;
    key2_last_status = key2_status;
    key3_last_status = key3_status;
    key4_last_status = key4_status;

    key1_status = gpio_get_level(KEY1);
    key2_status = gpio_get_level(KEY2);
    key3_status = gpio_get_level(KEY3);
    key4_status = gpio_get_level(KEY4);

    if(key1_status && !key1_last_status)    key1_flag = 1;

    if(key2_status && !key2_last_status && key2_flag1 == 1) key2_flag2 = 1;
    if(key2_status && !key2_last_status)    key2_flag1 = 1;
    if(color_button_time_count>=1000) key2_flag1 = 0;

    if(key3_status && !key3_last_status)    key3_flag = 1;
    if(key4_status && !key4_last_status)    key4_flag = 1;


}

void button_motor_control(void){
    if(key1_flag)
    {
        //按键控制电机
        key1_flag = 0;//使用按键之后，应该清除标志位
//        if(motor_button_time_count >= 2 && motor_button_time_count<500)motor_on = 0;
//        else if(motor_button_time_count >= 1000) motor_on = 1;

        motor_button_time_count = 0;

//按键控制d
          key1_flag = 0;
          if(kd_button_time_count >= 2 && kd_button_time_count<500)servo_closed_loop_Kd += 0.5;
          else if(kd_button_time_count >= 1000) servo_closed_loop_Kd -= 0.5;
          kd_button_time_count=0;


    }
}

void text_color_control(void){
    if(key2_flag2)
    {
        key2_flag1 = 0;
        key2_flag2 = 0;//使用按键之后，应该清除标志位
        color_change = !color_change;
        color_button_time_count = 0;


    }
}

//float servo_closed_loop_Kp = 0.05;
//float servo_closed_loop_Ki ;
//float servo_closed_loop_Kd ;
void pid_control_button(){
    //按键控制p、i
    if(key3_flag)
        {
        key3_flag = 0;
        if(kp_button_time_count >= 2 && kp_button_time_count<500)servo_closed_loop_Kp += 0.001;
        else if(kp_button_time_count >= 1000) servo_closed_loop_Kp -= 0.0001;
        kp_button_time_count=0;
        }
    if(key4_flag)
        {
        key4_flag = 0;
        if(ki_button_time_count >= 2 && ki_button_time_count<500)servo_closed_loop_Ki += 0.001;
        else if(ki_button_time_count >= 1000) servo_closed_loop_Ki -= 0.01;
        ki_button_time_count=0;
        }
}
