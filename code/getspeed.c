#include "getspeed.h"

#define speed_size 20

#define LOW_PASS 0.6

float speed_left;
float speed_right;

float history_speed_left[20];
float history_speed_right[20];

float sum_left=0;
float sum_right=0;
float sum_po = 0;
float encoder_left;
float encoder_right;
//float encoder_right_last;

 int16 Distance_Integral = 0;

//void getspeed(void){   //car2
//    encoder_left = -encoder_get_count(ENCODER_DIR);                          // 获取编码器计数
//    encoder_clear_count(ENCODER_DIR);                                           // 清空编码器计数
//
//    encoder_right = encoder_get_count(ENCODER_QUADDEC);
//    encoder_clear_count(ENCODER_QUADDEC);
//
//
//   speed_left = smooth_speed_realtime(encoder_left,&history_speed_left,speed_size);
//   speed_right = smooth_speed_realtime(encoder_right,&history_speed_right,speed_size);
//    speed_right = encoder_right*(1 - LOW_PASS)+LOW_PASS* encoder_right_last;
//    encoder_right_last = encoder_right;
//}

void caculate_left(){
    sum_left+=(-encoder_get_count(ENCODER_QUADDEC));
}
void caculate_right(){
    sum_right+=(encoder_get_count(ENCODER_DIR));
}
void caculate_po(){
    sum_right+=(encoder_get_count(ENCODER_DIR));
}
void getspeed(void){


    encoder_left = -encoder_get_count(ENCODER_QUADDEC);
       speed_left = smooth_speed_realtime(encoder_left,&history_speed_left,speed_size);
       encoder_clear_count(ENCODER_QUADDEC);

       encoder_right = encoder_get_count(ENCODER_DIR);//ENCODER_DIR
       speed_right = smooth_speed_realtime(encoder_right,&history_speed_right,speed_size);
       encoder_clear_count(ENCODER_DIR);
}


void pwmset(void){
    if(is_motor_on==1){
        pwm_set_duty(PWM_CAR2_CH2,2000);
        gpio_set_level(PWM_DIR2, 1);
        pwm_set_duty(PWM_CAR2_CH1,2000);
        gpio_set_level(PWM_DIR1, 0);
    }
    else{
        pwm_set_duty(PWM_CAR2_CH2,0);
        gpio_set_level(PWM_DIR2, 1);
        pwm_set_duty(PWM_CAR2_CH1,0);
        gpio_set_level(PWM_DIR1, 0);
    }

}




float smooth_speed_realtime(float current_speed, float *history_speed, int size){
    float sum =0;
    float averge_speed;
    for(int i = 0; i< size;i++){
        sum += history_speed[i];
    }
    averge_speed = sum/size;
    for(int i = 0; i < size - 1; i++){
        history_speed[i] = history_speed[i + 1];
    }
    history_speed[size - 1] = current_speed;
    sum = 0;
    for(int i =0; i < size; i++) {
        sum += history_speed[i];
    }
    return sum / size;
}

