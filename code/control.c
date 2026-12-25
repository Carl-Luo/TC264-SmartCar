#include "zf_common_headfile.h"
//是否开启电机控制
boolean motor_open = 1;

float right_closed_loop_Kp = 145 ;     //145  0.35  210
float right_closed_loop_Ki = 0.9;
float right_closed_loop_Kd  = 210;

float left_closed_loop_Kp = 145;//78
float left_closed_loop_Ki = 0.9 ;//3.3
float left_closed_loop_Kd = 210;//250

float servo_closed_loop_Kp = 0.186;//0.186
float servo_closed_loop_Ki ;
float servo_closed_loop_Kd = 4.4 ;//4.8

float history_pwm_left[20];
float history_pwm_right[20];

float v = 500;
float Target=500;

float Target_L = 20;
float Target_R = 20;
float pwm_left;
float pwm_right;
float pwm_left_lv;
float pwm_right_lv;
float pwm_servo;
float servo_Target =86.18;
float total_central;

//差速
float L = 16.65;//
float B = 15.5;
float diff_left;
float diff_right;
float error_to_angle(float measure){
    float k=20./23;
    float b = -90./23;
    return k*measure+b;
}

float update_left(float angle){//0.25
    diff_left=Target_L*(1-(0.25/13.96)*(B*angle)/(2*L));
    return diff_left;
}

float update_right(float angle){
    diff_right=Target_R*(1+(0.25/13.96)*(B*angle)/(2*L));
    return diff_right;
}

float Incremental_right(float Target,float Measure){

        float error,p_out,i_out,d_out;
        static float error_last,error_last_last,pid_output;

        error = Target - Measure;

        p_out = right_closed_loop_Kp * (error - error_last);
        i_out = right_closed_loop_Ki * error;
        d_out = right_closed_loop_Kd * (error - 2.0f * error_last + error_last_last);

        pid_output += p_out + i_out + d_out;

        if(pid_output>6000)pid_output = 6000;
        if(pid_output<-6000)pid_output = -6000;

        error_last_last = error_last;  //更新上上次误差
        error_last = error;

        return pid_output;

}

float Incremental_left(float Target,float Measure){
    float error, p_out,i_out,d_out;
    static float error_last,error_last_last,pid_output;

    error= Target-Measure;

    p_out = left_closed_loop_Kp*(error-error_last);
    i_out = left_closed_loop_Ki*error;
    d_out = left_closed_loop_Kd*(error-2.0f*error_last+error_last_last);

    pid_output+=p_out+i_out+d_out;

    if(pid_output>6000)pid_output=6000;
    if(pid_output<-6000)pid_output=-6000;

    error_last_last = error_last;
    error_last=error;

    return pid_output;
}

float Positional_left(float Target, float Measure){
    float error,p_out,i_out,d_out;
    static float error_sum,pid_output,error_last;

    error = Target - Measure;
    error_sum += error;

    if(error_sum>8000)error_sum = 8000;  //积分限幅
    if(error_sum<-8000)error_sum = -8000;

    p_out = left_closed_loop_Kp * error;
    i_out = left_closed_loop_Ki * error_sum;
    d_out = left_closed_loop_Kd * (error - error_last);

    pid_output += p_out + i_out + d_out;

    if(pid_output>8000)pid_output = 8000;       //输出限幅
    if(pid_output<-8000)pid_output = -8000;

    error_last = error; //更新上次误差
    return pid_output;
}

float Positional_servo(float Target, float Measure){
    //舵机位置式pid
    float error,p_out,i_out,d_out;
    static float error_sum,pid_output,error_last;

    error = Target - Measure;
    error_sum += error;

    if(error_sum>55)error_sum = 55;  //积分限幅
    if(error_sum<-55)error_sum = -55;

    p_out = servo_closed_loop_Kp * error;
    i_out = servo_closed_loop_Ki * error_sum;
    d_out = servo_closed_loop_Kd * (error - error_last);

    pid_output += p_out + i_out + d_out;

    if(pid_output>55)pid_output = 55;       //输出限幅
    if(pid_output<-55)pid_output = -55;

    error_last = error; //更新上次误差
    return pid_output;
}
//pwm_set_duty(ATOM0_CH4_P02_4,0);//左轮
//        pwm_set_duty(ATOM0_CH5_P02_5,v);
//        pwm_set_duty(ATOM0_CH6_P02_6,v+10);//右轮
//        pwm_set_duty(ATOM0_CH7_P02_7,0);

void motor_control(void){
//    float angle = error_to_angle(E);
//    diff_left = update_left(angle);
//    diff_right = update_right(angle);
//    pwm_left =Incremental_left(diff_left,speed_left);
//    pwm_right=Incremental_right(diff_right,speed_right);
   pwm_left =Incremental_left(Target_L,speed_left);
    pwm_right=Incremental_right(Target_R,speed_right);
    if(pwm_left>=4000)pwm_left=4000;
    if(pwm_right>=4000)pwm_right=4000;
    if(pwm_left>=0){
        pwm_set_duty(PWM_CH1,pwm_left);
        pwm_set_duty(PWM_CH2,0);
    }
    else if(pwm_left<0){
        pwm_set_duty(PWM_CH1,0);
        pwm_set_duty(PWM_CH2,-pwm_left);
    }

    if(pwm_right>=0){
        pwm_set_duty(PWM_CH3,pwm_right);
        pwm_set_duty(PWM_CH4,0);
        }
    else if(pwm_right<0){
        pwm_set_duty(PWM_CH3,0);
        pwm_set_duty(PWM_CH4,-pwm_right);
        }
}

float angle_diff = 0;
void motor2_control(void){    //car2
        angle_diff = error_to_angle(E);

        diff_left = update_left(angle_diff);
        diff_right = update_right(angle_diff);
        pwm_left = Incremental_left(diff_left,speed_left);
        pwm_right=Incremental_right(diff_right,speed_right);
     //   pwm_left =Incremental_left(Target_L,speed_left);
     //   pwm_right=Incremental_right(Target_R,speed_right);
//        pwm_left = smooth_speed_realtime(pwm_left,*history_pwm_left, 20);
//        pwm_right = smooth_speed_realtime(pwm_right,*history_pwm_right, 20);
//    pwm_left = -1000;
    if(pwm_left>=0){
        pwm_set_duty(PWM_CAR2_CH1,pwm_left);
        gpio_set_level(PWM_DIR1, 0);
    }
    else if(pwm_left<0){
        pwm_set_duty(PWM_CAR2_CH1,-pwm_left);
        gpio_set_level(PWM_DIR1, 1);
    }

    if(pwm_right>=0){
        pwm_set_duty(PWM_CAR2_CH2,pwm_right);
        gpio_set_level(PWM_DIR2, 1);
        }
    else if(pwm_right<0){
        pwm_set_duty(PWM_CAR2_CH2,-pwm_right);
        gpio_set_level(PWM_DIR2, 0);
        }
}


//void motor2_control(void){    //car3
////    float angle = error_to_angle(E);
////    diff_left = update_left(angle);
////    diff_right = update_right(angle);
////    pwm_left = Incremental_left(diff_left,speed_left);
////    pwm_right=Incremental_right(diff_right,speed_right);
////    pwm_left =Incremental_left(Target_L,speed_left);
////    pwm_right=Incremental_right(Target_R,speed_right);
//    pwm_left=pwm_right=-1000;
//
//
//    if(pwm_right>=0){
//           gpio_set_level(PWM_DIR2, 1);
//           pwm_set_duty(PWM_CAR2_CH2,pwm_right);
//
//       }
//       else if(pwm_right<0){
//           gpio_set_level(PWM_DIR2, 0);
//           pwm_set_duty(PWM_CAR2_CH2,-pwm_right);
//
//       }
//
//       if(pwm_left>=0){
//           gpio_set_level(PWM_DIR1, 1);
//           pwm_set_duty(PWM_CAR2_CH1,pwm_left);
//
//           }
//       else if(pwm_left<0){
//           gpio_set_level(PWM_DIR1, 0);
//           pwm_set_duty(PWM_CAR2_CH1,-pwm_left);
//
//           }
//}

void motor_on(void){
    pwm_set_duty(PWM_CAR2_CH2,1000);
    gpio_set_level(PWM_DIR2, 0);
    pwm_set_duty(PWM_CAR2_CH1,1500);
    gpio_set_level(PWM_DIR1, 0);
}

void motor_off(void){
    pwm_set_duty(PWM_CAR2_CH2,0);
    gpio_set_level(PWM_DIR2, 0);
    pwm_set_duty(PWM_CAR2_CH1,0);
    gpio_set_level(PWM_DIR1, 0);
}

void servo_motor_control(void){

//    uint8   weight1[128] = {                        //0为图像最顶行
//             0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//             0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//             0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//             0, 0, 0, 0, 0, 1, 1, 1, 3, 3,
//             3, 3, 5, 5, 5, 5, 7, 7, 7, 7,
//             10,10,10,10,10,10,10,10,10,10,
//             10,10,10,10,10,10,10,10,10,10,
//             10,10,10,10,10,10,10,10,7, 7,
//             7, 7, 7, 7, 7, 5, 5, 5, 5, 5,
//             3, 3, 3, 3, 1, 1, 1, 1, 1, 0,
//             0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//             0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//             0, 0, 0, 0, 0, 0, 0, 0, };
//    uint8   weight1[128] = {                        //0为图像最顶行
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 1, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
//                 0, 0, 0, 0, 0, 0, 0, 0, };  //基础    //注意斜率变化引起的跳变,要平滑
//    int weightSum;
//    float lineSum,midline_fff,midline_ff,midline_f,angleErr;
//    for(int i = 120; i > 0 + 1; i --) {
//        weightSum += weight1[i];
//        lineSum += weight1[i] * trackline[i];
//    }   //从下往上扫
//
//    angleErr = (float)lineSum / weightSum - servo_Target;
//    tft180_show_float(0, 0, angleErr, 2, 3);
//    midline_fff = midline_ff;
//    midline_ff  = midline_f;
//    midline_f = angleErr;
    //angleErr = midline_fff * 0.50f + midline_ff * 0.30f + midline_f * 0.20f;



//    float outerFeedback = center_line[MT9V03X_H*2/3]-80;//获取外环反馈值
//    float innerFeedback;//获取内环反馈值
//    PID_Init(&mypid.inner,10,0,0,0,1000);//初始化内环参数
//    PID_Init(&mypid.outer,5,0,5,0,100);//初始化外环参数
    //PID_CascadeCalc(&mypid,servo_Target,outerFeedback,innerFeedback);//进行PID计算

    //128  64  30-50
//    for(int i =image_h-30; i<image_h-10;i++){
//        total_central+= center_line[i];
//    }
//    for(int i =20;i<30;i++){
//        total_central+=center_line[i];
//    }
    total_central=0;
    for(int i=60;i<image_h;i++){
        total_central+=trackline[i];
    }
    //float total_central = 0;
   total_central=total_central/(image_h-60);
    Target = (Target_L+Target_R)/2;
//    for(int i =MT9V03X_H*2/3-10;i<MT9V03X_H*2/3+10;i++){
//        measure+=center_line[i];
//        }
//    measure = measure/20;

    //使用位置式pid
    //pwm_servo = Positional_servo(servo_Target, total_central);//center_line[MT9V03X_H*2/3]

    //使用模糊pid
    pwm_servo = getServoOutput(servo_Target,total_central);

//    if(pwm_servo>0){
//        //可以分为不同的速度决策，当目标速度小时，外轮加差速，内轮不变；当速度大时，内轮减差速，外轮不变，减小飘逸风险
//        if(Target<15){
//            Target_R = Target_L + 0.021*pwm_servo;
//        }
//    }
//    else if(pwm_servo<0){
//        if(Target<15){
//            Target_L = Target_R - 0.051*pwm_servo;
//        }
//
//    }



    //测量点为MT9V03X_H/2
  pwm_set_duty(S_MOTOR_PIN,duty_servo_init+pwm_servo);
    //pwm_set_duty(S_MOTOR_PIN,duty_servo_init);
    //此处需要注意去寻找舵机中值，不一定是750
}
