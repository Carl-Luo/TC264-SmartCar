#include "Initialize.h"

uint16 duty_servo_init=742;   //舵机居中   1.5ms/20ms * GTM_ATOM1_PWM_DUTY_MAX（GTM_ATOM1_PWM_DUTY_MAX是PWM的满占空比时候的值） GTM_ATOM1_PWM_DUTY_MAX在zf_gtm_pwm.h文件中 默认为10000

void Initialize(void){


    //屏幕翻转
    tft180_set_dir(TFT180_CROSSWISE_180);   //TFT180_CROSSWISE

    //屏幕初始化
    tft180_init();

    //小车2的电机初始化
    pwm_init(PWM_CAR2_CH1, 17000, 0);
    pwm_init(PWM_CAR2_CH2, 17000, 0);

    gpio_init(PWM_DIR1, GPO, 0, GPO_PUSH_PULL);
    gpio_init(PWM_DIR2, GPO, 0, GPO_PUSH_PULL);

    //小车舵机的初始化
    pwm_init(S_MOTOR_PIN, 50, duty_servo_init);

   //电机初始化
//    pwm_init(PWM_CH1,17000,0);
//    pwm_init(PWM_CH2,17000,0);
//    pwm_init(PWM_CH3,17000,0);
//    pwm_init(PWM_CH4,17000,0);

   //编码器初始化
   encoder_quad_init(ENCODER_QUADDEC, ENCODER_QUADDEC_A, ENCODER_QUADDEC_B);   // 初始化编码器模块与引脚 正交解码编码器模式
   encoder_dir_init(ENCODER_DIR, ENCODER_DIR_PULSE, ENCODER_DIR_DIR);          // 初始化编码器模块与引脚 带方向增量编码器模式

   //中断初始化
   pit_ms_init(PIT_NUM1,2);
   pit_ms_init(PIT_NUM2,5);
   pit_ms_init(PIT_NUM3,15);
 //  pit_ms_init(CCU61_CH1,5000);
   //tuoluoyi
   imu660ra_init();
      gyroOffsetInit();

   //初始化摄像头
   mt9v03x_init();

   //按键开关初始化
   button_switch_init();

   //矩阵按键初始化
   UI_Init();

   //icm20602初始化
   icm20602_init();
   gyroOffsetInit();
}
