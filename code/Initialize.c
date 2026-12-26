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
   pit_ms_init(PIT_NUM1, 2);    // 2ms: CPU0 单源编码器采集 + 里程积分 + 速度斜坡 + 电机闭环（与仿真平台一致）
   pit_ms_init(PIT_NUM2, 5);    // 5ms: CPU1 陀螺仪定时解算节拍 + 10Hz UI刷新节拍
   pit_ms_init(PIT_NUM3, 15);   // 15ms: CPU0 舵机闭环

   // 陀螺仪初始化与静态零偏校准（仅初始化实际使用的 IMU660RA，避免重复校准覆盖零偏）
   imu660ra_init();
   gyroOffsetInit();

   // 复位控制、速度规划与元素状态机（确保重启或仿真复位不残留上次状态）
   track_init_road_width();
   motor_pid_reset();
   servo_pid_reset();
   odometry_reset();
   velocity_reset();
   CIRCLE_FLAG_L = FLAG_0;
   CIRCLE_FLAG_R = FLAG_0;
   CIRCLE_FLAG_CROSS = FLAG_0;
   BIZHANG_FLAG = 0;
   ispo = 0;
   banma = 0;
   servo_flag = 1;
   sum_speed_flag = 0;
   servo_steer_bias = 0.0f;
   choose_tracktype(TRACK_MID);

   //初始化摄像头
   mt9v03x_init();

   //按键开关初始化
   button_switch_init();

   //矩阵按键初始化
   UI_Init();
}
