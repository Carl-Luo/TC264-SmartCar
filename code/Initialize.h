
#ifndef CODE_INITIALIZE_H_
#define CODE_INITIALIZE_H_

#include "zf_common_headfile.h"
#include "zf_driver_encoder.h"

#define PIT_NUM1                 (CCU60_CH0 )                                     // 使用的周期中断编号
#define PIT_NUM2                (CCU60_CH1 )                                     // 使用的周期中断编号
#define PIT_NUM3                (CCU61_CH0 )                                     // 使用的周期中断编号

#define ENCODER_QUADDEC                 (TIM4_ENCODER)                         // 正交编码器对应使用的编码器接口
#define ENCODER_QUADDEC_A               (TIM4_ENCODER_CH1_P02_8)               // A 相对应的引脚
#define ENCODER_QUADDEC_B               (TIM4_ENCODER_CH2_P00_9)               // B 相对应的引脚

#define ENCODER_DIR                     (TIM2_ENCODER)                         // 带方向编码器对应使用的编码器接口
#define ENCODER_DIR_PULSE               (TIM2_ENCODER_CH1_P33_7)               // PULSE 对应的引脚
#define ENCODER_DIR_DIR                 (TIM2_ENCODER_CH2_P33_6)               // DIR 对应的引脚

#define  PWM_CH1    ATOM0_CH5_P02_5  //定义3电机正转PWM引脚
#define  PWM_CH2    ATOM0_CH4_P02_4  //定义3电机反转PWM引脚
#define  PWM_CH3    ATOM0_CH6_P02_6  //定义4电机正转PWM引脚
#define  PWM_CH4    ATOM0_CH7_P02_7  //定义4电机反转PWM引脚



#define S_MOTOR_PIN   ATOM1_CH1_P33_9       //定义舵机引脚
extern uint16 duty_servo_init ;             //舵机duty初始化

#define PWM_CAR2_CH1  ATOM0_CH5_P02_5   //右轮   ATOM0_CH5_P02_5
#define PWM_CAR2_CH2  ATOM0_CH7_P02_7
#define PWM_DIR1      P02_4     //P02_4
#define PWM_DIR2      P02_6


//#define PWM_CAR2_CH1  ATOM0_CH1_P21_3   //右轮   ATOM0_CH5_P02_5
//#define PWM_CAR2_CH2  ATOM0_CH3_P21_5   //左轮
//#define PWM_DIR1      P21_2     //P02_4
//#define PWM_DIR2      P21_4

//定义按键引脚
#define KEY1    P11_3
#define KEY2    P11_2
#define KEY3    P20_7
#define KEY4    P20_6
//定义拨码开关引脚
#define SW1     P33_12
#define SW2     P33_13

void Initialize(void);




#endif /* CODE_INITIALIZE_H_ */
