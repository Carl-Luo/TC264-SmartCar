/*
 * key.h
 *
 *  Created on: 2024年2月4日
 *      Author: Lenovo
 */

#ifndef CODE_KEY_H_
#define CODE_KEY_H_


//#include "headfile.h"
//#include "SEEKFREE_18TFT.h"
#define key1 P20_0
#define key2 P20_3
#define key3 P20_2
#define key4 P21_7
#define key5 P21_5
#define key6 P21_4
#define key7 P21_3
#define key8 P22_3
/*
#define key1 A27
#define key2 A28
#define key3 B17
#define key4 B23
#define key5 A26
#define key6 B1
#define key7 B2
#define key8 B3
*/
#define item_num 6

typedef enum
{
    Number0=0,Number1,Number2,Number3,Number4,
    Number5,Number6,Number7,Number8,Number9,Signx,Signj,
    LetterA,LetterB,LetterC,LetterD,Key_None
}Key_Type_e;



void Key_Init(void);
Key_Type_e Keyscan(void);
void showin();

#endif /* CODE_KEY_H_ */
///*--------定义数字显示像素点数，此时为6*8---------*/
//#define X_px 6
//#define Y_px 8
//
//extern int time;
//#define ls0(a)      tft180_show_int(120,0*Y_px,a,4)
//#define ls1(a)      tft180_show_int(120,1*Y_px,a,4)
//#define ls2(a)      tft180_show_int(120,2*Y_px,a,4)
//#define ls3(a)      tft180_show_int(120,3*Y_px,a,4)
//#define ls4(a)      tft180_show_int(120,4*Y_px,a,4)
//#define ls5(a)      tft180_show_int(120,5*Y_px,a,4)
//#define ls6(a)      tft180_show_int(120,6*Y_px,a,4)
//#define ls7(a)      tft180_show_int(120,7*Y_px,a,4)
//
///*------------------------------------页1，显示动量轮pid参数---------------------------------------*/
//#define yf2h0_nc  {tft180_show_string(16, 0*Y_px,"page-2");ls0(-2);}//页（ye）0 高度（high）0  不变(即只是按下按键刷新(no change)
//#define yf2h1_nc  {tft180_show_string(16, 1*Y_px,"F_jsd_P");ls1(Angle_Speed_Control_P);}
//#define yf2h2_nc  {tft180_show_string(16, 2*Y_px,"F_jsd_I");ls2(Angle_Speed_Control_I);}
//#define yf2h3_nc  {tft180_show_string(16, 3*Y_px, "F_jd_P");ls3(flywheel_balance_KP);}
//#define yf2h4_nc  {tft180_show_string(16, 4*Y_px, "F_jd_D");ls4(flywheel_balance_KD);}
//#define yf2h5_nc  {tft180_show_string(16, 5*Y_px, "F_sd_P");ls5(Velocity_Flywheel_KP);}
//#define yf2h6_nc  {tft180_show_string(16, 6*Y_px, "F_sd_I");ls6(Velocity_Flywheel_KI);}
//#define yf2h7_nc  {tft180_show_string(16, 7*Y_px, "X_Zero");ls7(X_Zero);}
//
//#define yf2h0_c  ls0(time);//页(ye)-1 高度（high）0  (实时刷新)(change)少用，占内存
//#define yf2h1_c
//#define yf2h2_c
//#define yf2h3_c
//#define yf2h4_c
//#define yf2h5_c
//#define yf2h6_c
//#define yf2h7_c
//
//#define opr_yf2h0_add time+=1000  //按下按键时执行的操作 (oprate ye f2 high0)
//#define opr_yf2h1_add Angle_Speed_Control_P += 10
//#define opr_yf2h2_add Angle_Speed_Control_I += 1
//#define opr_yf2h3_add flywheel_balance_KP += 0.05
//#define opr_yf2h4_add flywheel_balance_KD += 0.05
//#define opr_yf2h5_add Velocity_Flywheel_KP += 0.001
//#define opr_yf2h6_add Velocity_Flywheel_KI += 0.001
//#define opr_yf2h7_add X_Zero += 0.1
//
//#define opr_yf2h0_cut time-=1000  //按下按键时执行的操作 (oprate ye f2 high0)
//#define opr_yf2h1_cut Angle_Speed_Control_P -= 10
//#define opr_yf2h2_cut Angle_Speed_Control_I -= 1
//#define opr_yf2h3_cut flywheel_balance_KP -= 0.05
//#define opr_yf2h4_cut flywheel_balance_KD -= 0.05
//#define opr_yf2h5_cut Velocity_Flywheel_KP -= 0.001
//#define opr_yf2h6_cut Velocity_Flywheel_KI -= 0.001
//#define opr_yf2h7_cut X_Zero -= 0.1
//
//
///*------------------------------------页1，显示动量轮参数---------------------------------------*/
//#define yf1h0_nc  tft180_show_string(8, 0*Y_px,"page -1");ls0(-1);//页(ye)-1 高度（high）0  (只是按下时按键刷新)(no change)
//#define yf1h1_nc  tft180_show_string(16,1*Y_px,"roll");ls1(roll);
//#define yf1h2_nc  tft180_show_string(16,2*Y_px,"fly_encoder");ls2(right_flywheel_encoder_data);
//#define yf1h3_nc  tft180_show_string(16,3*Y_px, "Velocity");ls3(Velocity_flywheel);//显示实际的速度
//#define yf1h4_nc  tft180_show_string(16,4*Y_px, "Angle_Fly");ls4(Angle_Flywheel);
//#define yf1h5_nc  tft180_show_string(16,5*Y_px, "duty_fly");ls5(duty_out1);
//#define yf1h6_nc  tft180_show_string(16,6*Y_px, "gyro_x");ls6(values[3]);
//#define yf1h7_nc  tft180_show_string(16,7*Y_px, "X_Zero");ls7(X_Zero);
//
//#define yf1h0_c  //页(ye)-1 高度（high）0  (实时刷新)(no change)
//#define yf1h1_c  ls1(roll);
//#define yf1h2_c  ls2(right_flywheel_encoder_data)
//#define yf1h3_c  ls3(Velocity_flywheel);
//#define yf1h4_c  ls4(Angle_Flywheel);
//#define yf1h5_c  ls5(duty_out1);
//#define yf1h6_c  ls6(values[3]);
//#define yf1h7_c  ls7(X_Zero);
//
//#define opr_yf1h0_add time-=1000  //按下按键时执行的操作 (oprate ye fu1 high0)
//#define opr_yf1h1_add
//#define opr_yf1h2_add
//#define opr_yf1h3_add
//#define opr_yf1h4_add
//#define opr_yf1h5_add
//#define opr_yf1h6_add
//#define opr_yf1h7_add X_Zero += 0.1
//
//#define opr_yf1h0_cut time-=1000  //按下按键w时执行的操作 (oprate ye fu1 high0)
//#define opr_yf1h1_cut
//#define opr_yf1h2_cut
//#define opr_yf1h3_cut
//#define opr_yf1h4_cut
//#define opr_yf1h5_cut
//#define opr_yf1h6_cut
//#define opr_yf1h7_cut X_Zero -= 0.1
//
///*------------------------------------页0，显示一些总的输出参数---------------------------------------*/
//#define y0h0_nc  {tft180_show_string(16, 0*Y_px,"test");ls0(0);}//页（ye）0 高度（high）0  不变(即只是按下按键刷新(no change)
//#define y0h1_nc  {tft180_show_string(16, 1*Y_px,"roll");ls1(roll);}
//#define y0h2_nc  {tft180_show_string(16, 2*Y_px,"pitch");ls2(pitch);}
//#define y0h3_nc  {tft180_show_string(16, 3*Y_px,"yaw");ls3(yaw);}
//#define y0h4_nc  {tft180_show_string(16, 4*Y_px,"motor_duty");ls4(motor_youshua.duty);}
//#define y0h5_nc  {tft180_show_string(16, 5*Y_px,"fly_duty");ls5(duty_out1);}
//#define y0h6_nc  {tft180_show_string(16, 6*Y_px,"motor_target");ls6(target_youshua_speed);}
//#define y0h7_nc  {tft180_show_string(16, 7*Y_px,"fly_target");ls7(target_flywheel_speed);}
//
//#define y0h0_c   //页(ye)-1 高度（high）0  (实时刷新)(change)
//#define y0h1_c   ls1(roll)
//#define y0h2_c   ls2(pitch)
//#define y0h3_c   ls3(yaw)
//#define y0h4_c   ls4(motor_youshua.duty)
//#define y0h5_c   ls5(duty_out1)
//#define y0h6_c   ls6(target_youshua_speed)
//#define y0h7_c   ls7(target_flywheel_speed)
//
//#define opr_y0h0_add  //time-=1000  //按下按键时执行的操作 (oprate ye0 high0)
//#define opr_y0h1_add
//#define opr_y0h2_add
//#define opr_y0h3_add
//#define opr_y0h4_add
//#define opr_y0h5_add
//#define opr_y0h6_add   target_youshua_speed += 20
//#define opr_y0h7_add
//
//#define opr_y0h0_cut  //time-=1000  //按下按键时执行的操作 (oprate ye0 high0)
//#define opr_y0h1_cut
//#define opr_y0h2_cut
//#define opr_y0h3_cut
//#define opr_y0h4_cut
//#define opr_y0h5_cut
//#define opr_y0h6_cut   target_youshua_speed -= 20
//#define opr_y0h7_cut
//
///*--------------------------------------页1，显示小车行进轮参数-----------------------------------------------------*/
//#define y1h0_nc  tft180_show_string(16, 0*Y_px,"page 1");ls0(time);//页（ye）1 高度（high）0  不变(即只是按下按键刷新(no change)
//#define y1h1_nc  tft180_show_string(16, 1*Y_px,"Y_Zero");ls1(Y_Zero);
//#define y1h2_nc  tft180_show_string(16, 2*Y_px,"pitch");ls2(pitch);
//#define y1h3_nc  tft180_show_string(16, 3*Y_px,"encoder");ls3(motor_youshua.encoder_speed);
//#define y1h4_nc  tft180_show_string(16, 4*Y_px,"Velocity");ls4(Velocity_youshua);//速度环输出
//#define y1h5_nc  tft180_show_string(16, 5*Y_px,"duty");ls5(motor_youshua.duty);//直立环duty输出
//#define y1h6_nc  tft180_show_string(16, 6*Y_px,"Y_gyro");ls6(values[4]);
//#define y1h7_nc  tft180_show_string(16, 7*Y_px,"M_jd_p");ls7(motor_balance_KP); //观察上位机调参时数据是否成功传输
//
//#define y1h0_c  //页(ye)-1 高度（high）0  (实时刷新)(change)
//#define y1h1_c  ls1(Y_Zero)
//#define y1h2_c  ls2(pitch)
//#define y1h3_c  ls3(motor_youshua.encoder_speed)
//#define y1h4_c  ls4(Velocity_youshua)
//#define y1h5_c  ls5(motor_youshua.duty)
//#define y1h6_c  ls6(values[4])
//#define y1h7_c  ls7(motor_balance_KP)
//
//#define opr_y1h0_add   //time-=1000  //按下按键时执行的操作 (oprate ye0 high0)
//#define opr_y1h1_add   Y_Zero += 0.1
//#define opr_y1h2_add
//#define opr_y1h3_add
//#define opr_y1h4_add
//#define opr_y1h5_add
//#define opr_y1h6_add
//#define opr_y1h7_add
//
//#define opr_y1h0_cut   //time-=1000  //按下按键时执行的操作 (oprate ye0 high0)
//#define opr_y1h1_cut   Y_Zero -= 0.1
//#define opr_y1h2_cut
//#define opr_y1h3_cut
//#define opr_y1h4_cut
//#define opr_y1h5_cut
//#define opr_y1h6_cut
//#define opr_y1h7_cut
//
///*--------------------------------------页2，显示小车行进轮pid参数-----------------------------------------------------*/
//#define y2h0_nc  tft180_show_string(16, 0*Y_px,"page 2");ls0(time);//页（ye）0 高度（high）0  不变(即只是按下按键刷新(no change)
//#define y2h1_nc  tft180_show_string(16, 1*Y_px,"M_jd_p");ls1(motor_balance_KP);
//#define y2h2_nc  tft180_show_string(16, 2*Y_px,"M_jd_i");ls2(motor_balance_KI);
//#define y2h3_nc  tft180_show_string(16, 3*Y_px,"M_jd_d");ls3(motor_balance_KD);
//#define y2h4_nc  tft180_show_string(16, 4*Y_px,"M_sd_p");ls4(Velocity_Control_KP);
//#define y2h5_nc  tft180_show_string(16, 5*Y_px,"M_sd_i");ls5(Velocity_Control_KI);
//#define y2h6_nc  tft180_show_string(16, 6*Y_px,"Y_Zero");ls6(Y_Zero);
//#define y2h7_nc  tft180_show_string(16, 7*Y_px,"pitch");ls7(pitch);
//
//#define y2h0_c  //页(ye)-1 高度（high）0  (实时刷新)(no change)
//#define y2h1_c  ls0(motor_balance_KP);
//#define y2h2_c  ls2(motor_balance_KI);
//#define y2h3_c  ls3(motor_balance_KD);
//#define y2h4_c  ls4(Velocity_Control_KP);
//#define y2h5_c  ls5(Velocity_Control_KI);
//#define y2h6_c  ls6(Y_Zero);
//#define y2h7_c  ls7(pitch)
//
//#define opr_y2h0_add   time-=1000  //按下按键时执行的操作 (oprate ye0 high0)
//#define opr_y2h1_add   motor_balance_KP += 10
//#define opr_y2h2_add   motor_balance_KI += 1
//#define opr_y2h3_add   motor_balance_KD +=0.1
//#define opr_y2h4_add   Velocity_Control_KP += 0.01
//#define opr_y2h5_add   Velocity_Control_KI += 0.01
//#define opr_y2h6_add   Y_Zero += 0.1
//#define opr_y2h7_add
//#define opr_y2h8_add
//#define opr_y2h9_add
//
//
//#define opr_y2h0_cut //time-=1000  //按下按键时执行的操作 (oprate ye0 high0)
//#define opr_y2h1_cut   motor_balance_KP -= 10
//#define opr_y2h2_cut   motor_balance_KI -= 1
//#define opr_y2h3_cut   motor_balance_KD -=0.1
//#define opr_y2h4_cut   Velocity_Control_KP -= 0.01
//#define opr_y2h5_cut   Velocity_Control_KI -= 0.01
//#define opr_y2h6_cut   Y_Zero -= 0.1
//#define opr_y2h7_cut
//
///*------------------------io口未确定-----------------------------*/
//#define read_key1 gpio_get_level(P21_7)//读取按键io电平
//#define read_key2 gpio_get_level(P20_0)
//#define read_key3 gpio_get_level(P20_2)
//#define read_key4 gpio_get_level(P20_3)
//#define set_key1 gpio_set_level(P23_1,1)//设置按键io电平为高
//#define set_key2 gpio_set_level(P22_0,1)
//#define set_key3 gpio_set_level(P22_1,1)
//#define set_key4 gpio_set_level(P22_2,1)
//#define reset_key1 gpio_set_level(P23_1,0)//设置按键io电平为低
//#define reset_key2 gpio_set_level(P22_0,0)
//#define reset_key3 gpio_set_level(P22_1,0)
//#define reset_key4 gpio_set_level(P22_2,0)
//int key_scan1(void);
//int key_scan2(void);
//int key_scan3(int i);
//extern int flag_test;
//extern int a1;
//extern float k1;
//void lcd_show(void);
//void key_init0(void);





