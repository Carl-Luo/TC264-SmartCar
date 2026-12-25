/*
 * cycle.h
 *
 *  Created on: 2024年3月30日
 *      Author: Lenovo
 */

#ifndef CODE_CYCLE_H_
#define CODE_CYCLE_H_
#include "zf_common_headfile.h"
extern int podao_jishu;
int a ;
int b ;
int c;

//定义左环循迹标志位
enum Flag_e{
    FLAG_0,FLAG_1,FLAG_2,FLAG_3,FLAG_4,FLAG_5,FLAG_6,FLAG_7,
};
extern boolean ispo;
extern enum Flag_e CIRCLE_FLAG_L;
extern enum Flag_e CIRCLE_FLAG_R;
extern enum Flag_e CIRCLE_FLAG_CROSS;
extern servo_flag;
extern int count;

extern int sum_po_flag;
extern float cycle_speed ;
extern uint8 ImageSide[MT9V03X_H][2];
extern boolean banmaxian_biaozhiwei;
extern int BIZHANG_FLAG ;
extern int sum_speed_flag;
void circleFlagCheckR (uint8 highest,uint8 data_stastics_l);
void circleR(uint8 highest,uint8 data_stastics_l);
void circleFlagCheckL (uint8 highest,uint8 data_stastics_r);
void circleL(uint8 highest,uint8 data_stastics_r);
void crossFlagCheck(uint8 hightest);
void cross(void);
extern int RDp,LDp,RUp,LUp;
void banmaxian(void);
void Bizhang_Right(void);
float abs_float_lai(float x);
int Find_Right_Down_Point(int start, int end);//找右下角点，返回值是角点所在的行数
int Find_Left_Up_Point (int start, int end);    //找左上角点，返回值是角点所在的行数
int Find_Left_Down_Point (int start, int end);    //找左下角点，返回值是角点所在的行数
int Find_Right_Up_Point(int start, int end);//找右上角点，返回值是角点所在的行数
int Monotonicity_Change_Right(int start,int end);//右单调性改变，返回值是单调性改变点所在的行数
int Monotonicity_Change_Right_early (int start, int end) ;
int Monotonicity_Change_Left(int start,int end);//左单调性改变，返回值是单调性改变点所在的
int Monotonicity_Change_Left_early (int start, int end);
int lostRightLine (int end, int start);// 右边界丢线情况
int lostLeftLine (int end, int start);// 左边界丢线情况
//void banmaxian(int start_point, int end_point);// 斑马线检测
void BMX(void);
void judge_some_on();
void isPo(void);
extern boolean banma;
#endif /* CODE_CYCLE_H_ */
