
#include "cycle.h"
//-------------------------------------------------------------------------------------------------------------------
//  函数功能：识别右环岛拐点下右线斜率
//  参数：void
//  返回值：uint8 slope(斜率)
//-------------------------------------------------------------------------------------------------------------------
//int huandao_slope(void){
//  static int error_flag=0;
//  int error_time=5;
//  int corner_y=Find_Right_Down_Point(MT9V03X_H-1, 10 );
//  int corner_x=rightline[corner_y];
//
//    if(corner_y!=0){
//        error_flag++;
//    }
//    else{
//        error_flag=0;
//    }
//    if(error_flag>=error_time){//连续5次判断拐点存在
//
//           int point_y=(corner_y+MT9V03X_H-1)/2;
//           if(abs(abs(rightline[corner_y]-rightline[point_y])-abs(rightline[MT9V03X_H-1]-rightline[point_y]))<5){//横坐标差之差小于阙值5（可调）
//               int piont_x=rightline[point_y];
//               return slope=(point_y-corner_y)/(piont_x-corner_x);
//           }
//           else{
//               return slope;
//           }
//    }
//    else{
//        return slope;
//    }
//}
//元素进行标志位
boolean some_is_on = 0;
boolean l_cycle_is_on = 0;
boolean r_cycle_is_on = 0;
boolean ramp_is_on = 0;
boolean cross_is_on = 0;


float cycle_speed = 14;
int po_speed = 20;

void judge_some_on(){
    if(l_cycle_is_on||r_cycle_is_on||ramp_is_on||cross_is_on){
        some_is_on=1;
    }
    else{
        some_is_on=0;
    }
}
int time = 0;
int judgeRight;
int judgeLeft;
int continuityLeft;
int lostLineR;
int lostLineL;
int judgeRarc;
int judgeLarc;
int num = 0;
int alreadysao=0;
int servo_flag = 1;
int sum_speed_flag = 0;
int sum_po_flag = 0;

enum Flag_e CIRCLE_FLAG_R=FLAG_0;//右环岛标志位

float abs_float_lai(float x){
    if(x<0)x=-x;
    return x;
}
/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别右环岛标志位
  @param     void
  @return    void
  Sample     circleFlagCheckR();
  @note      flag2 :环岛状态2(1 :标志位激活，寻左线（准备入环）; 0：标志位未激活)
             flag3 :环岛状态3(1 :标志位激活，寻右线（开始入环）; 0：标志位未激活)
             flag4 :环岛状态4(1 :标志位激活，寻中线（入环）; 0：标志位未激活)
             flag5 :环岛状态5(1 :标志位激活，寻右线（准备出环）; 0：标志位未激活)
             flag6 :环岛状态6(1 :标志位激活，寻左线（出环） ;0：标志位未激活)
             flag7 :环岛状态7(1 :标志位激活，寻中线（离开环岛元素，环岛结束）; 0：标志位未激活)（需在外部将flag1-7清零）
-------------------------------------------------------------------------------------------------------------------*/
void circleFlagCheckR (uint8 highest,uint8 data_stastics_l)
{
    uint8 guaiyou = 0;
    int shang_dian = ImageSide[3][0];
    judgeRight= Monotonicity_Change_Right(120, 60);//判断右边界范围内是否有单调突变点，有则judgeRight != 0
    judgeLeft=Monotonicity_Change_Left(120,20);
    lostLineL=lostLeftLine(58, 68);
    lostLineR=lostRightLine(40,60);
    judgeLarc =RoundaboutGetArc(ImageSide,1,3,&guaiyou);
//    tft180_show_int(0, 42, judgeLeft, 3);
//    tft180_show_int(0, 60, judgeRight, 3);
//    tft180_show_int(0, 80, lostLineL, 3);
//    tft180_show_int(0, 100, lostLineR, 3);
    if (CIRCLE_FLAG_L==FLAG_0&&CIRCLE_FLAG_R==FLAG_0&&CIRCLE_FLAG_CROSS==FLAG_0&&BIZHANG_FLAG==0)
    {

        if (judgeRight != 0&&lostLineL==0&&judgeLeft==0&&highest<=1&& shang_dian<=70&&data_stastics_l>=120&&judgeLarc ==0)
        {
            if(lostLineR=lostRightLine(judgeRight-15,judgeRight-5)==1)time++;

        }
        else
        {
            time = 0;
        }
        if (time == 1)
        {
            CIRCLE_FLAG_R=FLAG_2; //如果判断左连续，右边下角有单调性变换连续五个点，进入环岛状态2寻左线
            pix_per_meter = 20;
            time = 0;
        }
    }
    if (CIRCLE_FLAG_R==FLAG_1)
    {

        //进入状态1，判断是否进入状态2（入环前准备阶段）保持寻左线

        lostLineR = lostRightLine(20, 10);
        //tft180_show_int(0, 32, lostLineR, 3);
        judgeRight = Monotonicity_Change_Right(100, 20);
        if (lostLineR == 1 && judgeRight != 0)
        {
            time++;
        }
        else
        {
          time=0;
        }
        if (time == 1)
        {
            CIRCLE_FLAG_R=FLAG_2;//进入状态2寻左线（准备入环）
            pix_per_meter = 35;
            time = 0;
        }
    }
    if (CIRCLE_FLAG_R==FLAG_2)
    {

//        Target_L = 0;
//        Target_R = 0;
        lostLineR=lostRightLine(78,54);
        judgeRight= Monotonicity_Change_Right(70, 10);//判断右边界范围内是否有单调突变点，有则judgeRight != 0
 //       lostLineR = lostRightLine(20, 3);
 //       int lostLineR2 =lostRightLine(30,21);
//        if (lostLineR == 1&&lostLineR2==0)
//        {
//            time++;
//        }
//        else
//        {
//          time=0;
//        }
     //   tft180_show_int(60,0,judgeRight,5);
     //   if(judgeRight!=0&&alreadysao==0){
//            servo_flag=0;
            sum_speed_flag=1;
//            pwm_set_duty(S_MOTOR_PIN,duty_servo_init);
    //        alreadysao=1;
    //    }
    //    if(alreadysao==1){
    //        pwm_set_duty(S_MOTOR_PIN,duty_servo_init-50);
    //        caculate_right();
    //    }
//        tft180_show_int(78,0,servo_flag,5);
//        tft180_show_int(96,0,sum_speed_flag,5);
//        tft180_show_int(96,30,alreadysao,5);
       // tft180_show_int(96,60,sum_right,5);
        if (lostLineR==1&&judgeRight!=0&&sum_right>=400)
        {
            CIRCLE_FLAG_R=FLAG_3; //进入状态3（开始入环）开始寻右线
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;


            pix_per_meter =27;
            time = 0;
        }
    }
    if(CIRCLE_FLAG_R==FLAG_3){
        //judgeLeft= Find_Left_Up_Point(80, 50);//判断左上角内是否有单调突变点，有则judgeRight != 0

//        lostLineL = lostLeftLine(110,10);
//        lostLineR =lostRightLine(30, 5);
//        int lostLineR2 =lostRightLine(120, 110);
        //judgeLeft != 0
        servo_flag=0;
        sum_speed_flag=1;

      //  caculate_right();
//        if ( (l_border[3]-l_border[125])>80&&lostLineL==0&&lostLineR==1&&lostLineR2==0)
//                {
//                    time++;
//                }
//                else
//                {
//                    time = 0;
//                }
//                if (time == 2)
//                {
//                    CIRCLE_FLAG_R=FLAG_4; //如果判断左边有单调性变换连续五个点，进入环岛状态4寻中线
//                    time = 0;
//                    pix_per_meter=20;
//                }
            //  tft180_show_int(96,60,sum_right,5);
              if (sum_right>=100)        pwm_set_duty(S_MOTOR_PIN,duty_servo_init-30);
        if (sum_right>=670)
        {
            CIRCLE_FLAG_R=FLAG_4;
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;
            Mid = 155;
            alreadysao=0;
            pix_per_meter =20;
            time = 0;
        }
    }
    if(CIRCLE_FLAG_R==FLAG_4){
        //lostLineL=lostLeftLine(30, 40);

      ROAD_END_ROW = 70;
        judgeLeft = RoundaboutGetArc(ImageSide,1,3,&guaiyou);

       // judgeLeft=Monotonicity_Change_Left(90, 50);
      //  judgeLeft= Find_Left_Down_Point(70, 40);//判断左下角内是否有单调突变点，有则judgeRight != 0
           if (judgeLeft!=0)
                   {
                       time++;
                   }
                   else
                   {
                       time = 0;
                   }
                   if (time == 1)
                   {
                       CIRCLE_FLAG_R=FLAG_5; //如果判断左边有单调性变换连续五个点，进入环岛状态5寻右线
                       pix_per_meter=24;
                       time = 0;
                       ROAD_END_ROW = 10;
                   }
    }
    if(CIRCLE_FLAG_R==FLAG_5){
//            judgeRight= Find_Right_Up_Point(60, 40);//判断右上角内是否有单调突变点，有则judgeRight != 0
            //lostLineL = lostLeftLine(15, 25);
            //lostLineR = lostRightLine(40, 20);
//              if (lostLineL==0 && l_border[2]>75 && l_border[2]<95)
//                      {
//                          time++;
//                      }
//                      else
//                      {
//                          time = 0;
//                      }
//                      if (time == 4)
//                      {
//                          CIRCLE_FLAG_R=FLAG_6;
//                          time = 0;
//                      }
        servo_flag=0;
        sum_speed_flag=1;
        pwm_set_duty(S_MOTOR_PIN,duty_servo_init-30);
    //    caculate_right();
        if (sum_right>=400)
        {
            CIRCLE_FLAG_R=FLAG_6;
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;

            alreadysao=0;
            pix_per_meter =25;
            time = 0;
        }
           }
    if(CIRCLE_FLAG_R==FLAG_6){
//               judgeRight= Find_Right_Up_Point(110, 80);//判断右上角内是否有单调突变点，有则judgeRight != 0
//                 if (judgeRight != 0 )
//                         {
//                             time++;
//                         }
//                         else
//                         {
//                             time = 0;
//                         }
//                         if (time == 1)
//                         {
//                             CIRCLE_FLAG_R=FLAG_7;
//                             time = 0;
//                         }

        sum_speed_flag=1;
    //    pwm_set_duty(S_MOTOR_PIN,duty_servo_init-30);
    //    caculate_right();
        if (sum_right>=550)
        {
            CIRCLE_FLAG_R=FLAG_7;
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;

            r_cycle_is_on = 0;
            pix_per_meter =20;
            time = 0;
        }
             }
}


/*-------------------------------------------------------------------------------------------------------------------
  @brief     右环岛操作函数
  @param     void
  @return    void
  Sample     circleR();
  @note      flag7状态结束后将flag1-7清零
-------------------------------------------------------------------------------------------------------------------*/
void circleR(uint8 highest,uint8 data_stastics_r){
    circleFlagCheckR( highest,data_stastics_r);
    tft180_show_int(0, 16, CIRCLE_FLAG_R, 3);
    if(CIRCLE_FLAG_R==FLAG_2){
        choose_tracktype(TRACK_LEFT);                   //寻左线
    }
    else if(CIRCLE_FLAG_R==FLAG_3){
        choose_tracktype(TRACK_RIGHT);                  //寻右线
    }
    else if(CIRCLE_FLAG_R==FLAG_4){
        choose_tracktype(TRACK_MID);                   //寻中线
    }
    else if(CIRCLE_FLAG_R==FLAG_5){
        choose_tracktype(TRACK_RIGHT);                    //寻右线
    }
    else if(CIRCLE_FLAG_R==FLAG_6){
           choose_tracktype(TRACK_LEFT);                    //寻左线
    }
    else if(CIRCLE_FLAG_R==FLAG_7){
           choose_tracktype(TRACK_MID);                    //寻中线
           CIRCLE_FLAG_R=FLAG_0;
    }
}


enum Flag_e CIRCLE_FLAG_L=FLAG_0;//左环岛标志位
/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别左环岛标志位
  @param     void
  @return    void
  Sample     circleFlagCheckL();
  @note      flag2 :环岛状态2(1 :标志位激活，寻左线（准备入环）; 0：标志位未激活)
             flag3 :环岛状态3(1 :标志位激活，寻右线（开始入环）; 0：标志位未激活)
             flag4 :环岛状态4(1 :标志位激活，寻中线（入环）; 0：标志位未激活)
             flag5 :环岛状态5(1 :标志位激活，寻右线（准备出环）; 0：标志位未激活)
             flag6 :环岛状态6(1 :标志位激活，寻左线（出环） ;0：标志位未激活)
             flag7 :环岛状态7(1 :标志位激活，寻中线（离开环岛元素，环岛结束）; 0：标志位未激活)（需在外部将flag1-7清零）
-------------------------------------------------------------------------------------------------------------------*/
void circleFlagCheckL (uint8 highest,uint8 data_stastics_r)
{
    uint8 guaiyou = 0;
    int shang_dian = ImageSide[3][1];
    judgeLeft= Monotonicity_Change_Left(120, 60);//判断右边界范围内是否有单调突变点，有则judgeRight != 0
    judgeRight=Monotonicity_Change_Right(120,20);
    lostLineR=lostRightLine(58, 68);
    lostLineL=lostLeftLine(40,60);
    judgeRarc = RoundaboutGetArc(ImageSide,2,3,&guaiyou);
//    tft180_show_int(100, 42, judgeRight, 3);
//    tft180_show_int(100, 60, judgeLeft, 3);
//    tft180_show_int(100, 80, lostLineR, 3);
//    tft180_show_int(100, 100, lostLineL, 3);
    if (CIRCLE_FLAG_L==FLAG_0&&CIRCLE_FLAG_R==FLAG_0&&CIRCLE_FLAG_CROSS==FLAG_0&&BIZHANG_FLAG==0)
    {

        if (judgeLeft != 0&&lostLineR==0&&judgeRight==0&& highest<=1 && shang_dian>=90 &&data_stastics_r>=120&&judgeRarc ==0)
        {
            if(lostLineL=lostLeftLine(judgeLeft-15,judgeLeft-5)==1)time++;

        }
        else
        {
            time = 0;
        }
        if (time == 1)
        {
            CIRCLE_FLAG_L=FLAG_2; //如果判断左连续，右边下角有单调性变换连续五个点，进入环岛状态2寻左线
            pix_per_meter = 25;
            time = 0;
        }
    }
    if (CIRCLE_FLAG_L==FLAG_1)
    {

        //进入状态1，判断是否进入状态2（入环前准备阶段）保持寻左线

        lostLineR = lostRightLine(20, 10);
        //tft180_show_int(0, 32, lostLineR, 3);
        judgeRight = Monotonicity_Change_Right(100, 20);
        if (lostLineR == 1 && judgeRight != 0)
        {
            time++;
        }
        else
        {
          time=0;
        }
        if (time == 1)
        {
            CIRCLE_FLAG_L=FLAG_2;//进入状态2寻左线（准备入环）
            pix_per_meter = 35;
            time = 0;
        }
    }
    if (CIRCLE_FLAG_L==FLAG_2)
    {
//        Target_L = 0;
//        Target_R = 0;
        lostLineL=lostLeftLine(78,64);
        judgeLeft= Monotonicity_Change_Left(70, 20);//判断右边界范围内是否有单调突变点，有则judgeRight != 0
 //       lostLineR = lostRightLine(20, 3);
 //       int lostLineR2 =lostRightLine(30,21);
//        if (lostLineR == 1&&lostLineR2==0)
//        {
//            time++;
//        }
//        else
//        {
//          time=0;
//        }
     //   tft180_show_int(60,0,judgeRight,5);
     //   if(judgeRight!=0&&alreadysao==0){
//            servo_flag=0;
            sum_speed_flag=1;
//            pwm_set_duty(S_MOTOR_PIN,duty_servo_init);
    //        alreadysao=1;
    //    }
    //    if(alreadysao==1){
    //        pwm_set_duty(S_MOTOR_PIN,duty_servo_init-50);
    //        caculate_right();
    //    }
//        tft180_show_int(78,0,servo_flag,5);
//        tft180_show_int(96,0,sum_speed_flag,5);
//        tft180_show_int(96,30,alreadysao,5);
       // tft180_show_int(96,60,sum_right,5);
        if (lostLineL==1&&judgeLeft!=0&&sum_left>=400)
        {
            CIRCLE_FLAG_L=FLAG_3; //进入状态3（开始入环）开始寻右线
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;


            pix_per_meter =25;
            time = 0;
        }
    }
    if(CIRCLE_FLAG_L==FLAG_3){
        //judgeLeft= Find_Left_Up_Point(80, 50);//判断左上角内是否有单调突变点，有则judgeRight != 0

//        lostLineL = lostLeftLine(110,10);
//        lostLineR =lostRightLine(30, 5);
//        int lostLineR2 =lostRightLine(120, 110);
        //judgeLeft != 0
        servo_flag=0;
        sum_speed_flag=1;

      //  caculate_right();
//        if ( (l_border[3]-l_border[125])>80&&lostLineL==0&&lostLineR==1&&lostLineR2==0)
//                {
//                    time++;
//                }
//                else
//                {
//                    time = 0;
//                }
//                if (time == 2)
//                {
//                    CIRCLE_FLAG_R=FLAG_4; //如果判断左边有单调性变换连续五个点，进入环岛状态4寻中线
//                    time = 0;
//                    pix_per_meter=20;
//                }
              //tft180_show_int(96,60,sum_left,5);
              if (sum_left>=50)        pwm_set_duty(S_MOTOR_PIN,duty_servo_init+33);
        if (sum_left>=600)
        {
            CIRCLE_FLAG_L=FLAG_4;
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;
            Mid = 5;
            alreadysao=0;
            pix_per_meter =30;
            time = 0;
        }
    }
    if(CIRCLE_FLAG_L==FLAG_4){
        //lostLineL=lostLeftLine(30, 40);

     ROAD_END_ROW = 70;
        judgeRight = RoundaboutGetArc(ImageSide,2,3,&guaiyou);
        //judgeRight=Monotonicity_Change_Right(110, 50);
      //  judgeLeft= Find_Left_Down_Point(70, 40);//判断左下角内是否有单调突变点，有则judgeRight != 0
           if (judgeRight!=0)
                   {
                       time++;
                   }
                   else
                   {
                       time = 0;
                   }
                   if (time == 1)
                   {
                       CIRCLE_FLAG_L=FLAG_5; //如果判断左边有单调性变换连续五个点，进入环岛状态5寻右线
                       pix_per_meter=24;
                       time = 0;
                       ROAD_END_ROW = 10;
                   }
    }
    if(CIRCLE_FLAG_L==FLAG_5){
//            judgeRight= Find_Right_Up_Point(60, 40);//判断右上角内是否有单调突变点，有则judgeRight != 0
            //lostLineL = lostLeftLine(15, 25);
            //lostLineR = lostRightLine(40, 20);
//              if (lostLineL==0 && l_border[2]>75 && l_border[2]<95)
//                      {
//                          time++;
//                      }
//                      else
//                      {
//                          time = 0;
//                      }
//                      if (time == 4)
//                      {
//                          CIRCLE_FLAG_R=FLAG_6;
//                          time = 0;
//                      }
        servo_flag=0;
        sum_speed_flag=1;
        pwm_set_duty(S_MOTOR_PIN,duty_servo_init+33);
    //    caculate_right();
        if (sum_left>=500)
        {
            CIRCLE_FLAG_L=FLAG_6;
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;

            alreadysao=0;
            pix_per_meter =25;
            time = 0;
        }
           }
    if(CIRCLE_FLAG_L==FLAG_6){
//               judgeRight= Find_Right_Up_Point(110, 80);//判断右上角内是否有单调突变点，有则judgeRight != 0
//                 if (judgeRight != 0 )
//                         {
//                             time++;
//                         }
//                         else
//                         {
//                             time = 0;
//                         }
//                         if (time == 1)
//                         {
//                             CIRCLE_FLAG_R=FLAG_7;
//                             time = 0;
//                         }

        sum_speed_flag=1;
    //    pwm_set_duty(S_MOTOR_PIN,duty_servo_init-30);
    //    caculate_right();
        if (sum_left>=550)
        {
            CIRCLE_FLAG_L=FLAG_7;
            sum_right=0;
            sum_left=0;
            servo_flag=1;
            sum_speed_flag=0;

            r_cycle_is_on = 0;
            pix_per_meter =20;
            time = 0;
        }
             }
}



/*-------------------------------------------------------------------------------------------------------------------
  @brief     左环岛操作函数
  @param     void
  @return    void
  Sample     circleL();
  @note      flag7状态结束后将flag1-7清零
-------------------------------------------------------------------------------------------------------------------*/
void circleL(uint8 highest,uint8 data_stastics_r){
    circleFlagCheckL(highest,data_stastics_r);
   // tft180_show_int(50, 32, CIRCLE_FLAG_L, 3);
    if(CIRCLE_FLAG_L==FLAG_2){
        choose_tracktype(TRACK_RIGHT);                   //寻右线
    }
    else if(CIRCLE_FLAG_L==FLAG_3){
        choose_tracktype(TRACK_LEFT);                  //寻左线
    }
    else if(CIRCLE_FLAG_L==FLAG_4){
        choose_tracktype(TRACK_RIGHT);                   //寻中线
    }
    else if(CIRCLE_FLAG_L==FLAG_5){
        choose_tracktype(TRACK_LEFT);                    //寻左线
    }
    else if(CIRCLE_FLAG_L==FLAG_6){
        choose_tracktype(TRACK_RIGHT);                    //寻右线
    }
    else if(CIRCLE_FLAG_L==FLAG_7){
        choose_tracktype(TRACK_MID);                    //寻中线
           CIRCLE_FLAG_L=FLAG_0;
    }
}


enum Flag_e CIRCLE_FLAG_CROSS=FLAG_0;//十字标志位
/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别正十字标志位
  @param     void
  @return    void
  Sample     crossFlagCheck();
  @note
-------------------------------------------------------------------------------------------------------------------*/
int RDp,LDp,RUp,LUp;
void crossFlagCheck(uint8 hightest){
    if(CIRCLE_FLAG_L==FLAG_0&&CIRCLE_FLAG_R==FLAG_0&&CIRCLE_FLAG_CROSS==FLAG_0&&BIZHANG_FLAG==0){
        //需要考虑能不能看到四个拐点，如果不能，缩减条件
        //建议使用补线
//        &&!=0&&Find_Right_Down_Point(100,70)!=0&&lostLeftLine(80,40)==1&&lostRightLine(80,40)==1


        RDp = Monotonicity_Change_Right(100,30);
        LDp = Monotonicity_Change_Left(100,40);
       // if(RDp!=0&& ldd==1) time++;
        if(RDp!=0&& LDp!=0 && ImageSide[3][1]>20 && ImageSide[3][0]<130 && ImageSide[3][0]>30 && ImageSide[3][1]<130  && hightest<=1) {
            int ldd = lostLeftLine(LDp-15,LDp-5);
            int rdd = lostRightLine(RDp-30,RDp-20);
            tft180_show_int(120,54,ldd,3);
            tft180_show_int(120,72,rdd,3);
            if(ldd==1&&rdd==1)time++;
        }
        else if(RDp!=0&& LDp==0 && ImageSide[RDp][1]>80 && ImageSide[LDp][0]<80&&ImageSide[3][1]>50 && ImageSide[3][0]<130  &&lostLeftLine(78,64)==1 && abs(ImageSide[3][0]-ImageSide[3][1])>=20 && hightest<=1) {
            if( lostRightLine(RDp-30,RDp-20))time++;
        }
            if(time==1){
                CIRCLE_FLAG_CROSS=FLAG_1;
                time=0;
            }
        }

        if(CIRCLE_FLAG_CROSS==FLAG_1){

            RDp = Monotonicity_Change_Right(100,30);    //y值 要补0—y
            LDp = Monotonicity_Change_Left(100,30);
            if(RDp!=0){
                ImageAddingLine(ImageSide, 2, ImageSide[RDp][1], 0, ImageSide[RDp][1], RDp);
            }
            if(RDp!=0&&LDp!=0){
                ImageAddingLine(ImageSide, 2, ImageSide[RDp][1], 0, ImageSide[RDp][1], RDp);
                ImageAddingLine(ImageSide, 1, ImageSide[LDp][0], 0, ImageSide[LDp][0], LDp);

            }
            sum_speed_flag=1;

            if(sum_right>=600){
              CIRCLE_FLAG_CROSS=0;
              sum_right=0;
              sum_speed_flag=0;
            }
            if(lostLeftLine(90,120)==1&&lostRightLine(90,120)==1) time++;
            if(time==3){
                        CIRCLE_FLAG_CROSS=FLAG_2;
                        sum_right=0;
                            sum_speed_flag=0;
                        time=0;
             }
        }

        if(CIRCLE_FLAG_CROSS==FLAG_2){
            Target_L=0;
            Target_R=0;
            RUp = Find_Right_Up_Point(110,10);
            LUp = Find_Left_Up_Point(110,10);
            if(RUp!=0&&LUp!=0){
                ImageAddingLine(ImageSide, 2, ImageSide[RUp][1], RUp, ImageSide[RUp][1], 126);
                ImageAddingLine(ImageSide, 1, ImageSide[LUp][0], LUp, ImageSide[LUp][0], 126);
            }
            if(RUp!=0) ImageAddingLine(ImageSide, 2, ImageSide[RUp][1], RUp, ImageSide[RUp][1], 126);
            if(LUp!=0) ImageAddingLine(ImageSide, 1, ImageSide[LUp][0], LUp, ImageSide[LUp][0], 126);

            sum_speed_flag=1;

            if(sum_right>=600){
              CIRCLE_FLAG_CROSS=0;
              sum_right=0;
              sum_speed_flag=0;
            }
        }

}

/*-------------------------------------------------------------------------------------------------------------------
  @brief     正十字操作函数
  @param     void
  @return    void
  Sample     cross();
  @note
-------------------------------------------------------------------------------------------------------------------*/
void cross(void){


}




/*-------------------------------------------------------------------------------------------------------------------
 @brief     左下角点检测
 @param     起始点，终止点（屏幕图像最下面开始处是MT9V03X_H行）
 @return    返回角点所在的行数，找不到返回0
 Sample     Find_Right_Down_Point(int start,int end);
 @note      角点检测阈值可根据实际值更改
 -------------------------------------------------------------------------------------------------------------------*/
int Find_Left_Down_Point (int start, int end)    //找左下角点，返回值是角点所在的行数
{
    int i, t;
        int left_down_line = 0;
//        if (MT9V03X_H - leftline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有拐点判断的意义    八邻域中不需要这个
//            return left_down_line;
        if (start < end)
        {
            t = start;
            start = end;
            end = t;
        }
        if (start >= MT9V03X_H - 1 - 5)    //下面5行数据不稳定，不能作为边界点来判断，舍弃
            start = MT9V03X_H - 1 - 5;
        if (end <= 5)                      //上面5行数据不稳定，不能作为边界点来判断，舍弃
            end = 5;
        for (i = start; i >= end; i--)
        {
            if (left_down_line == 0&&    //只找第一个符合条件的点
                    abs(ImageSide[i][0] - ImageSide[i + 1][0]) <= 5&&    //角点的阈值可以更改
                    abs(ImageSide[i + 1][0] - ImageSide[i + 2][0]) <= 5 &&
                    abs(ImageSide[i + 2][0] - ImageSide[i + 3][0]) <= 5 && (ImageSide[i][0] - ImageSide[i - 2][0]) >= 5
                    && (ImageSide[i][0] - ImageSide[i - 3][0]) >= 10 && (ImageSide[i][0] - ImageSide[i - 4][0]) >= 10)
            {
                left_down_line = i;    //获取行数即可
                break;
            }
        }
        return left_down_line;
}

/*-------------------------------------------------------------------------------------------------------------------
 @brief     右下角点检测
 @param     起始点，终止点（屏幕图像最下面开始处是MT9V03X_H行）
 @return    返回角点所在的行数，找不到返回0
 Sample     Find_Right_Down_Point(int start,int end);
 @note      角点检测阈值可根据实际值更改
 -------------------------------------------------------------------------------------------------------------------*/
int Find_Right_Down_Point (int start, int end)    //找右下角点，返回值是角点所在的行数
{
    int i, t;
    int right_down_line = 0;
//    if (MT9V03X_H - rightline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有拐点判断的意义
//        return right_down_line;
    if (start < end)
    {
        t = start;
        start = end;
        end = t;
    }
    if (start >= MT9V03X_H - 1 - 5)    //下面5行数据不稳定，不能作为边界点来判断，舍弃
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    for (i = start; i >= end; i--)
    {
        if (right_down_line == 0&&    //只找第一个符合条件的点
                abs(ImageSide[i][1] - ImageSide[i + 1][1]) <= 5&&    //角点的阈值可以更改
                abs(ImageSide[i + 1][1] - ImageSide[i + 2][1]) <= 5 &&
                abs(ImageSide[i + 2][1] - ImageSide[i + 3][1]) <= 5 && (ImageSide[i][1] - ImageSide[i - 2][1]) <= -5
                && (ImageSide[i][1] - ImageSide[i - 3][1]) <= -10 && (ImageSide[i][1] - ImageSide[i - 4][1]) <= -10)
        {
            right_down_line = i;    //获取行数即可
            break;
        }
    }
    return right_down_line;
}

/*-------------------------------------------------------------------------------------------------------------------
 @brief     左上角点检测
 @param     起始点，终止点（屏幕图像最下面开始处是MT9V03X_H行）
 @return    返回角点所在的行数，找不到返回0
 Sample     Find_Left_Down_Point(int start,int end);
 @note      角点检测阈值可根据实际值更改
 -------------------------------------------------------------------------------------------------------------------*/
int Find_Left_Up_Point (int start, int end)    //找左上角点，返回值是角点所在的行数
{
    int i, t;
    int left_down_line = 0;
//    if (MT9V03X_H - leftline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有拐点判断的意义
//        return left_down_line;
    if (start < end)
    {
        t = start;
        start = end;
        end = t;
    }
    if (start >= MT9V03X_H - 1 - 5)    //下面5行数据不稳定，不能作为边界点来判断，舍弃
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    for (i = start; i >= end; i--)
    {
        if (left_down_line == 0&&    //只找第一个符合条件的点
                abs(ImageSide[i][0] - ImageSide[i - 1][0]) <= 5&&    //角点的阈值可以更改
                abs(ImageSide[i - 1][0] - ImageSide[i - 2][0]) <= 5 &&
                abs(ImageSide[i - 2][0] - ImageSide[i - 3][0]) <= 5 && (ImageSide[i][0] - ImageSide[i + 2][0]) >= 5
                && (ImageSide[i][0] - ImageSide[i + 3][0]) >= 10 && (ImageSide[i][0] - ImageSide[i + 4][0]) >= 10)
        {
            left_down_line = i;    //获取行数即可
            break;
        }
    }
    return left_down_line;
}

/*-------------------------------------------------------------------------------------------------------------------
 @brief     右上角点检测
 @param     起始点，终止点（屏幕图像最下面开始处是MT9V03X_H行）
 @return    返回角点所在的行数，找不到返回0
 Sample     Find_Right_Up_Point(int start,int end);
 @note      角点检测阈值可根据实际值更改
 -------------------------------------------------------------------------------------------------------------------*/
int Find_Right_Up_Point (int start, int end)    //找右上角点，返回值是角点所在的行数
{
    int i, t;
    int right_up_line = 0;
//    if (MT9V03X_H - rightline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有拐点判断的意义
//        return right_up_line;
    if (start < end)
    {
        t = start;
        start = end;
        end = t;
    }
    if (start >= MT9V03X_H - 1 - 5)    //下面5行数据不稳定，不能作为边界点来判断，舍弃
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    for (i = end; i <= start; i++)
    {
        if (right_up_line == 0 &&    //只找第一个符合条件的点
                (ImageSide[i][1] - ImageSide[i + 2][1]) <= -5 &&    //角点的阈值可以更改
                (ImageSide[i][1] - ImageSide[i + 3][1]) <= -10 && (ImageSide[i][1] - ImageSide[i + 4][1]) <= -10 &&
                abs(ImageSide[i][1] - ImageSide[i - 1][1]) <= 5 &&
                abs(ImageSide[i-1][1] - ImageSide[i - 2][1]) <= 5 &&
                abs(ImageSide[i-2][1] - ImageSide[i - 3][1]) <= 5)
        {
            right_up_line = i;    //获取行数即可
            break;
        }
    }
    return right_up_line;
}

/*-------------------------------------------------------------------------------------------------------------------
 @brief     右边单调性突变检测
 @param     起始点，终止行
 @return    点所在的行数，找不到返回0
 Sample     Monotonicity_Change_Right (int start, int end) ;
 @note      前5后5它最大（最小），那他就是角点
 -------------------------------------------------------------------------------------------------------------------*/
int Monotonicity_Change_Right (int start, int end)    //单调性改变，返回值是单调性改变点所在的行数
{
    int i;
    int thred1 = 4;
    int thred2 = 1;
    int monotonicity_change_line = 0;

//    if (MT9V03X_H - rightline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有单调性判断的意义
//        return monotonicity_change_line;
    if (start >= MT9V03X_H - 1 - 5)    //数组越界保护
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    if (start <= end)
        return monotonicity_change_line;
    for (i = start; i >= end; i--)    //会读取前5后5数据，所以前面对输入范围有要求
    {
        if (abs_float_lai(ImageSide[i][1]-ImageSide[i-1][1])>=thred1||
                abs_float_lai(ImageSide[i-1][1]-ImageSide[i-2][1])>=thred1||
                abs_float_lai(ImageSide[i-2][1]-ImageSide[i-3][1])>=thred1||
                abs_float_lai(ImageSide[i-3][1]-ImageSide[i-4][1])>=thred1||
                abs_float_lai(ImageSide[i-4][1]-ImageSide[i-5][1])>=thred1)
        {
            if(abs_float_lai(ImageSide[i+2][1]-ImageSide[i+1][1])<=thred2&&
                    abs_float_lai(ImageSide[i+3][1]-ImageSide[i+2][1])<=thred2&&
                    abs_float_lai(ImageSide[i+4][1]-ImageSide[i+3][1])<=thred2&&
                    abs_float_lai(ImageSide[i+5][1]-ImageSide[i+4][1])<=thred2
                    ){
                monotonicity_change_line = i;
                break;
            }
        }

        if(ImageSide[i][1]<ImageSide[i-1][1] &&
           ImageSide[i-1][1]<ImageSide[i-2][1] &&
           ImageSide[i-3][1]<ImageSide[i-4][1] &&
           ImageSide[i-4][1]<ImageSide[i-5][1] &&
           ImageSide[i+1][1]>ImageSide[i][1] &&
           ImageSide[i+2][1]>ImageSide[i+1][1] &&
           ImageSide[i+3][1]>ImageSide[i+2][1] &&
           ImageSide[i+4][1]>ImageSide[i+3][1] &&
           ImageSide[i+5][1]>ImageSide[i+4][1] )
        {
            monotonicity_change_line = i;
            break;
        }

        if (ImageSide[i][1] == ImageSide[i + 5][1] && ImageSide[i][1] == ImageSide[i - 5][1] && ImageSide[i][1] == ImageSide[i + 4][1]
                && ImageSide[i][1] == ImageSide[i - 4][1] && ImageSide[i][1] == ImageSide[i + 3][1]
                && ImageSide[i][1] == ImageSide[i - 3][1] && ImageSide[i][1] == ImageSide[i + 2][1]
                && ImageSide[i][1] == ImageSide[i - 2][1] && ImageSide[i][1] == ImageSide[i + 1][1]
                && ImageSide[i][1] == ImageSide[i - 1][1])
        {    //一堆数据一样，显然不能作为单调转折点
            continue;
        }
//        else if (ImageSide[i][1] < ImageSide[i + 5][1] && ImageSide[i][1] < ImageSide[i - 5][1] && ImageSide[i][1] < ImageSide[i + 4][1]
//                && ImageSide[i][1] < ImageSide[i - 4][1] && ImageSide[i][1] <= ImageSide[i + 3][1]
//                && ImageSide[i][1] <= ImageSide[i - 3][1] && ImageSide[i][1] <= ImageSide[i + 2][1]
//                && ImageSide[i][1] <= ImageSide[i - 2][1] && ImageSide[i][1] <= ImageSide[i + 1][1]
//                && ImageSide[i][1] <= ImageSide[i - 1][1])
//        {    //就很暴力，这个数据是在前5，后5中最大的，那就是单调突变点
//            monotonicity_change_line = i;
//            break;
//        }
    }
    return monotonicity_change_line;
}

int Monotonicity_Change_Right_early (int start, int end)    //单调性改变，返回值是单调性改变点所在的行数
{
    int i;
    int thred1 = 4;
    int thred2 = 2;
    int monotonicity_change_line = 0;

//    if (MT9V03X_H - rightline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有单调性判断的意义
//        return monotonicity_change_line;
    if (start >= MT9V03X_H - 1 - 5)    //数组越界保护
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    if (start <= end)
        return monotonicity_change_line;
    for (i = start; i >= end; i--)    //会读取前5后5数据，所以前面对输入范围有要求
    {
        if (abs_float_lai(ImageSide[i][1]-ImageSide[i-1][1])>=thred1||
                abs_float_lai(ImageSide[i-1][1]-ImageSide[i-2][1])>=thred1||
                abs_float_lai(ImageSide[i-2][1]-ImageSide[i-3][1])>=thred1||
                abs_float_lai(ImageSide[i-3][1]-ImageSide[i-4][1])>=thred1||
                abs_float_lai(ImageSide[i-4][1]-ImageSide[i-5][1])>=thred1)
        {
            monotonicity_change_line = i;
            break;
        }
        if(ImageSide[i][1]>ImageSide[i-1][1] &&
           ImageSide[i-1][1]>ImageSide[i-2][1] &&
           ImageSide[i-3][1]>ImageSide[i-4][1] &&
           ImageSide[i-4][1]>ImageSide[i-5][1] &&
           ImageSide[i+1][1]<ImageSide[i][1] &&
           ImageSide[i+2][1]<ImageSide[i+1][1] &&
           ImageSide[i+3][1]<ImageSide[i+2][1] &&
           ImageSide[i+4][1]<ImageSide[i+3][1] &&
           ImageSide[i+5][1]<ImageSide[i+4][1] )
        {
            monotonicity_change_line = i;
            break;
        }
        if (ImageSide[i][1] == ImageSide[i + 5][1] && ImageSide[i][1] == ImageSide[i - 5][1] && ImageSide[i][1] == ImageSide[i + 4][1]
                && ImageSide[i][1] == ImageSide[i - 4][1] && ImageSide[i][1] == ImageSide[i + 3][1]
                && ImageSide[i][1] == ImageSide[i - 3][1] && ImageSide[i][1] == ImageSide[i + 2][1]
                && ImageSide[i][1] == ImageSide[i - 2][1] && ImageSide[i][1] == ImageSide[i + 1][1]
                && ImageSide[i][1] == ImageSide[i - 1][1])
        {    //一堆数据一样，显然不能作为单调转折点
            continue;
        }
//        else if (ImageSide[i][1] < ImageSide[i + 5][1] && ImageSide[i][1] < ImageSide[i - 5][1] && ImageSide[i][1] < ImageSide[i + 4][1]
//                && ImageSide[i][1] < ImageSide[i - 4][1] && ImageSide[i][1] <= ImageSide[i + 3][1]
//                && ImageSide[i][1] <= ImageSide[i - 3][1] && ImageSide[i][1] <= ImageSide[i + 2][1]
//                && ImageSide[i][1] <= ImageSide[i - 2][1] && ImageSide[i][1] <= ImageSide[i + 1][1]
//                && ImageSide[i][1] <= ImageSide[i - 1][1])
//        {    //就很暴力，这个数据是在前5，后5中最大的，那就是单调突变点
//            monotonicity_change_line = i;
//            break;
//        }
    }
    return monotonicity_change_line;
}

/*-------------------------------------------------------------------------------------------------------------------
 @brief     左边单调性突变检测
 @param     起始点，终止行
 @return    点所在的行数，找不到返回0
 Sample     Monotonicity_Change_Left (int start, int end);
 @note      前5后5它最大（最小），那他就是角点
 -------------------------------------------------------------------------------------------------------------------*/
int Monotonicity_Change_Left (int start, int end)    //单调性改变，返回值是单调性改变点所在的行数
{
    int i;
    int monotonicity_change_line = 0;
    int thred1 = 4;
    int thred2 = 2;
//    if (MT9V03X_H - rightline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有单调性判断的意义
//        return monotonicity_change_line;
    if (start >= MT9V03X_H - 1 - 5)    //数组越界保护
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    if (start <= end)
        return monotonicity_change_line;
    for (i = start; i >= end; i--)    //会读取前5后5数据，所以前面对输入范围有要求
    {
        if (abs_float_lai(ImageSide[i][0]-ImageSide[i-1][0])>=thred1||
                abs_float_lai(ImageSide[i-1][0]-ImageSide[i-2][0])>=thred1||
                abs_float_lai(ImageSide[i-2][0]-ImageSide[i-3][0])>=thred1||
                abs_float_lai(ImageSide[i-3][0]-ImageSide[i-4][0])>=thred1||
                abs_float_lai(ImageSide[i-4][0]-ImageSide[i-5][0])>=thred1)
        {
            if(abs_float_lai(ImageSide[i+2][0]-ImageSide[i+1][0])<=thred2&&
                    abs_float_lai(ImageSide[i+3][0]-ImageSide[i+2][0])<=thred2&&
                    abs_float_lai(ImageSide[i+4][0]-ImageSide[i+3][0])<=thred2&&
                    abs_float_lai(ImageSide[i+5][0]-ImageSide[i+4][0])<=thred2
                    ){
                monotonicity_change_line = i;
                break;
            }

        }

        if(ImageSide[i][0]>ImageSide[i-1][0] &&
           ImageSide[i-1][0]>ImageSide[i-2][0] &&
           ImageSide[i-3][0]>ImageSide[i-4][0] &&
           ImageSide[i-4][0]>ImageSide[i-5][0] &&
           ImageSide[i+1][0]<ImageSide[i][0] &&
           ImageSide[i+2][0]<ImageSide[i+1][0] &&
           ImageSide[i+3][0]<ImageSide[i+2][0] &&
           ImageSide[i+4][0]<ImageSide[i+3][0] &&
           ImageSide[i+5][0]<ImageSide[i+4][0] )
        {
            monotonicity_change_line = i;
            break;
        }
        if (ImageSide[i][0] == ImageSide[i + 5][0] && ImageSide[i][0] == ImageSide[i - 5][0] && ImageSide[i][0] == ImageSide[i + 4][0]
                && ImageSide[i][0] == ImageSide[i - 4][0] && ImageSide[i][0] == ImageSide[i + 3][0] && ImageSide[i][0] == ImageSide[i - 3][0]
                && ImageSide[i][0] == ImageSide[i + 2][0] && ImageSide[i][0] == ImageSide[i - 2][0] && ImageSide[i][0] == ImageSide[i + 1][0]
                && ImageSide[i][0] == ImageSide[i - 1][0])
        {    //一堆数据一样，显然不能作为单调转折点
            continue;
        }
//        else if (ImageSide[i][0] > ImageSide[i + 5][0] && ImageSide[i][0] > ImageSide[i - 5][0] && ImageSide[i][0] > ImageSide[i + 4][0]
//                && ImageSide[i][0] > ImageSide[i - 4][0] && ImageSide[i][0] >= ImageSide[i + 3][0] && ImageSide[i][0] >= ImageSide[i - 3][0]
//                && ImageSide[i][0] >= ImageSide[i + 2][0] && ImageSide[i][0] >= ImageSide[i - 2][0] && ImageSide[i][0] >= ImageSide[i + 1][0]
//                && ImageSide[i][0] >= ImageSide[i - 1][0])
//        {    //就很暴力，这个数据是在前5，后5中最大的，那就是单调突变点
//            monotonicity_change_line = i;
//            break;
//        }
    }
    return monotonicity_change_line;
}

int Monotonicity_Change_Left_early (int start, int end)    //单调性改变，返回值是单调性改变点所在的行数
{
    int i;
    int monotonicity_change_line = 0;
    int thred1 = 4;
    int thred2 = 1;
//    if (MT9V03X_H - rightline_num >= 0.9 * MT9V03X_H)    //大部分都丢线，没有单调性判断的意义
//        return monotonicity_change_line;
    if (start >= MT9V03X_H - 1 - 5)    //数组越界保护
        start = MT9V03X_H - 1 - 5;
    if (end <= 5)
        end = 5;
    if (start <= end)
        return monotonicity_change_line;
    for (i = start; i >= end; i--)    //会读取前5后5数据，所以前面对输入范围有要求
    {
        if (abs_float_lai(ImageSide[i][0]-ImageSide[i-1][0])>=thred1||
                abs_float_lai(ImageSide[i-1][0]-ImageSide[i-2][0])>=thred1||
                abs_float_lai(ImageSide[i-2][0]-ImageSide[i-3][0])>=thred1||
                abs_float_lai(ImageSide[i-3][0]-ImageSide[i-4][0])>=thred1||
                abs_float_lai(ImageSide[i-4][0]-ImageSide[i-5][0])>=thred1)
        {
            monotonicity_change_line = i;
            break;

        }
        if(ImageSide[i][0]<ImageSide[i-1][0] &&
           ImageSide[i-1][0]<ImageSide[i-2][0] &&
           ImageSide[i-3][0]<ImageSide[i-4][0] &&
           ImageSide[i-4][0]<ImageSide[i-5][0] &&
           ImageSide[i+1][0]>ImageSide[i][0] &&
           ImageSide[i+2][0]>ImageSide[i+1][0] &&
           ImageSide[i+3][0]>ImageSide[i+2][0] &&
           ImageSide[i+4][0]>ImageSide[i+3][0] &&
           ImageSide[i+5][0]>ImageSide[i+4][0] )
        {
            monotonicity_change_line = i;
            break;
        }
        if (ImageSide[i][0] == ImageSide[i + 5][0] && ImageSide[i][0] == ImageSide[i - 5][0] && ImageSide[i][0] == ImageSide[i + 4][0]
                && ImageSide[i][0] == ImageSide[i - 4][0] && ImageSide[i][0] == ImageSide[i + 3][0] && ImageSide[i][0] == ImageSide[i - 3][0]
                && ImageSide[i][0] == ImageSide[i + 2][0] && ImageSide[i][0] == ImageSide[i - 2][0] && ImageSide[i][0] == ImageSide[i + 1][0]
                && ImageSide[i][0] == ImageSide[i - 1][0])
        {    //一堆数据一样，显然不能作为单调转折点
            continue;
        }
//        else if (ImageSide[i][0] > ImageSide[i + 5][0] && ImageSide[i][0] > ImageSide[i - 5][0] && ImageSide[i][0] > ImageSide[i + 4][0]
//                && ImageSide[i][0] > ImageSide[i - 4][0] && ImageSide[i][0] >= ImageSide[i + 3][0] && ImageSide[i][0] >= ImageSide[i - 3][0]
//                && ImageSide[i][0] >= ImageSide[i + 2][0] && ImageSide[i][0] >= ImageSide[i - 2][0] && ImageSide[i][0] >= ImageSide[i + 1][0]
//                && ImageSide[i][0] >= ImageSide[i - 1][0])
//        {    //就很暴力，这个数据是在前5，后5中最大的，那就是单调突变点
//            monotonicity_change_line = i;
//            break;
//        }
    }
    return monotonicity_change_line;
}
/*-------------------------------------------------------------------------------------------------------------------
  @brief     右赛道丢线检测
  @param     起始点，终止点
  @return    丢线返回1，不丢线返回0
  Sample     lostRightLine (int end, int start)；
  @note      丢线的存在误差阈值设置为5，可更改
-------------------------------------------------------------------------------------------------------------------*/
int lostRightLine (int end, int start)
{
    int t;
    int num = 0;//不连续点数
    if(start>=MT9V03X_H)//数组越界保护
            start=MT9V03X_H;
        if(end<=0)
           end=0;
        if(start<end)//都是从下往上计算的，反了就互换一下
        {
           t=start;
           start=end;
           end=t;
        }
    for (int i = start; i > end; i--)
    {
        if (abs(ImageSide[i][1]-MT9V03X_W) <5)
        {
            num++;
        }
    }
    if (num > (start - end) - 5)//5为允许的动态存在误差，范围可调
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
  @brief     左赛道丢线检测
  @param     起始点，终止点
  @return    丢线返回1，不丢线返回0
  Sample     losttLine (int end, int start)；
  @note      丢线的存在误差阈值设置为5，可更改
-------------------------------------------------------------------------------------------------------------------*/
int lostLeftLine (int end, int start)
{
    int t;
    int num = 0;//不连续点数
    if(start>=MT9V03X_H)//数组越界保护
            start=MT9V03X_H;
        if(end<=0)
           end=0;
        if(start<end)//都是从下往上计算的，反了就互换一下
        {
           t=start;
           start=end;
           end=t;
        }
    for (int i = start; i > end; i--)
    {
        if (abs(ImageSide[i][0]-2) <5)
        {
            num++;
        }
    }
    if (num > (start - end) - 5)//5为允许的动态存在误差，范围可调
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

boolean banmaxian_biaozhiwei = 0;
//判断斑马线函数
//void banmaxian(int start_point, int end_point)
//{
//        //变量标志位
//        int banmaxian_kuandu;//斑马线宽度
//        int banmaxian_hangshu;//斑马线行数
//        int banmaxian_geshu;//斑马线个数（块）
//        tft180_show_int(100,50,banmaxian_kuandu,5);
//        tft180_show_int(100,80,banmaxian_hangshu,5);
//        tft180_show_int(100,110,banmaxian_geshu,5);
//        //从下往上扫描
//        for (int y = end_point; y >= start_point; y--)
//        {
//             banmaxian_kuandu=0;
//             banmaxian_hangshu=0;
//             banmaxian_geshu=0;
//             //从右往左扫描
//            for (int x =150; x >=30; x--)
//            {
//                int baidian_heng=0;
//                //扫描到黑色，就进判断
//                if (bin_image[y][x] == 0)
//                {
//                    for(int a=x;x<x+15;x++)//从黑色点向左侧扫描
//                    {
//                        //找到白色点
//                        if(bin_image[y][a] == 255)
//                        {
//                            //记录白色点的位置，跳出循环
//                            baidian_heng=a;
//                            break;
//                        }
//                    }//斑马线宽度等于黑白点的差
//                    banmaxian_kuandu=x-baidian_heng;
//
//
//                }
//                else
//                {   //斑马线的宽度在4~8之间认为它成立为斑马线黑色块
//                    if (banmaxian_kuandu >= 4 && banmaxian_kuandu <= 8)
//                    {
//                        //斑马线黑色块++
//                        banmaxian_geshu++;
//                        //斑马线色块宽度清零，进行下一个黑色块的扫描计算
//                        banmaxian_kuandu = 0;
//                    }
//                    else
//                    {
//                        //如果不满足对黑色块的认为要求就直接清零，去计算下一个黑色块
//                        banmaxian_kuandu = 0;
//                    }
//                }
//            }
//            //如果色块的个数在6~9之间则认为这一行的斑马线满足要求，在去扫下一行
//            if (banmaxian_geshu >= 6 && banmaxian_geshu <= 9){banmaxian_hangshu++;}
//        }
//        //如果有大于等于4行的有效斑马线
//        if(banmaxian_hangshu>=4)
//        {
//            //斑马线标准位置1
//            banmaxian_biaozhiwei=1;
//        }
//        else{banmaxian_biaozhiwei=0;}
//
//}

//void BMX(void){
//    banmaxian(100, 50);
//    if(banmaxian_biaozhiwei==1){
//        sum_speed_flag=1;
//        if(sum_left>=200){
//          //  motor_open=0;
//            Target_L=0;
//            Target_R=0;
//            sum_left=0;
//            sum_speed_flag=0;
//        }
//
//    }
//}
boolean banma = 0;
int count=0;
void banmaxian(void){
    int i;
    for( i = ImageSide[60][0];i<=ImageSide[60][1];i++){
        if(bin_image[60][i+1]!=bin_image[60][i])count++;
    }
    for( i = ImageSide[70][0];i<=ImageSide[70][1];i++){
        if(bin_image[70][i+1]!=bin_image[70][i])count++;
    }
    //for( i = ImageSide[80][0];i<=ImageSide[80][1];i++){
    //    if(bin_image[80][i+1]!=bin_image[80][i])count++;
    //}
   // tft180_show_float(80,36,count,4,1);
    if(count>=40){
        sum_speed_flag=1;
        banma=1;
    }
    if(sum_right>=100&&banma==1){
        Target_L=0;
        Target_R=0;
    }
    count=0;
}
int BIZHANG_FLAG = 0;
int BIZHANG_COUNT = 0;
void Bizhang_Right(void){
    int right_angle=0;
    if(CIRCLE_FLAG_L==FLAG_0&&CIRCLE_FLAG_R==FLAG_0&&BIZHANG_FLAG==0&&ispo==0&&BIZHANG_COUNT<=1){
        right_angle = Find_Right_Up_Point(60,30);

        if(right_angle!=0&&lostLeftLine(5,30)==0&&lostRightLine(58,68)==0){
            time++;
        }
        if(time==1){
            BIZHANG_FLAG=1;
            BIZHANG_COUNT++;
            pix_per_meter=8;
            choose_tracktype(TRACK_LEFT);
        }
    }
    if(BIZHANG_FLAG==1){
      //  right_angle = Find_Right_Up_Point(120,5);
        //ImageAddingLine(ImageSide, 2, ImageSide[right_angle][1], right_angle, ImageSide[right_angle][1], 125);

        sum_speed_flag = 1;
        if(sum_right>=650){
            BIZHANG_FLAG=0;
            sum_right=0;
            sum_speed_flag=0;
            choose_tracktype(TRACK_MID);
            pix_per_meter = 20;
        }
    }


}

int a ;
int b ;
int c;
uint8 podao_count = 0;
int podao_jishu = 20;
boolean ispo=0;
void isPo(void){
    int a = (ImageSide[40][1]-ImageSide[40][0]);
    int b = (ImageSide[50][1]-ImageSide[50][0]);
    int c = (ImageSide[60][1]-ImageSide[60][0]);
    if (ispo == 0)
         {
            // SetText("第40行: " + fiv_width[40] + " 第45行: " + fiv_width[45] + " 第50行: " + fiv_width[50] + " 第55行: " + fiv_width[55]);
             if ((ImageSide[40][1]-ImageSide[40][0]) >= 80 && (ImageSide[45][1]-ImageSide[45][0]) >= 75 && (ImageSide[50][1]-ImageSide[50][0]) >= 70 && (ImageSide[55][1]-ImageSide[55][0]) >= 65  && !(ImageSide[50][0] < 160 && ImageSide[50][1] > 0))
             {
                 podao_count = 1;
             }
             else if ((ImageSide[40][1]-ImageSide[40][0]) >= 87 && (ImageSide[45][1]-ImageSide[45][0]) >= 85 && (ImageSide[50][1]-ImageSide[50][0]) >= 85 && (ImageSide[55][1]-ImageSide[55][0]) >= 75  && ImageSide[50][0] < 185 && ImageSide[50][1] > 0)
             {
                 podao_count = 1;
             }
             if (podao_count >= 1 && (float)(ImageSide[50][0]-ImageSide[60][0])/10 < 1.2 && (float)(ImageSide[50][0]-ImageSide[60][0])/10 > 0 && (float)(ImageSide[50][1]-ImageSide[60][1])/10 < 0 && (float)(ImageSide[50][1]-ImageSide[60][1])/10 > -1.2 &&pitch>=6)
             {

                 ispo = 1;
               //  SetText("———上坡————");
             }
         }


//    if(pitch>=9 && ispo==0){
//        podao_count++;
//        if(pitch<6) podao_count=0;
//
//        if(podao_count>podao_jishu) {
//            ispo=1;
//            podao_count = 0;
//        }
//    }

//    if(ispo){
//        sum_po_flag=1;
//    }
//    if(sum_po>=2000){
//        ispo=0;
//        sum_po_flag=0;
//        sum_po=0;
//    }
}
