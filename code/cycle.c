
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
// 元素进行标志位
boolean some_is_on = 0;
boolean l_cycle_is_on = 0;
boolean r_cycle_is_on = 0;
boolean ramp_is_on = 0;
boolean cross_is_on = 0;

float cycle_speed = 15.0f;
int po_speed = 20;

void judge_some_on(void)
{
    if(l_cycle_is_on || r_cycle_is_on || ramp_is_on || cross_is_on)
    {
        some_is_on = 1;
    }
    else
    {
        some_is_on = 0;
    }
}

int time = 0;
int judgeRight = 0;
int judgeLeft = 0;
int continuityLeft = 0;
int lostLineR = 0;
int lostLineL = 0;
int judgeRarc = 0;
int judgeLarc = 0;
int num = 0;
int alreadysao = 0;
int servo_flag = 1;
int sum_speed_flag = 0;
int sum_po_flag = 0;

enum Flag_e CIRCLE_FLAG_R = FLAG_0; // 右环岛标志位
enum Flag_e CIRCLE_FLAG_L = FLAG_0; // 左环岛标志位

// 环岛陀螺仪偏航角锚点（保证角度锁与里程双源协同）
static float s_circle_r_entry_yaw = 0.0f;
static float s_circle_l_entry_yaw = 0.0f;

float abs_float_lai(float x)
{
    return (x < 0.0f) ? -x : x;
}

// 统一环岛状态机辅助逻辑：单源里程 + 陀螺仪偏航角双锁 + 全程视觉闭环（无盲打舵机）
static float circle_odom_avg(void)
{
    return 0.5f * (sum_left + sum_right);
}

/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别右环岛标志位（陀螺仪偏航角 + 单源编码器里程双锁，全程保留视觉闭环）
-------------------------------------------------------------------------------------------------------------------*/
void circleFlagCheckR(uint8 highest, uint16 data_stastics_l)
{
    static int r_detect_cnt = 0;
    static int r_exit_cnt = 0;
    uint8 guaiyou = 0;

    int shang_dian = ImageSide[15][0];
    judgeRight = Monotonicity_Change_Right(118, 55);
    judgeLeft  = Monotonicity_Change_Left(118, 25);
    lostLineL  = lostLeftLine(58, 72);
    lostLineR  = lostRightLine(40, 62);
    judgeLarc  = RoundaboutGetArc(ImageSide, 1, 3, &guaiyou);

    if(CIRCLE_FLAG_L == FLAG_0 && CIRCLE_FLAG_R == FLAG_0 &&
       CIRCLE_FLAG_CROSS == FLAG_0 && BIZHANG_FLAG == 0)
    {
        // 左边线完整连续，右边线存在下拐点且其前方丢线，视野充足
        if(judgeRight != 0 && lostLineL == 0 && judgeLeft == 0 &&
           highest <= 28 && shang_dian <= 75 && data_stastics_l >= 80 && judgeLarc == 0)
        {
            if(lostRightLine(judgeRight - 15, judgeRight - 5) == 1)
            {
                r_detect_cnt++;
            }
            else
            {
                r_detect_cnt = 0;
            }
        }
        else
        {
            r_detect_cnt = 0;
        }

        if(r_detect_cnt >= 2)
        {
            CIRCLE_FLAG_R = FLAG_2;
            r_cycle_is_on = 1;
            r_detect_cnt = 0;
            r_exit_cnt = 0;
            s_circle_r_entry_yaw = yaw1;
            odometry_reset();
            sum_speed_flag = 1;
            servo_flag = 1;
            servo_steer_bias = 0.0f;
            pix_per_meter = 20;
        }
        return;
    }

    float odom = circle_odom_avg();
    float dyaw = abs_float_lai(yaw1 - s_circle_r_entry_yaw);

    if(CIRCLE_FLAG_R == FLAG_2)
    {
        // 准备入环：先循干净左侧直墙，待右岛角出现且里程走过入口直段后切入入环
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;
        lostLineR  = lostRightLine(54, 78);
        judgeRight = Monotonicity_Change_Right(75, 15);

        if((lostLineR == 1 && judgeRight != 0 && odom >= 650.0f) || odom >= 1800.0f)
        {
            CIRCLE_FLAG_R = FLAG_3;
            odometry_reset();
            s_circle_r_entry_yaw = yaw1;
            pix_per_meter = 24;
        }
    }
    else if(CIRCLE_FLAG_R == FLAG_3)
    {
        // 开始入环：保持视觉闭环（循右线），仅在右侧尚处于大开口时叠加温和右偏辅助，避免盲打甩飞
        sum_speed_flag = 1;
        servo_flag = 1;
        lostLineR = lostRightLine(45, 75);
        servo_steer_bias = (lostLineR == 1) ? -12.0f : -4.0f;

        uint8 entered = 0;
        if(gyro_is_active)
        {
            if((dyaw >= 42.0f && odom >= 500.0f) || odom >= 3500.0f) entered = 1;
        }
        else
        {
            if(odom >= 1400.0f) entered = 1;
        }

        if(entered)
        {
            CIRCLE_FLAG_R = FLAG_4;
            odometry_reset();
            servo_steer_bias = 0.0f;
            r_exit_cnt = 0;
            pix_per_meter = 20;
        }
    }
    else if(CIRCLE_FLAG_R == FLAG_4)
    {
        // 环内巡航：用陀螺仪偏航角（>= 215° 才解锁出口检测）+ 里程锁死，防止提前出环
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        uint8 exit_armed = gyro_is_active ? (dyaw >= 215.0f && odom >= 1000.0f) : (odom >= 3500.0f);
        uint8 force_exit = gyro_is_active ? (dyaw >= 300.0f || odom >= 25000.0f) : (odom >= 7000.0f);

        if(exit_armed)
        {
            ROAD_END_ROW = 65;
            judgeLeft = RoundaboutGetArc(ImageSide, 1, 3, &guaiyou);
            ROAD_END_ROW = 10;
            if(judgeLeft != 0) r_exit_cnt++;
            else               r_exit_cnt = 0;
        }
        else
        {
            r_exit_cnt = 0;
        }

        if(r_exit_cnt >= 1 || force_exit)
        {
            CIRCLE_FLAG_R = FLAG_5;
            odometry_reset();
            servo_steer_bias = 0.0f;
            r_exit_cnt = 0;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_R == FLAG_5)
    {
        // 准备出环：保持视觉闭环（循右线切向出环），辅以轻微右转倾向防止回绕入环
        sum_speed_flag = 1;
        servo_flag = 1;
        lostLineR = lostRightLine(45, 75);
        servo_steer_bias = (lostLineR == 1) ? -10.0f : -3.0f;

        uint8 exited = gyro_is_active ? (odom >= 850.0f || dyaw >= 340.0f) : (odom >= 950.0f);
        if(exited)
        {
            CIRCLE_FLAG_R = FLAG_6;
            odometry_reset();
            servo_steer_bias = 0.0f;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_R == FLAG_6)
    {
        // 出环直道过渡：循左侧直墙直至通过出口缺口
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        if(odom >= 1000.0f)
        {
            CIRCLE_FLAG_R = FLAG_7;
            odometry_reset();
            sum_speed_flag = 0;
            r_cycle_is_on = 0;
            pix_per_meter = 20;
        }
    }
}

void circleR(uint8 highest, uint16 data_stastics_l)
{
    circleFlagCheckR(highest, data_stastics_l);

    if(CIRCLE_FLAG_R == FLAG_2)      choose_tracktype(TRACK_LEFT);
    else if(CIRCLE_FLAG_R == FLAG_3) choose_tracktype(TRACK_RIGHT);
    else if(CIRCLE_FLAG_R == FLAG_4) choose_tracktype(TRACK_MID);
    else if(CIRCLE_FLAG_R == FLAG_5) choose_tracktype(TRACK_RIGHT);
    else if(CIRCLE_FLAG_R == FLAG_6) choose_tracktype(TRACK_LEFT);
    else if(CIRCLE_FLAG_R == FLAG_7)
    {
        choose_tracktype(TRACK_MID);
        servo_steer_bias = 0.0f;
        CIRCLE_FLAG_R = FLAG_0;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别左环岛标志位（陀螺仪偏航角 + 单源编码器里程双锁，全程保留视觉闭环）
-------------------------------------------------------------------------------------------------------------------*/
void circleFlagCheckL(uint8 highest, uint16 data_stastics_r)
{
    static int l_detect_cnt = 0;
    static int l_exit_cnt = 0;
    uint8 guaiyou = 0;

    int shang_dian = ImageSide[15][1];
    judgeLeft  = Monotonicity_Change_Left(118, 55);
    judgeRight = Monotonicity_Change_Right(118, 25);
    lostLineR  = lostRightLine(58, 72);
    lostLineL  = lostLeftLine(40, 62);
    judgeRarc  = RoundaboutGetArc(ImageSide, 2, 3, &guaiyou);

    if(CIRCLE_FLAG_L == FLAG_0 && CIRCLE_FLAG_R == FLAG_0 &&
       CIRCLE_FLAG_CROSS == FLAG_0 && BIZHANG_FLAG == 0)
    {
        if(judgeLeft != 0 && lostLineR == 0 && judgeRight == 0 &&
           highest <= 28 && shang_dian >= 85 && data_stastics_r >= 80 && judgeRarc == 0)
        {
            if(lostLeftLine(judgeLeft - 15, judgeLeft - 5) == 1)
            {
                l_detect_cnt++;
            }
            else
            {
                l_detect_cnt = 0;
            }
        }
        else
        {
            l_detect_cnt = 0;
        }

        if(l_detect_cnt >= 2)
        {
            CIRCLE_FLAG_L = FLAG_2;
            l_cycle_is_on = 1;
            l_detect_cnt = 0;
            l_exit_cnt = 0;
            s_circle_l_entry_yaw = yaw1;
            odometry_reset();
            sum_speed_flag = 1;
            servo_flag = 1;
            servo_steer_bias = 0.0f;
            pix_per_meter = 22;
        }
        return;
    }

    float odom = circle_odom_avg();
    float dyaw = abs_float_lai(yaw1 - s_circle_l_entry_yaw);

    if(CIRCLE_FLAG_L == FLAG_2)
    {
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;
        lostLineL = lostLeftLine(54, 78);
        judgeLeft = Monotonicity_Change_Left(75, 15);

        if((lostLineL == 1 && judgeLeft != 0 && odom >= 650.0f) || odom >= 1800.0f)
        {
            CIRCLE_FLAG_L = FLAG_3;
            odometry_reset();
            s_circle_l_entry_yaw = yaw1;
            pix_per_meter = 24;
        }
    }
    else if(CIRCLE_FLAG_L == FLAG_3)
    {
        sum_speed_flag = 1;
        servo_flag = 1;
        lostLineL = lostLeftLine(45, 75);
        servo_steer_bias = (lostLineL == 1) ? 12.0f : 4.0f;

        uint8 entered = 0;
        if(gyro_is_active)
        {
            if((dyaw >= 42.0f && odom >= 500.0f) || odom >= 3500.0f) entered = 1;
        }
        else
        {
            if(odom >= 1400.0f) entered = 1;
        }

        if(entered)
        {
            CIRCLE_FLAG_L = FLAG_4;
            odometry_reset();
            servo_steer_bias = 0.0f;
            l_exit_cnt = 0;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_L == FLAG_4)
    {
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        uint8 exit_armed = gyro_is_active ? (dyaw >= 215.0f && odom >= 1000.0f) : (odom >= 3500.0f);
        uint8 force_exit = gyro_is_active ? (dyaw >= 300.0f || odom >= 25000.0f) : (odom >= 7000.0f);

        if(exit_armed)
        {
            ROAD_END_ROW = 65;
            judgeRight = RoundaboutGetArc(ImageSide, 2, 3, &guaiyou);
            ROAD_END_ROW = 10;
            if(judgeRight != 0) l_exit_cnt++;
            else                l_exit_cnt = 0;
        }
        else
        {
            l_exit_cnt = 0;
        }

        if(l_exit_cnt >= 1 || force_exit)
        {
            CIRCLE_FLAG_L = FLAG_5;
            odometry_reset();
            servo_steer_bias = 0.0f;
            l_exit_cnt = 0;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_L == FLAG_5)
    {
        sum_speed_flag = 1;
        servo_flag = 1;
        lostLineL = lostLeftLine(45, 75);
        servo_steer_bias = (lostLineL == 1) ? 10.0f : 3.0f;

        uint8 exited = gyro_is_active ? (odom >= 850.0f || dyaw >= 340.0f) : (odom >= 950.0f);
        if(exited)
        {
            CIRCLE_FLAG_L = FLAG_6;
            odometry_reset();
            servo_steer_bias = 0.0f;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_L == FLAG_6)
    {
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        if(odom >= 1000.0f)
        {
            CIRCLE_FLAG_L = FLAG_7;
            odometry_reset();
            sum_speed_flag = 0;
            l_cycle_is_on = 0;
            pix_per_meter = 20;
        }
    }
}

void circleL(uint8 highest, uint16 data_stastics_r)
{
    circleFlagCheckL(highest, data_stastics_r);

    if(CIRCLE_FLAG_L == FLAG_2)      choose_tracktype(TRACK_RIGHT);
    else if(CIRCLE_FLAG_L == FLAG_3) choose_tracktype(TRACK_LEFT);
    else if(CIRCLE_FLAG_L == FLAG_4) choose_tracktype(TRACK_MID);
    else if(CIRCLE_FLAG_L == FLAG_5) choose_tracktype(TRACK_LEFT);
    else if(CIRCLE_FLAG_L == FLAG_6) choose_tracktype(TRACK_RIGHT);
    else if(CIRCLE_FLAG_L == FLAG_7)
    {
        choose_tracktype(TRACK_MID);
        servo_steer_bias = 0.0f;
        CIRCLE_FLAG_L = FLAG_0;
    }
}

enum Flag_e CIRCLE_FLAG_CROSS = FLAG_0; // 十字标志位
int RDp, LDp, RUp, LUp;

void crossFlagCheck(uint8 hightest_row)
{
    static int cross_cnt = 0;
    if(CIRCLE_FLAG_L == FLAG_0 && CIRCLE_FLAG_R == FLAG_0 &&
       CIRCLE_FLAG_CROSS == FLAG_0 && BIZHANG_FLAG == 0)
    {
        RDp = Monotonicity_Change_Right(100, 30);
        LDp = Monotonicity_Change_Left(100, 40);
        if(RDp != 0 && LDp != 0 && ImageSide[3][1] > 20 && ImageSide[3][0] < 130 &&
           ImageSide[3][0] > 30 && ImageSide[3][1] < 130 && hightest_row <= 25)
        {
            int ldd = lostLeftLine(LDp - 15, LDp - 5);
            int rdd = lostRightLine(RDp - 30, RDp - 20);
            if(ldd == 1 && rdd == 1) cross_cnt++;
        }
        else if(RDp != 0 && LDp == 0 && ImageSide[RDp][1] > 80 && ImageSide[LDp][0] < 80 &&
                ImageSide[3][1] > 50 && ImageSide[3][0] < 130 && lostLeftLine(78, 64) == 1 &&
                abs(ImageSide[3][0] - ImageSide[3][1]) >= 20 && hightest_row <= 25)
        {
            if(lostRightLine(RDp - 30, RDp - 20)) cross_cnt++;
        }
        if(cross_cnt >= 1)
        {
            CIRCLE_FLAG_CROSS = FLAG_1;
            cross_is_on = 1;
            cross_cnt = 0;
            odometry_reset();
        }
    }

    if(CIRCLE_FLAG_CROSS == FLAG_1)
    {
        RDp = Monotonicity_Change_Right(100, 30);
        LDp = Monotonicity_Change_Left(100, 30);
        if(RDp != 0)
        {
            ImageAddingLine(ImageSide, 2, ImageSide[RDp][1], 0, ImageSide[RDp][1], RDp);
        }
        if(RDp != 0 && LDp != 0)
        {
            ImageAddingLine(ImageSide, 2, ImageSide[RDp][1], 0, ImageSide[RDp][1], RDp);
            ImageAddingLine(ImageSide, 1, ImageSide[LDp][0], 0, ImageSide[LDp][0], LDp);
        }
        sum_speed_flag = 1;

        if(sum_right >= 600.0f)
        {
            CIRCLE_FLAG_CROSS = FLAG_0;
            cross_is_on = 0;
            odometry_reset();
            sum_speed_flag = 0;
        }
        if(lostLeftLine(90, 120) == 1 && lostRightLine(90, 120) == 1) cross_cnt++;
        if(cross_cnt >= 3)
        {
            CIRCLE_FLAG_CROSS = FLAG_2;
            odometry_reset();
            sum_speed_flag = 0;
            cross_cnt = 0;
        }
    }

    if(CIRCLE_FLAG_CROSS == FLAG_2)
    {
        RUp = Find_Right_Up_Point(110, 10);
        LUp = Find_Left_Up_Point(110, 10);
        if(RUp != 0 && LUp != 0)
        {
            ImageAddingLine(ImageSide, 2, ImageSide[RUp][1], RUp, ImageSide[RUp][1], 126);
            ImageAddingLine(ImageSide, 1, ImageSide[LUp][0], LUp, ImageSide[LUp][0], 126);
        }
        if(RUp != 0) ImageAddingLine(ImageSide, 2, ImageSide[RUp][1], RUp, ImageSide[RUp][1], 126);
        if(LUp != 0) ImageAddingLine(ImageSide, 1, ImageSide[LUp][0], LUp, ImageSide[LUp][0], 126);

        sum_speed_flag = 1;

        if(sum_right >= 600.0f)
        {
            CIRCLE_FLAG_CROSS = FLAG_0;
            cross_is_on = 0;
            odometry_reset();
            sum_speed_flag = 0;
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
int count = 0;
void banmaxian(void)
{
    int i;
    int local_count = 0;
    int x0_60 = ImageSide[60][0];
    int x1_60 = (ImageSide[60][1] < image_w - 1) ? ImageSide[60][1] : (image_w - 2);
    int x0_70 = ImageSide[70][0];
    int x1_70 = (ImageSide[70][1] < image_w - 1) ? ImageSide[70][1] : (image_w - 2);

    for(i = x0_60; i <= x1_60; i++)
    {
        if(bin_image[60][i + 1] != bin_image[60][i]) local_count++;
    }
    for(i = x0_70; i <= x1_70; i++)
    {
        if(bin_image[70][i + 1] != bin_image[70][i]) local_count++;
    }

    count = local_count;
    if(local_count >= 40)
    {
        sum_speed_flag = 1;
        banma = 1;
    }
    if(sum_right >= 100.0f && banma == 1)
    {
        velocity_set_stop();
    }
    count = 0;
}

int BIZHANG_FLAG = 0;
int BIZHANG_COUNT = 0;
void Bizhang_Right(void)
{
    static int bizhang_detect_cnt = 0;
    int right_angle = 0;
    if(CIRCLE_FLAG_L == FLAG_0 && CIRCLE_FLAG_R == FLAG_0 && BIZHANG_FLAG == 0 && ispo == 0 && BIZHANG_COUNT <= 1)
    {
        right_angle = Find_Right_Up_Point(60, 30);

        if(right_angle != 0 && lostLeftLine(5, 30) == 0 && lostRightLine(58, 68) == 0)
        {
            bizhang_detect_cnt++;
        }
        else
        {
            bizhang_detect_cnt = 0;
        }
        if(bizhang_detect_cnt >= 2)
        {
            bizhang_detect_cnt = 0;
            BIZHANG_FLAG = 1;
            BIZHANG_COUNT++;
            odometry_reset();
            pix_per_meter = 8;
            choose_tracktype(TRACK_LEFT);
        }
    }
    if(BIZHANG_FLAG == 1)
    {
        sum_speed_flag = 1;
        if(sum_right >= 650.0f)
        {
            BIZHANG_FLAG = 0;
            odometry_reset();
            sum_speed_flag = 0;
            choose_tracktype(TRACK_MID);
            pix_per_meter = 20;
        }
    }
}

int a = 0;
int b = 0;
int c = 0;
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
