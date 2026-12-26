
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

// 环岛陀螺仪偏航角锚点与出环防重入冷却里程
static float s_circle_r_entry_yaw = 0.0f;
static float s_circle_l_entry_yaw = 0.0f;
static float s_circle_cooldown_end_pulses = 0.0f;

void circle_reset(void)
{
    CIRCLE_FLAG_L = FLAG_0;
    CIRCLE_FLAG_R = FLAG_0;
    CIRCLE_FLAG_CROSS = FLAG_0;
    l_cycle_is_on = 0;
    r_cycle_is_on = 0;
    cross_is_on = 0;
    ramp_is_on = 0;
    some_is_on = 0;
    BIZHANG_FLAG = 0;
    ispo = 0;
    banma = 0;
    servo_flag = 1;
    sum_speed_flag = 0;
    sum_po_flag = 0;
    s_circle_r_entry_yaw = 0.0f;
    s_circle_l_entry_yaw = 0.0f;
    s_circle_cooldown_end_pulses = 0.0f;
    total_distance_pulses = 0.0f;
}

float abs_float_lai(float x)
{
    return (x < 0.0f) ? -x : x;
}

// 统一环岛状态机辅助逻辑：单源里程 + 陀螺仪偏航角双锁 + 直线外墙共线性几何判别
static float circle_odom_avg(void)
{
    return 0.5f * (sum_left + sum_right);
}

// 检验对侧边线在 [y_top, y_bot] 区间内是否为完整且笔直的切线墙（排除一切普通弯道与十字路口）
// side: 0=左墙, 1=右墙；返回 1 表示直墙成立
static uint8 is_straight_opposite_wall(uint8 side, int y_top, int y_bot)
{
    int y_top_eff = (int)hightest + 5;
    if(y_top_eff < y_top) y_top_eff = y_top;
    if(y_top_eff > 46)    y_top_eff = 46;

    int valid_cnt = 0;
    int total_cnt = y_bot - y_top_eff + 1;
    if(total_cnt < 30) return 0;

    for(int y = y_top_eff; y <= y_bot; y++)
    {
        uint8 x = ImageSide[y][side];
        uint8 ok = (side == 0) ? (x > border_min + 2 && x < image_w - 20)
                               : (x < border_max - 2 && x > 20);
        if(ok) valid_cnt++;
    }
    // 要求 >= 94% 行有效，确保不是十字路口或对侧弯出屏幕
    if(valid_cnt * 100 < total_cnt * 94) return 0;

    // 在有效像素区间内找上下锚点
    int y1 = y_bot, y2 = y_top_eff;
    while(y1 > y2 + 12)
    {
        uint8 x = ImageSide[y1][side];
        if((side == 0 && x > border_min + 2) || (side == 1 && x < border_max - 2)) break;
        y1--;
    }
    while(y2 < y1 - 12)
    {
        uint8 x = ImageSide[y2][side];
        if((side == 0 && x > border_min + 2) || (side == 1 && x < border_max - 2)) break;
        y2++;
    }
    if(y1 - y2 < 28) return 0;

    // 检查对侧墙本身不存在阶跃跳变（排除十字入口）
    for(int y = y2 + 4; y <= y1 - 4; y += 4)
    {
        int diff = (int)ImageSide[y][side] - (int)ImageSide[y - 4][side];
        if(diff < 0) diff = -diff;
        if(diff > 9) return 0;
    }

    float x1 = (float)ImageSide[y1][side];
    float x2 = (float)ImageSide[y2][side];

    // 透视半区约束：兼容入环前轻微偏航，同时排除大幅横穿画面的急弯
    if(side == 0)
    {
        if(x2 > 90.0f || x1 > 75.0f || (x2 - x1) < 4.0f) return 0;
    }
    else
    {
        if(x2 < 70.0f || x1 < 85.0f || (x1 - x2) < 4.0f) return 0;
    }

    float inv_dy = 1.0f / (float)(y1 - y2);
    float max_dev = 0.0f;
    for(int y = y2 + 2; y <= y1 - 2; y += 2)
    {
        uint8 x = ImageSide[y][side];
        if((side == 0 && x <= border_min + 2) || (side == 1 && x >= border_max - 2)) continue;
        float t = (float)(y - y2) * inv_dy;
        float x_pred = x2 + t * (x1 - x2);
        float dev = abs_float_lai((float)x - x_pred);
        if(dev > max_dev) max_dev = dev;
    }

    // 弯道外墙呈弧形，弦偏距较大；直墙弦偏距 <= 4.0px
    return (max_dev <= 4.0f) ? 1 : 0;
}

// 检测目标侧是否存在真实的环岛入口几何特征：
// 仅统计 y∈[34,114] 中近景开口（彻底屏蔽 y<34 顶部弯道出画误判），开口前须有正常下边线或开口上方有岛壁回拢
static uint8 detect_roundabout_gap(uint8 target_side, int *out_gap_center_y, int *out_last_gap_y)
{
    if(road_half_width[60] < 1.0f) track_init_road_width();
    uint8 opp_side = (target_side == 1) ? 0 : 1;
    int gap_rows = 0;
    int gap_sum_y = 0;
    int lower_normal_rows = 0;
    int upper_return_rows = 0;
    int opp_open_rows = 0;
    int first_gap_y = -1;
    int last_gap_y  = -1;

    for(int y = 114; y >= 34; y--)
    {
        uint8 x_opp = ImageSide[y][opp_side];
        uint8 x_tgt = ImageSide[y][target_side];

        uint8 opp_hit_edge = (opp_side == 1) ? (x_opp >= border_max - 4)
                                             : (x_opp <= border_min + 4);
        if(opp_hit_edge && y >= (int)hightest + 4) opp_open_rows++;

        float expected_w = 2.0f * road_half_width[y];
        float actual_w = (target_side == 1) ? (float)((int)x_tgt - (int)x_opp)
                                            : (float)((int)x_opp - (int)x_tgt);
        uint8 is_hit_edge = (target_side == 1) ? (x_tgt >= border_max - 4)
                                               : (x_tgt <= border_min + 4);

        uint8 is_gap = (is_hit_edge || (actual_w > expected_w + 13.0f)) ? 1 : 0;

        if(is_gap)
        {
            gap_rows++;
            gap_sum_y += y;
            if(first_gap_y < 0) first_gap_y = y;
            last_gap_y = y;
        }
        else
        {
            if(first_gap_y < 0 && y >= 76 && actual_w >= expected_w - 15.0f && actual_w <= expected_w + 16.0f)
            {
                lower_normal_rows++;
            }
            if(last_gap_y > 0 && gap_rows >= 8 && y < last_gap_y && actual_w <= expected_w + 18.0f)
            {
                upper_return_rows++;
            }
        }
    }

    int center_y = (gap_rows > 0) ? (gap_sum_y / gap_rows) : 0;
    if(out_gap_center_y != NULL) *out_gap_center_y = center_y;
    if(out_last_gap_y   != NULL) *out_last_gap_y   = last_gap_y;

    // 真实环岛：对侧无开口(opp_open_rows <= 2)、中近景有>=14行开口(中心>=54)，且下方先有正常段或上方有回拢段
    if(opp_open_rows <= 2 && gap_rows >= 14 && center_y >= 54 &&
       (lower_normal_rows >= 2 || (upper_return_rows >= 3 && center_y >= 56)))
    {
        return 1;
    }
    return 0;
}

/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别右环岛标志位（同区段直墙共线约束 + 中近景超宽开口 + 陀螺仪/单源里程双锁 + 引导线入环）
-------------------------------------------------------------------------------------------------------------------*/
void circleFlagCheckR(uint8 highest, uint16 data_stastics_l)
{
    static int r_detect_cnt = 0;
    static int r_exit_cnt = 0;
    uint8 guaiyou = 0;
    int gap_center_y = 0, last_gap_y = 0;

    judgeRight = Monotonicity_Change_Right(116, 48);
    judgeLeft  = Monotonicity_Change_Left(115, 50);
    lostLineL  = lostLeftLine(52, 82);
    lostLineR  = lostRightLine(48, 86);
    judgeLarc  = RoundaboutGetArc(ImageSide, 1, 3, &guaiyou);

    if(CIRCLE_FLAG_L == FLAG_0 && CIRCLE_FLAG_R == FLAG_0 &&
       CIRCLE_FLAG_CROSS == FLAG_0 && BIZHANG_FLAG == 0)
    {
        if(total_distance_pulses < s_circle_cooldown_end_pulses)
        {
            r_detect_cnt = 0;
            return;
        }
        uint8 has_r_gap = detect_roundabout_gap(1, &gap_center_y, &last_gap_y);
        int opp_top = (last_gap_y > 32) ? last_gap_y : 32;
        uint8 opp_straight = has_r_gap ? is_straight_opposite_wall(0, opp_top, 110) : 0;

        if(opp_straight && has_r_gap && judgeLarc == 0 && highest <= 34 && data_stastics_l >= 65)
        {
            r_detect_cnt++;
            // 近距高速冲入环岛口时允许单帧触发，避免高速掠过入口窗口
            if(gap_center_y >= 58) r_detect_cnt = 2;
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
        // 准备入环：先循左侧直墙前行，待开口中心推进至中近处（或达到安全里程）后精准切入入环
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;
        detect_roundabout_gap(1, &gap_center_y, &last_gap_y);
        lostLineR = lostRightLine(55, 92);

        if(((gap_center_y >= 64 || lostLineR == 1) && odom >= 1100.0f) || odom >= 2400.0f)
        {
            CIRCLE_FLAG_R = FLAG_3;
            odometry_reset();
            s_circle_r_entry_yaw = yaw1;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_R == FLAG_3)
    {
        // 开始入环：保持视觉闭环（TRACK_RIGHT + track.c 平滑引导线 x=148），无暴力打死
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        uint8 entered = 0;
        if(gyro_is_active)
        {
            if((dyaw >= 38.0f && odom >= 1100.0f) || odom >= 5000.0f) entered = 1;
        }
        else
        {
            if(odom >= 2800.0f) entered = 1;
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
        // 环内巡航：必须满足最低物理环内里程(>=9500脉冲≈1.15m)与陀螺仪偏航角双锁，杜绝提前出环
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        uint8 exit_armed = gyro_is_active ? (odom >= 9500.0f && dyaw >= 215.0f) : (odom >= 13000.0f);
        uint8 force_exit = gyro_is_active ? ((odom >= 15500.0f && dyaw >= 290.0f) || odom >= 30000.0f) : (odom >= 24000.0f);

        if(exit_armed)
        {
            ROAD_END_ROW = 65;
            judgeLeft = RoundaboutGetArc(ImageSide, 1, 3, &guaiyou);
            ROAD_END_ROW = 10;
            uint8 exit_open = lostLeftLine(40, 78);
            if(judgeLeft != 0 || exit_open) r_exit_cnt++;
            else                            r_exit_cnt = 0;
        }
        else
        {
            r_exit_cnt = 0;
        }

        if(r_exit_cnt >= 2 || force_exit)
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
        // 准备出环：保持视觉闭环（TRACK_RIGHT 沿右侧连续出环壁切向驶出，确保转正到直道方向）
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        uint8 exited = (odom >= 2600.0f) || (gyro_is_active && dyaw >= 365.0f && odom >= 1600.0f);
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
        // 出环直道过渡：继续沿右侧连续墙（TRACK_RIGHT）驶过整个出口缺口，确认左侧直墙回到正常左半区后才恢复巡中线
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;
        lostLineL = lostLeftLine(55, 92);

        if((odom >= 3000.0f && lostLineL == 0 && ImageSide[75][0] > border_min + 12 && ImageSide[75][0] < 65) ||
           odom >= 4800.0f)
        {
            CIRCLE_FLAG_R = FLAG_7;
            odometry_reset();
            sum_speed_flag = 0;
            r_cycle_is_on = 0;
            s_circle_cooldown_end_pulses = total_distance_pulses + 5000.0f; // 出环后 0.6m 冷却，严禁紧接着重入或误触发反环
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
    else if(CIRCLE_FLAG_R == FLAG_6) choose_tracktype(TRACK_RIGHT);
    else if(CIRCLE_FLAG_R == FLAG_7)
    {
        choose_tracktype(TRACK_MID);
        servo_steer_bias = 0.0f;
        CIRCLE_FLAG_R = FLAG_0;
    }
}

/*-------------------------------------------------------------------------------------------------------------------
  @brief     识别左环岛标志位（直墙共线约束 + 透视超宽开口 + 陀螺仪/单源里程双锁 + 引导线入环）
-------------------------------------------------------------------------------------------------------------------*/
void circleFlagCheckL(uint8 highest, uint16 data_stastics_r)
{
    static int l_detect_cnt = 0;
    static int l_exit_cnt = 0;
    uint8 guaiyou = 0;
    int gap_center_y = 0, last_gap_y = 0;

    judgeLeft  = Monotonicity_Change_Left(116, 48);
    judgeRight = Monotonicity_Change_Right(115, 50);
    lostLineR  = lostRightLine(52, 82);
    lostLineL  = lostLeftLine(48, 86);
    judgeRarc  = RoundaboutGetArc(ImageSide, 2, 3, &guaiyou);

    if(CIRCLE_FLAG_L == FLAG_0 && CIRCLE_FLAG_R == FLAG_0 &&
       CIRCLE_FLAG_CROSS == FLAG_0 && BIZHANG_FLAG == 0)
    {
        if(total_distance_pulses < s_circle_cooldown_end_pulses)
        {
            l_detect_cnt = 0;
            return;
        }
        uint8 has_l_gap = detect_roundabout_gap(0, &gap_center_y, &last_gap_y);
        int opp_top = (last_gap_y > 32) ? last_gap_y : 32;
        uint8 opp_straight = has_l_gap ? is_straight_opposite_wall(1, opp_top, 110) : 0;

        if(opp_straight && has_l_gap && judgeRarc == 0 && highest <= 34 && data_stastics_r >= 65)
        {
            l_detect_cnt++;
            if(gap_center_y >= 58) l_detect_cnt = 2;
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
        detect_roundabout_gap(0, &gap_center_y, &last_gap_y);
        lostLineL = lostLeftLine(55, 92);

        if(((gap_center_y >= 64 || lostLineL == 1) && odom >= 1100.0f) || odom >= 2400.0f)
        {
            CIRCLE_FLAG_L = FLAG_3;
            odometry_reset();
            s_circle_l_entry_yaw = yaw1;
            pix_per_meter = 22;
        }
    }
    else if(CIRCLE_FLAG_L == FLAG_3)
    {
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;

        uint8 entered = 0;
        if(gyro_is_active)
        {
            if((dyaw >= 38.0f && odom >= 1100.0f) || odom >= 5000.0f) entered = 1;
        }
        else
        {
            if(odom >= 2800.0f) entered = 1;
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

        uint8 exit_armed = gyro_is_active ? (odom >= 9500.0f && dyaw >= 215.0f) : (odom >= 13000.0f);
        uint8 force_exit = gyro_is_active ? ((odom >= 15500.0f && dyaw >= 290.0f) || odom >= 30000.0f) : (odom >= 24000.0f);

        if(exit_armed)
        {
            ROAD_END_ROW = 65;
            judgeRight = RoundaboutGetArc(ImageSide, 2, 3, &guaiyou);
            ROAD_END_ROW = 10;
            uint8 exit_open = lostRightLine(40, 78);
            if(judgeRight != 0 || exit_open) l_exit_cnt++;
            else                             l_exit_cnt = 0;
        }
        else
        {
            l_exit_cnt = 0;
        }

        if(l_exit_cnt >= 2 || force_exit)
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
        servo_steer_bias = 0.0f;

        uint8 exited = (odom >= 2600.0f) || (gyro_is_active && dyaw >= 365.0f && odom >= 1600.0f);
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
        // 出环过渡：继续沿左侧连续墙（TRACK_LEFT）驶过出口缺口，确认右直墙回到正常右半区后才恢复巡中线
        sum_speed_flag = 1;
        servo_flag = 1;
        servo_steer_bias = 0.0f;
        lostLineR = lostRightLine(55, 92);

        if((odom >= 3000.0f && lostLineR == 0 && ImageSide[75][1] < border_max - 12 && ImageSide[75][1] > 95) ||
           odom >= 4800.0f)
        {
            CIRCLE_FLAG_L = FLAG_7;
            odometry_reset();
            sum_speed_flag = 0;
            l_cycle_is_on = 0;
            s_circle_cooldown_end_pulses = total_distance_pulses + 5000.0f;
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
    else if(CIRCLE_FLAG_L == FLAG_6) choose_tracktype(TRACK_LEFT);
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
    // 仅在普通直行且前方视野正常时检测斑马线，防止环岛或出界噪声误触发停车
    if(CIRCLE_FLAG_L != FLAG_0 || CIRCLE_FLAG_R != FLAG_0 || hightest > 32)
    {
        count = 0;
        return;
    }

    static const int rows[3] = {56, 64, 72};
    int valid_zebra_rows = 0;
    int total_trans = 0;

    for(int r = 0; r < 3; r++)
    {
        int y = rows[r];
        int x0 = ImageSide[y][0];
        int x1 = (ImageSide[y][1] < image_w - 1) ? ImageSide[y][1] : (image_w - 2);
        if(x1 <= x0 + 20) continue;

        int row_trans = 0;
        for(int i = x0; i <= x1; i++)
        {
            if(bin_image[y][i + 1] != bin_image[y][i]) row_trans++;
        }
        total_trans += row_trans;
        if(row_trans >= 10 && row_trans <= 28) valid_zebra_rows++;
    }

    count = total_trans;
    if(valid_zebra_rows >= 2)
    {
        sum_speed_flag = 1;
        banma = 1;
    }
    if(sum_right >= 400.0f && banma == 1)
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


    if(ispo)
    {
        sum_po_flag = 1;
        if(sum_po >= 3000.0f || pitch < 2.5f)
        {
            ispo = 0;
            sum_po_flag = 0;
            sum_po = 0.0f;
            podao_count = 0;
        }
    }
}
