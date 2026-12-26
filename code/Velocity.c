#include "zf_common_headfile.h"

bool LeftLineStraight = false;
bool RightLineStraight = false;
int min_points = 3;
int scale = 10;
float threshold = 18.0f;            // 前瞻曲率敏感阈值（越小弯道越早减速）

// 速度规划核心参数（直道满速 2.04m/s 冲刺，弯道/元素入口安全可控：16.5≈1.02m/s, 25≈1.54m/s, 35≈2.04m/s）
float speed_straight_max = 35.0f;   // 长直道最高目标速度（达到仿真物理满速 2.04m/s）
float speed_base         = 25.0f;   // 常规巡航目标速度
float speed_curve_min    = 16.5f;   // 急弯安全最低目标速度（兼顾高速过弯与综合赛道入环稳定性）

float target_speed_cmd   = 18.0f;   // 规划器输出的原始目标速度
float track_curvature    = 0.0f;    // 前瞻弯曲程度（像素偏差量级）
int   straight_lookahead = 0;       // 有效直道前瞻长度（行数）
uint8 velocity_auto_enable = 1;     // 默认开启自适应直道加速/弯道预减速

// 2ms 斜坡限幅步长：加速更有冲劲，减速保持果断
#define ACCEL_RATE_PER_2MS   (0.07f)   // +35.0 / s（21 -> 34 约 0.37s 迅猛提速）
#define DECEL_RATE_PER_2MS   (0.18f)   // -90.0 / s（34 -> 21 约 0.14s 果断降速）
#define STOP_DECEL_PER_2MS   (0.24f)   // 停车急刹斜坡

static uint8 s_straight_confirm = 0;
static uint8 s_stop_requested   = 0;
static volatile uint8 s_ramp_driven_by_motor = 0;

void velocity_reset(void)
{
    s_straight_confirm = 0;
    s_stop_requested   = 0;
    s_ramp_driven_by_motor = 0;
    target_speed_cmd = 16.0f;
    Target_L = 16.0f;
    Target_R = 16.0f;
}

static void apply_speed_ramp(float accel_step, float decel_step)
{
    float current = 0.5f * (Target_L + Target_R);
    float goal    = s_stop_requested ? 0.0f : target_speed_cmd;
    float delta   = goal - current;

    if(delta > accel_step)
    {
        current += accel_step;
    }
    else if(delta < -decel_step)
    {
        current -= decel_step;
    }
    else
    {
        current = goal;
    }

    if(current < 0.0f) current = 0.0f;

    Target_L = current;
    Target_R = current;
}

void velocity_set_stop(void)
{
    s_stop_requested = 1;
    target_speed_cmd = 0.0f;
}

static float clamp_f(float val, float lo, float hi)
{
    if(val < lo) return lo;
    if(val > hi) return hi;
    return val;
}

// 每帧图像在 image_process() 中（中线更新完成后）调用一次
void velocity(void)
{
    if(s_stop_requested)
    {
        target_speed_cmd = 0.0f;
        if(!s_ramp_driven_by_motor) apply_speed_ramp(ACCEL_RATE_PER_2MS * 5.0f, STOP_DECEL_PER_2MS * 5.0f);
        return;
    }
    if(!velocity_auto_enable)
    {
        return;
    }

    // 1. 确定有效前瞻区间 [valid_top, near_y]：避开图像最底部宽路贴边行与顶部无边线行
    int valid_top = (int)hightest + 6;
    if(valid_top < 18) valid_top = 18;
    int near_y = image_h - 26; // row 102（45cm赛道在102行处左右边线完整落在视野内）
    if(valid_top >= near_y - 12)
    {
        straight_lookahead = 0;
        track_curvature = 45.0f;
        s_straight_confirm = 0;
        target_speed_cmd = speed_curve_min;
        if(!s_ramp_driven_by_motor) apply_speed_ramp(ACCEL_RATE_PER_2MS * 5.0f, DECEL_RATE_PER_2MS * 5.0f);
        return;
    }

    // 2. 计算近段、中段、远段中心，外推远方弯曲度（提前 1~1.5m 预判入弯）
    int mid_y = (valid_top + near_y) / 2;
    int far_y = valid_top + 4;
    if(far_y > mid_y - 6) far_y = valid_top;

    float x_near = 0.25f * ((float)center_line[near_y - 2] + (float)center_line[near_y - 1]
                          + (float)center_line[near_y]     + (float)center_line[near_y + 1]);
    float x_mid  = 0.25f * ((float)center_line[mid_y - 1]  + (float)center_line[mid_y]
                          + (float)center_line[mid_y + 1]  + (float)center_line[mid_y + 2]);
    float x_far  = 0.25f * ((float)center_line[far_y]      + (float)center_line[far_y + 1]
                          + (float)center_line[far_y + 2]  + (float)center_line[far_y + 3]);

    float dy_nm = (float)(near_y - mid_y);
    float slope_nm = (dy_nm > 1.0f) ? ((x_mid - x_near) / dy_nm) : 0.0f;
    float x_far_pred = x_mid + slope_nm * (float)(mid_y - far_y);
    float bend_far = fabsf(x_far - x_far_pred);

    // 统计前瞻窗内连续直道长度与最大偏差
    float max_center_dev = 0.0f;
    int look_rows = 0;
    int gap_tol = 0;
    for(int y = near_y; y >= valid_top; y--)
    {
        float dev = fabsf((float)center_line[y] - servo_Target);
        if(dev > max_center_dev) max_center_dev = dev;

        float local_dev = fabsf((float)center_line[y] - x_near);
        uint8 both_valid = (ImageSide[y][0] > border_min + 1 && ImageSide[y][1] < border_max - 1);
        if(local_dev <= 10.0f && dev <= 14.0f && both_valid)
        {
            look_rows++;
            gap_tol = 0;
        }
        else if(look_rows < 6 && gap_tol < 4)
        {
            // 允许近处偶发单行宽度贴边，不因底部 1~2 行立刻截断前瞻
            gap_tol++;
        }
        else
        {
            break;
        }
    }

    float combined_curv = bend_far * 1.15f + 0.40f * max_center_dev;
    if(hightest > 24)
    {
        combined_curv += (float)(hightest - 24) * 0.85f;
    }

    track_curvature = combined_curv;
    straight_lookahead = look_rows;

    // 3. 连续直道度评分 s in [0, 1]
    float s_len  = clamp_f(((float)look_rows - 18.0f) / 48.0f, 0.0f, 1.0f);
    float curv_ref = (threshold > 5.0f) ? threshold : 18.0f;
    float s_curv = 1.0f - clamp_f((combined_curv - 3.5f) / curv_ref, 0.0f, 1.0f);
    float s_err  = 1.0f - clamp_f((fabsf(E) - 4.0f) / 20.0f, 0.0f, 1.0f);

    float straight_score = s_len * s_curv * s_err;
    LeftLineStraight  = (straight_score > 0.38f);
    RightLineStraight = (straight_score > 0.38f);

    // 4. 连续目标速度映射（弯道即时降速，直道连续确认后平滑释放高速加速）
    float planned_speed;
    if(straight_score > 0.28f && combined_curv < curv_ref * 0.65f && fabsf(E) < 10.0f)
    {
        if(s_straight_confirm < 20) s_straight_confirm++;
        if(s_straight_confirm >= 2)
        {
            float boost = clamp_f((straight_score - 0.28f) / 0.55f, 0.0f, 1.0f);
            planned_speed = speed_base + boost * (speed_straight_max - speed_base);
        }
        else
        {
            planned_speed = speed_base;
        }
    }
    else
    {
        s_straight_confirm = 0;
        float curve_severity = clamp_f((combined_curv - 4.0f) / (curv_ref * 1.3f), 0.0f, 1.0f);
        float err_severity   = clamp_f((fabsf(E) - 5.0f) / 22.0f, 0.0f, 1.0f);
        float severity = (curve_severity > err_severity) ? curve_severity : err_severity;
        planned_speed = speed_base - severity * (speed_base - speed_curve_min);
    }

    // 5. 特殊赛道元素限速保护（优先级最高）
    if(CIRCLE_FLAG_L != FLAG_0 || CIRCLE_FLAG_R != FLAG_0)
    {
        s_straight_confirm = 0;
        float cap = cycle_speed;
        if(CIRCLE_FLAG_L == FLAG_3 || CIRCLE_FLAG_L == FLAG_5 ||
           CIRCLE_FLAG_R == FLAG_3 || CIRCLE_FLAG_R == FLAG_5)
        {
            cap = cycle_speed - 1.0f;
        }
        if(planned_speed > cap) planned_speed = cap;
    }
    if(BIZHANG_FLAG != 0)
    {
        s_straight_confirm = 0;
        if(planned_speed > 14.5f) planned_speed = 14.5f;
    }
    if(ispo != 0)
    {
        s_straight_confirm = 0;
        if(planned_speed > (float)po_speed) planned_speed = (float)po_speed;
    }

    planned_speed = clamp_f(planned_speed, speed_curve_min, speed_straight_max);
    target_speed_cmd = planned_speed;

    if(!s_ramp_driven_by_motor)
    {
        apply_speed_ramp(ACCEL_RATE_PER_2MS * 5.0f, DECEL_RATE_PER_2MS * 5.0f);
    }
}

// 2ms 电机控制周期调用：非对称斜坡限幅（Slew Rate Limiter）
void velocity_ramp_step(void)
{
    s_ramp_driven_by_motor = 1;
    if(!velocity_auto_enable && !s_stop_requested)
    {
        return;
    }

    apply_speed_ramp(ACCEL_RATE_PER_2MS, s_stop_requested ? STOP_DECEL_PER_2MS : DECEL_RATE_PER_2MS);
}

bool check_slope_difference(int diff, int prediff, int scale_val, int thresh)
{
    int slope_diff = abs(diff * scale_val - prediff * scale_val);
    return slope_diff <= thresh;
}

bool check_straight_optimized(uint8 imageSide[], int num, int min_pts, int scale_val, int thresh)
{
    (void)min_pts;
    int start_row = (int)hightest + 8;
    if(start_row < 20) start_row = 20;
    if(num > image_h) num = image_h;
    if(start_row >= num - 6) return false;

    int prev_y_diff = (int)imageSide[start_row + 3] - (int)imageSide[start_row];
    for(int i = start_row + 3; i < num - 3; i += 3)
    {
        int y_diff = (int)imageSide[i + 3] - (int)imageSide[i];
        if(!check_slope_difference(y_diff, prev_y_diff, scale_val, thresh))
        {
            return false;
        }
        prev_y_diff = y_diff;
    }
    return true;
}

float calculate_slope(int y1, int y2, int x1, int x2)
{
    if(x1 == x2) return 1e6f;
    return (float)(y2 - y1) / (float)(x2 - x1);
}

bool check_straight(int ImageSideArr[], int num, int min_pts, float k_thres)
{
    if(num < min_pts || num < 3) return false;

    float prev_slope = calculate_slope(ImageSideArr[1], ImageSideArr[0], 1, 0);
    for(int i = 1; i < num - 1; i++)
    {
        float current_slope = calculate_slope(ImageSideArr[i + 1], ImageSideArr[i], i + 1, i);
        if(fabsf(current_slope - prev_slope) > k_thres)
        {
            return false;
        }
        prev_slope = current_slope;
    }
    return true;
}
