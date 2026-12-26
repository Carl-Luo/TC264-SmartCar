#include "zf_common_headfile.h"

bool LeftLineStraight = false;
bool RightLineStraight = false;
int min_points = 3;
int scale = 10;
float threshold = 18.0f;            // 前瞻曲率敏感阈值（越小弯道越早减速）

// 速度规划核心参数（统一使用等效 pulses/2ms 刻度，与原 Target_L/R 一致）
float speed_straight_max = 26.0f;   // 长直道加速上限
float speed_base         = 19.0f;   // 常规巡航速度
float speed_curve_min    = 14.0f;   // 急弯安全最低速度

float target_speed_cmd   = 18.0f;   // 规划器输出的原始目标速度
float track_curvature    = 0.0f;    // 前瞻弯曲程度（像素偏差量级）
int   straight_lookahead = 0;       // 有效直道前瞻长度（行数）
uint8 velocity_auto_enable = 1;     // 默认开启自适应直道加速/弯道预减速

// 5ms 斜坡限幅步长：加速平稳防打滑甩尾，减速果断防入弯冲出
#define ACCEL_RATE_PER_5MS   (0.08f)   // +16.0 / s（16 -> 26 约 0.62s 平滑提速）
#define DECEL_RATE_PER_5MS   (0.28f)   // -56.0 / s（26 -> 14 约 0.21s 果断预减速）
#define STOP_DECEL_PER_5MS   (0.45f)   // 停车急刹斜坡

static uint8 s_straight_confirm = 0;
static uint8 s_stop_requested   = 0;
static volatile uint8 s_ramp_driven_by_motor = 0;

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
// 绝不刷屏、绝不硬切 22<->16，改用"前瞻直道长度 + 曲率 + 视野高度 + 跟踪误差"连续映射
void velocity(void)
{
    if(s_stop_requested)
    {
        target_speed_cmd = 0.0f;
        return;
    }
    if(!velocity_auto_enable)
    {
        return;
    }

    // 1. 确定有效前瞻区间 [valid_top, valid_bot]，避开顶部无有效边线的噪声行
    int valid_top = (int)hightest + 6;
    if(valid_top < 20) valid_top = 20;
    int valid_bot = image_h - 10;
    if(valid_top >= valid_bot - 12)
    {
        // 视野极短（极急弯或临时丢线），立刻降至最低安全速度
        straight_lookahead = 0;
        track_curvature = 45.0f;
        s_straight_confirm = 0;
        target_speed_cmd = speed_curve_min;
        return;
    }

    // 2. 计算近处参考中心（rows [valid_bot-10 .. valid_bot]）与中段中心，用于外推远方弯曲度
    int near_y = valid_bot - 6;
    int mid_y  = (valid_top + near_y) / 2;
    int far_y  = valid_top + 4;
    if(far_y > mid_y - 6) far_y = valid_top;

    float x_near = 0.25f * ((float)center_line[near_y - 2] + (float)center_line[near_y - 1]
                          + (float)center_line[near_y]     + (float)center_line[near_y + 1]);
    float x_mid  = 0.25f * ((float)center_line[mid_y - 1]  + (float)center_line[mid_y]
                          + (float)center_line[mid_y + 1]  + (float)center_line[mid_y + 2]);
    float x_far  = 0.25f * ((float)center_line[far_y]      + (float)center_line[far_y + 1]
                          + (float)center_line[far_y + 2]  + (float)center_line[far_y + 3]);

    // 线性外推远方预期横坐标，与实际远方中线横坐标之差即为前瞻曲率（能提前 1~1.5m 发现入弯）
    float dy_nm = (float)(near_y - mid_y);
    float slope_nm = (dy_nm > 1.0f) ? ((x_mid - x_near) / dy_nm) : 0.0f;
    float x_far_pred = x_mid + slope_nm * (float)(mid_y - far_y);
    float bend_far = fabsf(x_far - x_far_pred);

    // 统计前瞻窗内中线相对图像中心的最大偏移 & 连续直道长度
    float max_center_dev = 0.0f;
    int look_rows = 0;
    for(int y = near_y; y >= valid_top; y--)
    {
        float dev = fabsf((float)center_line[y] - servo_Target);
        if(dev > max_center_dev) max_center_dev = dev;

        // 局部斜率与近处中心一致性判定（允许小幅自然透视偏移）
        float local_dev = fabsf((float)center_line[y] - x_near);
        uint8 both_valid = (ImageSide[y][0] > border_min + 2 && ImageSide[y][1] < border_max - 2);
        if(local_dev <= 8.0f && dev <= 12.0f && both_valid)
        {
            look_rows++;
        }
        else
        {
            break;
        }
    }

    // 结合远端弯曲度与最大偏移量，形成综合曲率指标
    float combined_curv = bend_far * 1.15f + 0.45f * max_center_dev;
    // 视野提前截断（hightest 变大说明前方有急弯遮挡）也折算为曲率惩罚
    if(hightest > 22)
    {
        combined_curv += (float)(hightest - 22) * 0.85f;
    }

    track_curvature = combined_curv;
    straight_lookahead = look_rows;

    // 3. 连续直道度评分 s in [0, 1]
    //    - 前瞻直道越长 (30..80 行) -> s_len 越高
    //    - 前瞻曲率越小 (0..threshold) -> s_curv 越高
    //    - 当前车身横摆/偏离 |E| 越小 -> s_err 越高
    float s_len  = clamp_f(((float)look_rows - 22.0f) / 55.0f, 0.0f, 1.0f);
    float curv_ref = (threshold > 5.0f) ? threshold : 18.0f;
    float s_curv = 1.0f - clamp_f((combined_curv - 3.5f) / curv_ref, 0.0f, 1.0f);
    float s_err  = 1.0f - clamp_f((fabsf(E) - 4.0f) / 18.0f, 0.0f, 1.0f);

    float straight_score = s_len * s_curv * s_err;
    LeftLineStraight  = (straight_score > 0.45f);
    RightLineStraight = (straight_score > 0.45f);

    // 4. 连续目标速度映射（弯道即时降速，直道连续确认后才释放高速加速）
    float planned_speed;
    if(straight_score > 0.35f && combined_curv < curv_ref * 0.55f && fabsf(E) < 8.0f)
    {
        if(s_straight_confirm < 20) s_straight_confirm++;
        if(s_straight_confirm >= 3)
        {
            // 确认进入有效直道：平滑从 speed_base 提升至 speed_straight_max
            float boost = clamp_f((straight_score - 0.35f) / 0.55f, 0.0f, 1.0f);
            planned_speed = speed_base + boost * (speed_straight_max - speed_base);
        }
        else
        {
            planned_speed = speed_base;
        }
    }
    else
    {
        // 一旦检测到弯道或偏离，立即清零直道确认并按曲率连续降速（0帧延迟预刹车）
        s_straight_confirm = 0;
        float curve_severity = clamp_f((combined_curv - 4.0f) / (curv_ref * 1.4f), 0.0f, 1.0f);
        float err_severity   = clamp_f((fabsf(E) - 5.0f) / 22.0f, 0.0f, 1.0f);
        float severity = (curve_severity > err_severity) ? curve_severity : err_severity;
        planned_speed = speed_base - severity * (speed_base - speed_curve_min);
    }

    // 5. 特殊赛道元素限速保护（优先级最高）
    if(CIRCLE_FLAG_L != FLAG_0 || CIRCLE_FLAG_R != FLAG_0)
    {
        s_straight_confirm = 0;
        float cap = cycle_speed;
        // 入环(FLAG_3)与出环(FLAG_5)拐点降速更稳，防止甩出环岛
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
        if(planned_speed > 14.0f) planned_speed = 14.0f;
    }
    if(ispo != 0)
    {
        s_straight_confirm = 0;
        if(planned_speed > (float)po_speed) planned_speed = (float)po_speed;
    }

    planned_speed = clamp_f(planned_speed, speed_curve_min, speed_straight_max);
    target_speed_cmd = planned_speed;

    // 若上层仅调用图像处理而未运行 motor2_control()，仍以帧级斜坡同步更新 Target_L/R
    if(!s_ramp_driven_by_motor)
    {
        apply_speed_ramp(ACCEL_RATE_PER_5MS * 3.0f, DECEL_RATE_PER_5MS * 3.0f);
    }
}

// 5ms 电机控制周期调用：非对称斜坡限幅（Slew Rate Limiter）
// 杜绝目标速度阶跃跳变，实现直道平滑加速、入弯迅速制动
void velocity_ramp_step(void)
{
    s_ramp_driven_by_motor = 1;
    if(!velocity_auto_enable && !s_stop_requested)
    {
        return;
    }

    apply_speed_ramp(ACCEL_RATE_PER_5MS, s_stop_requested ? STOP_DECEL_PER_5MS : DECEL_RATE_PER_5MS);
}

// 以下保留兼容函数（已移除原版循环内刷屏 tft180_show_int 卡死 Bug）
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
