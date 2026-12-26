#include "zf_common_headfile.h"

// 电机 PWM 输出限幅
#define MOTOR_PWM_MAX           (6000.0f)
// 舵机 PWM 最大偏置与对应的最大前轮物理转角（约 ±30° = 0.5236 rad）
#define SERVO_MAX_PWM_OFFSET    (50.0f)
#define SERVO_MAX_STEER_RAD     (0.5236f)
// 差速最大比例限幅，防止高速过弯外轮超速或内轮倒转失稳
#define ACKERMANN_RATIO_MAX     (0.35f)
// 舵机转角喂给差速的一阶平滑系数（5ms 节拍下时间常数约 20ms，彻底隔离视觉噪声）
#define STEER_DIFF_LPF_ALPHA    (0.22f)

// 是否开启电机控制
boolean motor_open = 1;

// 电机速度环参数（2ms 周期，前馈 + 纯 PI；Kd=0 彻底消除变速"微分核弹"）
float motor_Kff = 160.0f;

float right_closed_loop_Kp = 110.0f;
float right_closed_loop_Ki = 3.5f;
float right_closed_loop_Kd = 0.0f;

float left_closed_loop_Kp  = 110.0f;
float left_closed_loop_Ki  = 3.5f;
float left_closed_loop_Kd  = 0.0f;

float servo_closed_loop_Kp = 0.20f;
float servo_closed_loop_Ki = 0.0f;
float servo_closed_loop_Kd = 4.0f;

float v = 500.0f;
float Target = 18.0f;

float Target_L = 18.0f;
float Target_R = 18.0f;
float pwm_left = 0.0f;
float pwm_right = 0.0f;
float pwm_left_lv = 0.0f;
float pwm_right_lv = 0.0f;
float pwm_servo = 0.0f;
float servo_Target = 80.0f;   // 160x128 标准图像几何中心（可在 UI 中微调以适配实车安装偏置）
float total_central = 80.0f;

// 车辆几何参数（cm）与阿克曼差速
float L = 16.65f;             // 轴距
float B = 15.50f;             // 后轮轮距
float diff_left = 0.0f;
float diff_right = 0.0f;
float angle_diff = 0.0f;      // 等效前轮转角（rad）
float diff_gain = 0.95f;      // 阿克曼差速系数（增强高速弯道转向辅助）
float servo_steer_filtered = 0.0f;
float servo_steer_bias = 0.0f;

// 电机速度闭环内部状态（前馈 + 抗饱和 PI + 测量微分）
static float s_left_i_term = 0.0f;
static float s_left_meas_last = 0.0f;
static float s_right_i_term = 0.0f;
static float s_right_meas_last = 0.0f;

void motor_pid_reset(void)
{
    s_left_i_term = 0.0f;
    s_left_meas_last = 0.0f;
    s_right_i_term = 0.0f;
    s_right_meas_last = 0.0f;
    servo_steer_filtered = 0.0f;
    pwm_left = 0.0f;
    pwm_right = 0.0f;
}

// 修复原版 b = -90/23 导致直道 E=0 时仍有 -3.913 偏置的 Bug
// 将舵机实际输出量（[-50, +50]）零偏置映射为前轮转角（弧度）
float error_to_angle(float servo_cmd)
{
    float clamped = servo_cmd;
    if(clamped > SERVO_MAX_PWM_OFFSET)  clamped = SERVO_MAX_PWM_OFFSET;
    if(clamped < -SERVO_MAX_PWM_OFFSET) clamped = -SERVO_MAX_PWM_OFFSET;
    return (clamped / SERVO_MAX_PWM_OFFSET) * SERVO_MAX_STEER_RAD;
}

// 阿克曼差速公式：
//   左转时 angle_rad > 0 -> 左轮为内轮减速 (1 - ratio)，右轮为外轮加速 (1 + ratio)
//   右转时 angle_rad < 0 -> 左轮为外轮加速 (1 - ratio)，右轮为内轮减速 (1 + ratio)
//   直行时 angle_rad == 0 -> ratio == 0，左右轮严格等速（零偏置）
static float compute_ackermann_ratio(float angle_rad)
{
    float ratio = diff_gain * (B * tanf(angle_rad)) / (2.0f * L);
    if(ratio > ACKERMANN_RATIO_MAX)  ratio = ACKERMANN_RATIO_MAX;
    if(ratio < -ACKERMANN_RATIO_MAX) ratio = -ACKERMANN_RATIO_MAX;
    return ratio;
}

float update_left(float angle_rad)
{
    float ratio = compute_ackermann_ratio(angle_rad);
    diff_left = Target_L * (1.0f - ratio);
    return diff_left;
}

float update_right(float angle_rad)
{
    float ratio = compute_ackermann_ratio(angle_rad);
    diff_right = Target_R * (1.0f + ratio);
    return diff_right;
}

// 通用单轮速度闭环：前馈 Kff * Target + 抗积分饱和 PI + 测量微分（零设定值冲击）
static float motor_speed_loop(float target, float measure,
                              float kp, float ki, float kd,
                              float *i_term, float *meas_last)
{
    float error = target - measure;
    float u_ff  = motor_Kff * target;
    float p_out = kp * error;
    // 微分仅作用于测量值，即使手动将 Kd 调为非零也不会在目标速度变化时触发微分核弹
    float d_out = -kd * (measure - *meas_last);
    *meas_last = measure;

    float pre_out = u_ff + p_out + *i_term + d_out;

    // 条件抗积分饱和：仅在未同向饱和时累加积分
    if(!((pre_out >= MOTOR_PWM_MAX && error > 0.0f) ||
         (pre_out <= -MOTOR_PWM_MAX && error < 0.0f)))
    {
        *i_term += ki * error;
        if(*i_term > MOTOR_PWM_MAX * 0.75f)  *i_term = MOTOR_PWM_MAX * 0.75f;
        if(*i_term < -MOTOR_PWM_MAX * 0.75f) *i_term = -MOTOR_PWM_MAX * 0.75f;
    }

    // 停车死区保护：目标为 0 且车轮基本静止时泄放积分，避免原地抖动
    if(fabsf(target) < 0.1f && fabsf(measure) < 0.5f)
    {
        *i_term *= 0.85f;
        return 0.0f;
    }

    float output = u_ff + p_out + *i_term + d_out;
    if(output > MOTOR_PWM_MAX)  output = MOTOR_PWM_MAX;
    if(output < -MOTOR_PWM_MAX) output = -MOTOR_PWM_MAX;
    return output;
}

float Incremental_right(float target_val, float measure_val)
{
    return motor_speed_loop(target_val, measure_val,
                            right_closed_loop_Kp, right_closed_loop_Ki, right_closed_loop_Kd,
                            &s_right_i_term, &s_right_meas_last);
}

float Incremental_left(float target_val, float measure_val)
{
    return motor_speed_loop(target_val, measure_val,
                            left_closed_loop_Kp, left_closed_loop_Ki, left_closed_loop_Kd,
                            &s_left_i_term, &s_left_meas_last);
}

float Positional_left(float target_val, float measure_val)
{
    return Incremental_left(target_val, measure_val);
}

float Positional_servo(float target_val, float measure_val)
{
    float error, p_out, i_out, d_out;
    static float error_sum = 0.0f, error_last = 0.0f;

    error = target_val - measure_val;
    error_sum += error;

    if(error_sum > 55.0f)  error_sum = 55.0f;
    if(error_sum < -55.0f) error_sum = -55.0f;

    p_out = servo_closed_loop_Kp * error;
    i_out = servo_closed_loop_Ki * error_sum;
    d_out = servo_closed_loop_Kd * (error - error_last);

    float pid_output = p_out + i_out + d_out;

    if(pid_output > 50.0f)  pid_output = 50.0f;
    if(pid_output < -50.0f) pid_output = -50.0f;

    error_last = error;
    return pid_output;
}

void motor_control(void)
{
    velocity_ramp_step();
    servo_steer_filtered += STEER_DIFF_LPF_ALPHA * (pwm_servo - servo_steer_filtered);
    angle_diff = error_to_angle(servo_steer_filtered);
    diff_left  = update_left(angle_diff);
    diff_right = update_right(angle_diff);

    pwm_left  = Incremental_left(diff_left, speed_left);
    pwm_right = Incremental_right(diff_right, speed_right);

    if(pwm_left > 4000.0f)   pwm_left = 4000.0f;
    if(pwm_left < -4000.0f)  pwm_left = -4000.0f;
    if(pwm_right > 4000.0f)  pwm_right = 4000.0f;
    if(pwm_right < -4000.0f) pwm_right = -4000.0f;

    if(pwm_left >= 0.0f)
    {
        pwm_set_duty(PWM_CH1, (uint32)pwm_left);
        pwm_set_duty(PWM_CH2, 0);
    }
    else
    {
        pwm_set_duty(PWM_CH1, 0);
        pwm_set_duty(PWM_CH2, (uint32)(-pwm_left));
    }

    if(pwm_right >= 0.0f)
    {
        pwm_set_duty(PWM_CH3, (uint32)pwm_right);
        pwm_set_duty(PWM_CH4, 0);
    }
    else
    {
        pwm_set_duty(PWM_CH3, 0);
        pwm_set_duty(PWM_CH4, (uint32)(-pwm_right));
    }
}

void motor2_control(void)    // car2（5ms 定时中断执行）
{
    // 5ms 斜坡限幅平滑更新 Target_L / Target_R（在实车中断与 HIL 仿真中均生效）
    velocity_ramp_step();

    // 差速解耦：基于平滑后的舵机实际转角，而非含噪的原始视觉误差 E
    servo_steer_filtered += STEER_DIFF_LPF_ALPHA * (pwm_servo - servo_steer_filtered);
    angle_diff = error_to_angle(servo_steer_filtered);

    diff_left  = update_left(angle_diff);
    diff_right = update_right(angle_diff);

    pwm_left  = Incremental_left(diff_left, speed_left);
    pwm_right = Incremental_right(diff_right, speed_right);

    if(pwm_left >= 0.0f)
    {
        pwm_set_duty(PWM_CAR2_CH1, (uint32)pwm_left);
        gpio_set_level(PWM_DIR1, 0);
    }
    else
    {
        pwm_set_duty(PWM_CAR2_CH1, (uint32)(-pwm_left));
        gpio_set_level(PWM_DIR1, 1);
    }

    if(pwm_right >= 0.0f)
    {
        pwm_set_duty(PWM_CAR2_CH2, (uint32)pwm_right);
        gpio_set_level(PWM_DIR2, 1);
    }
    else
    {
        pwm_set_duty(PWM_CAR2_CH2, (uint32)(-pwm_right));
        gpio_set_level(PWM_DIR2, 0);
    }
}

void motor_on(void)
{
    pwm_set_duty(PWM_CAR2_CH2, 1000);
    gpio_set_level(PWM_DIR2, 0);
    pwm_set_duty(PWM_CAR2_CH1, 1500);
    gpio_set_level(PWM_DIR1, 0);
}

void motor_off(void)
{
    pwm_set_duty(PWM_CAR2_CH2, 0);
    gpio_set_level(PWM_DIR2, 0);
    pwm_set_duty(PWM_CAR2_CH1, 0);
    gpio_set_level(PWM_DIR1, 0);
}

// 舵机控制（20ms 定时中断执行）：速度自适应前瞻加权中线 + 模糊 PD
void servo_motor_control(void)
{
    // 根据当前实际车速动态调整前瞻中心行：
    //   低速/弯道/环岛 (v <= 16) -> 前瞻偏近 (row ≈ 74)，贴弯精准不切内角
    //   高速直道 (v >= 32)       -> 前瞻偏远 (row ≈ 46)，提前预判弯道、高速稳如直线
    float avg_spd = 0.5f * (speed_left + speed_right);
    float spd_norm = (avg_spd - 16.0f) / 16.0f;
    if(spd_norm < 0.0f) spd_norm = 0.0f;
    if(spd_norm > 1.0f) spd_norm = 1.0f;

    int look_center = (int)(74.0f - 28.0f * spd_norm);
    // 环岛内部或可见视野较短时自动收近前瞻，确保落在有效赛道行内
    if(CIRCLE_FLAG_L != FLAG_0 || CIRCLE_FLAG_R != FLAG_0)
    {
        if(look_center < 68) look_center = 68;
    }

    int valid_top = (int)hightest + 4;
    if(valid_top < 15) valid_top = 15;
    if(valid_top > image_h - 24) valid_top = image_h - 24;

    if(look_center < valid_top + 10) look_center = valid_top + 10;
    if(look_center > image_h - 18)   look_center = image_h - 18;

    int row_start = look_center - 16;
    int row_end   = look_center + 16;
    if(row_start < valid_top)     row_start = valid_top;
    if(row_end > image_h - 6)     row_end   = image_h - 6;

    // 三角加权平均：前瞻中心权重最高，远离中心线性衰减
    float weighted_sum = 0.0f;
    float weight_total = 0.0f;
    for(int i = row_start; i <= row_end; i++)
    {
        int dist = (i >= look_center) ? (i - look_center) : (look_center - i);
        float w = (float)(18 - dist);
        if(w < 1.0f) w = 1.0f;
        weighted_sum += w * (float)trackline[i];
        weight_total += w;
    }

    if(weight_total > 0.0f)
    {
        total_central = weighted_sum / weight_total;
    }

    Target = 0.5f * (Target_L + Target_R);

    float cmd = getServoOutput(servo_Target, total_central) + servo_steer_bias;
    if(cmd > SERVO_MAX_PWM_OFFSET)  cmd = SERVO_MAX_PWM_OFFSET;
    if(cmd < -SERVO_MAX_PWM_OFFSET) cmd = -SERVO_MAX_PWM_OFFSET;
    pwm_servo = cmd;

    int32 duty = (int32)duty_servo_init + (int32)pwm_servo;
    if(duty < (int32)duty_servo_init - (int32)SERVO_MAX_PWM_OFFSET)
        duty = (int32)duty_servo_init - (int32)SERVO_MAX_PWM_OFFSET;
    if(duty > (int32)duty_servo_init + (int32)SERVO_MAX_PWM_OFFSET)
        duty = (int32)duty_servo_init + (int32)SERVO_MAX_PWM_OFFSET;

    pwm_set_duty(S_MOTOR_PIN, (uint32)duty);
}
