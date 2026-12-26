#include "getspeed.h"

float speed_left = 0.0f;
float speed_right = 0.0f;

float sum_left = 0.0f;
float sum_right = 0.0f;
float sum_po = 0.0f;
float total_distance_pulses = 0.0f;

float encoder_left = 0.0f;
float encoder_right = 0.0f;

int16 Distance_Integral = 0;

// 保留接口以兼容旧调用，但绝不再直接读取硬件编码器寄存器（已统一在 getspeed 单源累加）
void caculate_left(void)
{
}

void caculate_right(void)
{
}

void caculate_po(void)
{
}

void odometry_reset(void)
{
    sum_left = 0.0f;
    sum_right = 0.0f;
}

// 5ms 单源编码器读取与清零：同一份脉冲增量同时喂给速度环和里程累计
void getspeed(void)
{
    int16 raw_left  = -encoder_get_count(ENCODER_QUADDEC);
    encoder_clear_count(ENCODER_QUADDEC);

    int16 raw_right =  encoder_get_count(ENCODER_DIR);
    encoder_clear_count(ENCODER_DIR);

    encoder_left  = (float)raw_left;
    encoder_right = (float)raw_right;

    // 将 5ms 增量折算到统一速度刻度（等效 pulses/2ms），并做轻度一阶低通滤波
    float inst_left  = encoder_left  * SPEED_UNIT_SCALE;
    float inst_right = encoder_right * SPEED_UNIT_SCALE;

    speed_left  = SPEED_LPF_ALPHA * inst_left  + (1.0f - SPEED_LPF_ALPHA) * speed_left;
    speed_right = SPEED_LPF_ALPHA * inst_right + (1.0f - SPEED_LPF_ALPHA) * speed_right;

    // 单源里程积分（单位：真实编码器脉冲数，无双中断争抢失真）
    float avg_pulse = 0.5f * (encoder_left + encoder_right);
    total_distance_pulses += avg_pulse;
    Distance_Integral = (int16)total_distance_pulses;

    if(sum_speed_flag == 1)
    {
        sum_left  += encoder_left;
        sum_right += encoder_right;
    }
    if(sum_po_flag == 1)
    {
        sum_po += avg_pulse;
    }
}

void pwmset(void)
{
    if(is_motor_on == 1)
    {
        pwm_set_duty(PWM_CAR2_CH2, 2000);
        gpio_set_level(PWM_DIR2, 1);
        pwm_set_duty(PWM_CAR2_CH1, 2000);
        gpio_set_level(PWM_DIR1, 0);
    }
    else
    {
        pwm_set_duty(PWM_CAR2_CH2, 0);
        gpio_set_level(PWM_DIR2, 1);
        pwm_set_duty(PWM_CAR2_CH1, 0);
        gpio_set_level(PWM_DIR1, 0);
    }
}

float smooth_speed_realtime(float current_speed, float *history_speed, int size)
{
    if(size <= 0 || history_speed == NULL)
    {
        return current_speed;
    }
    float sum = 0.0f;
    for(int i = 0; i < size - 1; i++)
    {
        history_speed[i] = history_speed[i + 1];
    }
    history_speed[size - 1] = current_speed;
    for(int i = 0; i < size; i++)
    {
        sum += history_speed[i];
    }
    return sum / (float)size;
}
