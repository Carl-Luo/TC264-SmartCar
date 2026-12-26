#include "zf_common_headfile.h"

// 模糊 PD 舵机参数（支持 UI 实时调节，已针对高速椭圆极限弯道整定）
float kp_m = 4.20f;     // 动态最大 Kp（增强高侧向G下弯道转向抓地响应）
float kd_m = 16.00f;    // 动态最大 Kd（强阻尼抑制高速直道与出弯振荡）
float E = 0.0f;
float EC = 0.0f;

static float s_err_last = 0.0f;
static float s_ec_filtered = 0.0f;
static uint8 s_pid_inited = 0;

void servo_pid_reset(void)
{
    s_err_last = 0.0f;
    s_ec_filtered = 0.0f;
    s_pid_inited = 0;
    E = 0.0f;
    EC = 0.0f;
}

// 舵机模糊 PD 控制函数
// 符号约定：Target ≈ 80, Measure = 加权中线 X (0=左, 160=右)
//   中线偏左 (Measure < Target) -> error > 0 -> 返回正值 -> duty_servo_init + pwm_servo (左转)
//   中线偏右 (Measure > Target) -> error < 0 -> 返回负值 -> duty_servo_init + pwm_servo (右转)
float getServoOutput(float Target, float Measure)
{
    float error = Target - Measure;
    float raw_ec = 0.0f;

    if(!s_pid_inited)
    {
        s_err_last = error;
        s_ec_filtered = 0.0f;
        s_pid_inited = 1;
    }
    else
    {
        raw_ec = error - s_err_last;
        // 轻度一阶低通滤除单像素量化抖动，防止高速直道舵机高频抽动
        s_ec_filtered = 0.70f * raw_ec + 0.30f * s_ec_filtered;
    }

    E  = error;
    EC = s_ec_filtered;

    float Kp = KP_Fuzzy(E, EC);
    float Kd = Kd_Fuzzy(EC);

    // 速度自适应阻尼补偿：车速越高适当提高阻尼，抑制高速直道画龙与入弯超调
    float avg_spd = 0.5f * (speed_left + speed_right);
    float spd_damping = 1.0f;
    if(avg_spd > 20.0f)
    {
        spd_damping = 1.0f + 0.035f * (avg_spd - 20.0f);
        if(spd_damping > 1.55f) spd_damping = 1.55f;
    }

    float output = Kp * E + (Kd * spd_damping) * EC;
    s_err_last = error;

    if(output > 50.0f)  output = 50.0f;
    if(output < -50.0f) output = -50.0f;

    return output;
}

// 模糊 KP：修复原版中心区间 rule_p[3][3]=0 导致直道零恢复力"画龙"的缺陷
float KP_Fuzzy(float err, float ec)
{
    static const int rule_p[7][7] =
    {
        { 6 , 6 , 5 , 5 , 4 , 3 , 3 }, // -45
        { 6 , 5 , 4 , 4 , 3 , 2 , 2 }, // -25
        { 5 , 4 , 3 , 3 , 2 , 2 , 3 }, // -10
        { 3 , 2 , 2 , 2 , 2 , 2 , 3 }, //   0 (中心保底 Kp = 2/6 * kp_m，杜绝直道漂移)
        { 3 , 2 , 2 , 3 , 3 , 4 , 5 }, // +10
        { 2 , 2 , 3 , 4 , 4 , 5 , 6 }, // +25
        { 3 , 3 , 4 , 5 , 5 , 6 , 6 }, // +45
    };

    static const float EFF[7] = {-45.0f, -25.0f, -10.0f, 0.0f, 10.0f, 25.0f, 45.0f};
    static const float DFF[7] = {-20.0f, -12.0f,  -5.0f, 0.0f,  5.0f, 12.0f, 20.0f};
    float UFF[7];
    uint8 i2;

    for(i2 = 0; i2 < 7; i2++)
    {
        UFF[i2] = (kp_m / 6.0f) * (float)i2;
    }

    float PF[2] = {0.0f, 0.0f};
    float DF[2] = {0.0f, 0.0f};
    float UF[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int Pn = 0, Dn = 0;
    int Un[4] = {0, 0, 0, 0};

    // E 隶属度区间映射（确保 Pn+2 与 Pn+3 始终在 [0, 6] 合法范围内）
    if(err <= EFF[0])
    {
        Pn = -2;
        PF[0] = 1.0f;
    }
    else if(err >= EFF[6])
    {
        Pn = 3;
        PF[0] = 0.0f;
    }
    else if(err <= EFF[1]) { Pn = -2; PF[0] = (EFF[1] - err) / (EFF[1] - EFF[0]); }
    else if(err <= EFF[2]) { Pn = -1; PF[0] = (EFF[2] - err) / (EFF[2] - EFF[1]); }
    else if(err <= EFF[3]) { Pn =  0; PF[0] = (EFF[3] - err) / (EFF[3] - EFF[2]); }
    else if(err <= EFF[4]) { Pn =  1; PF[0] = (EFF[4] - err) / (EFF[4] - EFF[3]); }
    else if(err <= EFF[5]) { Pn =  2; PF[0] = (EFF[5] - err) / (EFF[5] - EFF[4]); }
    else                   { Pn =  3; PF[0] = (EFF[6] - err) / (EFF[6] - EFF[5]); }
    PF[1] = 1.0f - PF[0];

    // EC 隶属度区间映射
    if(ec <= DFF[0])
    {
        Dn = -2;
        DF[0] = 1.0f;
    }
    else if(ec >= DFF[6])
    {
        Dn = 3;
        DF[0] = 0.0f;
    }
    else if(ec <= DFF[1]) { Dn = -2; DF[0] = (DFF[1] - ec) / (DFF[1] - DFF[0]); }
    else if(ec <= DFF[2]) { Dn = -1; DF[0] = (DFF[2] - ec) / (DFF[2] - DFF[1]); }
    else if(ec <= DFF[3]) { Dn =  0; DF[0] = (DFF[3] - ec) / (DFF[3] - DFF[2]); }
    else if(ec <= DFF[4]) { Dn =  1; DF[0] = (DFF[4] - ec) / (DFF[4] - DFF[3]); }
    else if(ec <= DFF[5]) { Dn =  2; DF[0] = (DFF[5] - ec) / (DFF[5] - DFF[4]); }
    else                  { Dn =  3; DF[0] = (DFF[6] - ec) / (DFF[6] - DFF[5]); }
    DF[1] = 1.0f - DF[0];

    Un[0] = rule_p[Pn + 2][Dn + 2];
    Un[1] = rule_p[Pn + 3][Dn + 2];
    Un[2] = rule_p[Pn + 2][Dn + 3];
    Un[3] = rule_p[Pn + 3][Dn + 3];

    UF[0] = (PF[0] <= DF[0]) ? PF[0] : DF[0];
    UF[1] = (PF[1] <= DF[0]) ? PF[1] : DF[0];
    UF[2] = (PF[0] <= DF[1]) ? PF[0] : DF[1];
    UF[3] = (PF[1] <= DF[1]) ? PF[1] : DF[1];

    // 同输出语言值取大
    for(int a = 0; a < 4; a++)
    {
        for(int b = a + 1; b < 4; b++)
        {
            if(Un[a] == Un[b])
            {
                if(UF[a] > UF[b]) UF[b] = 0.0f;
                else              UF[a] = 0.0f;
            }
        }
    }

    float num = UF[0] * UFF[Un[0]] + UF[1] * UFF[Un[1]]
              + UF[2] * UFF[Un[2]] + UF[3] * UFF[Un[3]];
    float den = UF[0] + UF[1] + UF[2] + UF[3];

    return (den > 1e-6f) ? (num / den) : UFF[2];
}

// 一阶模糊 KD
int rule_d[7] = { 6, 5, 3, 2, 3, 5, 6 };

float Kd_Fuzzy(float ec)
{
    static const float DFF[7] = {-20.0f, -12.0f, -5.0f, 0.0f, 5.0f, 12.0f, 20.0f};
    float UFF[7];
    uint8 i;

    for(i = 0; i < 7; i++)
    {
        UFF[i] = (kd_m / 6.0f) * (float)i;
    }

    float degree_left = 0.0f, degree_right = 0.0f;
    uint8 idx_l = 0, idx_r = 0;

    if(ec <= DFF[0])
    {
        degree_left = 1.0f;
        idx_l = 0;
        idx_r = 0;
    }
    else if(ec >= DFF[6])
    {
        degree_left = 1.0f;
        idx_l = 6;
        idx_r = 6;
    }
    else
    {
        for(i = 0; i < 6; i++)
        {
            if(ec >= DFF[i] && ec < DFF[i + 1])
            {
                degree_left  = (DFF[i + 1] - ec) / (DFF[i + 1] - DFF[i]);
                degree_right = 1.0f - degree_left;
                idx_l = i;
                idx_r = i + 1;
                break;
            }
        }
    }

    return UFF[rule_d[idx_l]] * degree_left + UFF[rule_d[idx_r]] * degree_right;
}
