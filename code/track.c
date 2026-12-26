#include "track.h"
#include "image.h"

uint8 trackline[MT9V03X_H];
float road_half_width[MT9V03X_H];

float average_point = 80.0f;
float moveMidLine = 0.0f;
enum track_type_e track_type = TRACK_MID;

static uint8 s_road_width_inited = 0;

// 初始化透视半路宽经验曲线（顶部窄、底部宽，并在直道运行中自动慢速自校准）
void track_init_road_width(void)
{
    for(int i = 0; i < MT9V03X_H; i++)
    {
        // 行 0 -> 约 14 px，行 127 -> 约 62 px
        road_half_width[i] = 14.0f + (48.0f * (float)i) / (float)(MT9V03X_H - 1);
    }
    s_road_width_inited = 1;
}

// 在正常双边线均有效且无特殊元素时，慢速自适应更新每一行的真实透视半路宽
void track_update_road_width(void)
{
    if(!s_road_width_inited)
    {
        track_init_road_width();
    }

    if(CIRCLE_FLAG_L != FLAG_0 || CIRCLE_FLAG_R != FLAG_0 ||
       CIRCLE_FLAG_CROSS != FLAG_0 || BIZHANG_FLAG != 0)
    {
        return;
    }

    int start_y = (int)hightest + 6;
    if(start_y < 15) start_y = 15;

    for(int i = start_y; i < MT9V03X_H - 2; i++)
    {
        if(ImageSide[i][0] > border_min + 3 && ImageSide[i][1] < border_max - 3 &&
           ImageSide[i][1] > ImageSide[i][0] + 10)
        {
            float meas_half = 0.5f * (float)(ImageSide[i][1] - ImageSide[i][0]);
            // 仅接受与当前估计偏差合理的测量值，避免偶发干扰污染半宽表
            if(meas_half >= 8.0f && meas_half <= 74.0f &&
               fabsf(meas_half - road_half_width[i]) < 14.0f)
            {
                road_half_width[i] = 0.96f * road_half_width[i] + 0.04f * meas_half;
            }
        }
    }
}

static uint8 clamp_col(float x)
{
    if(x < 0.0f) return 0;
    if(x > (float)(MT9V03X_W - 1)) return (uint8)(MT9V03X_W - 1);
    return (uint8)(x + 0.5f);
}

// 将本帧最新边线/中线转换为循迹跟踪线（修复原版定常数偏移与 >160 越界 Bug）
void switch_trackline(void)
{
    if(!s_road_width_inited)
    {
        track_init_road_width();
    }

    if(track_type == TRACK_MID)
    {
        for(int i = 0; i < MT9V03X_H; i++)
        {
            // 环岛内部巡航时仅在单侧外墙真正丢线贴边时按内环壁推算中线，保留正常双边段的中线平滑度
            if(CIRCLE_FLAG_R == FLAG_4 && ImageSide[i][0] <= border_min + 2 && ImageSide[i][1] < border_max - 2)
            {
                trackline[i] = clamp_col((float)ImageSide[i][1] - road_half_width[i] - moveMidLine);
            }
            else if(CIRCLE_FLAG_L == FLAG_4 && ImageSide[i][1] >= border_max - 2 && ImageSide[i][0] > border_min + 2)
            {
                trackline[i] = clamp_col((float)ImageSide[i][0] + road_half_width[i] - moveMidLine);
            }
            else
            {
                trackline[i] = clamp_col((float)center_line[i] - moveMidLine);
            }
        }
    }
    else if(track_type == TRACK_LEFT)
    {
        for(int i = 0; i < MT9V03X_H; i++)
        {
            uint8 lx = ImageSide[i][0];
            // 左环岛入/出环(FLAG_3/5)期间，若左侧开口丢线贴边，用受控引导边界(x=12)替代x=1，防止瞬间打满死角
            if((CIRCLE_FLAG_L == FLAG_3 || CIRCLE_FLAG_L == FLAG_5) && lx <= border_min + 3)
            {
                lx = 12;
            }
            trackline[i] = clamp_col((float)lx + road_half_width[i] - moveMidLine);
        }
    }
    else if(track_type == TRACK_RIGHT)
    {
        for(int i = 0; i < MT9V03X_H; i++)
        {
            uint8 rx = ImageSide[i][1];
            // 右环岛入/出环(FLAG_3/5)期间，若右侧开口丢线贴边，用受控引导边界(x=148)替代x=158，实现柔顺弧线入环
            if((CIRCLE_FLAG_R == FLAG_3 || CIRCLE_FLAG_R == FLAG_5) && rx >= border_max - 3)
            {
                rx = 148;
            }
            trackline[i] = clamp_col((float)rx - road_half_width[i] - moveMidLine);
        }
    }
}

void get_average_point(void)
{
    float sum = 0.0f;
    for(int i = 69; i >= 60; i--)
    {
        sum += (float)center_line[i];
    }
    average_point = sum * 0.1f;
}

void choose_tracktype(enum track_type_e TRACK_TYPE)
{
    track_type = TRACK_TYPE;
}
