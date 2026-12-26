//-------------------------------------------------------------------------------------------------------------------
//  简介:八邻域图像处理

//------------------------------------------------------------------------------------------------------------------
#include "image.h"

/*
函数名称：int my_abs(int value)
功能说明：求绝对值
参数说明：
函数返回：绝对值
修改时间：2022年9月8日
备    注：
example：  my_abs( x)；
 */
int my_abs(int value)
{
if(value>=0) return value;
else return -value;
}

int16 limit_a_b(int16 x, int a, int b)
{
    if(x<a) x = a;
    if(x>b) x = b;
    return x;
}

/*
函数名称：int16 limit(int16 x, int16 y)
功能说明：求x,y中的最小值
参数说明：
函数返回：返回两值中的最小值
修改时间：2022年9月8日
备    注：
example：  limit( x,  y)
 */
int16 limit1(int16 x, int16 y)
{
    if (x > y)             return y;
    else if (x < -y)       return -y;
    else                return x;
}


/*变量声明*/
uint8 original_image[image_h][image_w];
uint8 image_thereshold;//图像分割阈值
//------------------------------------------------------------------------------------------------------------------
//  @brief      获得一副灰度图像，并且压缩图像
//  @since      v1.0
//------------------------------------------------------------------------------------------------------------------
void Get_image(uint8(*mt9v03x_image)[image_w])
{
#define use_num     1   //1就是不压缩，2就是压缩一倍
    uint8 i = 0, j = 0, row = 0, line = 0;
    for (i = 0; i < image_h; i += use_num)          //
    {
        for (j = 0; j <image_w; j += use_num)     //
        {
            original_image[row][line] = mt9v03x_image[i][j];//这里的参数填写你的摄像头采集到的图像
            line++;
        }
        line = 0;
        row++;
    }
}
//------------------------------------------------------------------------------------------------------------------
//  @brief     快速子采样大津法（支持任意局部区域，2x2 子采样提速4倍，修复原版 MaxValue 判定笔误）
//  @since      v2.0
//------------------------------------------------------------------------------------------------------------------
uint8 otsuThreshold_region(const uint8 *image, uint16 stride, uint16 width, uint16 row_start, uint16 row_end)
{
    int HistGram[256] = {0};
    uint32 Amount = 0;
    uint32 PixelBack = 0;
    uint32 PixelIntegralBack = 0;
    uint32 PixelIntegral = 0;
    int32 PixelIntegralFore = 0;
    int32 PixelFore = 0;
    double OmegaBack = 0.0, OmegaFore = 0.0, MicroBack = 0.0, MicroFore = 0.0, SigmaB = -1.0, Sigma = 0.0;
    uint16 MinValue = 0, MaxValue = 255;
    uint8 Threshold = 128;

    // 2x2 隔点采样统计直方图，极大降低计算耗时
    for(uint16 y = row_start; y < row_end; y += 2)
    {
        const uint8 *row_ptr = image + y * stride;
        for(uint16 x = 0; x < width; x += 2)
        {
            HistGram[row_ptr[x]]++;
        }
    }

    for(MinValue = 0; MinValue < 255 && HistGram[MinValue] == 0; MinValue++) ;
    for(MaxValue = 255; MaxValue > MinValue && HistGram[MaxValue] == 0; MaxValue--) ;

    if(MaxValue == MinValue)
    {
        return (uint8)MaxValue;
    }
    if(MinValue + 1 == MaxValue)
    {
        return (uint8)MinValue;
    }

    for(uint16 g = MinValue; g <= MaxValue; g++)
    {
        Amount += (uint32)HistGram[g];
        PixelIntegral += (uint32)HistGram[g] * (uint32)g;
    }

    for(uint16 g = MinValue; g < MaxValue; g++)
    {
        PixelBack += (uint32)HistGram[g];
        PixelFore = (int32)(Amount - PixelBack);
        if(PixelBack == 0 || PixelFore <= 0) continue;

        OmegaBack = (double)PixelBack / (double)Amount;
        OmegaFore = (double)PixelFore / (double)Amount;
        PixelIntegralBack += (uint32)HistGram[g] * (uint32)g;
        PixelIntegralFore = (int32)PixelIntegral - (int32)PixelIntegralBack;
        MicroBack = (double)PixelIntegralBack / (double)PixelBack;
        MicroFore = (double)PixelIntegralFore / (double)PixelFore;
        Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore);
        if(Sigma > SigmaB)
        {
            SigmaB = Sigma;
            Threshold = (uint8)g;
        }
    }
    return Threshold;
}

uint8 otsuThreshold(uint8 *image, uint16 col, uint16 row)
{
    return otsuThreshold_region(image, col, col, 0, row);
}

//------------------------------------------------------------------------------------------------------------------
//  @brief      分带自适应大津二值化 + 差比和局部对比度保护（直接读取 mt9v03x_image，零冗余拷贝）
//  @since      v2.0
//------------------------------------------------------------------------------------------------------------------
uint8 bin_image[image_h][image_w]; // 二值化图像数组
#define NUM_OTSU_BANDS  4

void turn_to_bin(void)
{
    // 1. 先求全图全局阈值作为兜底参考
    uint8 global_th = otsuThreshold_region(&mt9v03x_image[0][0], image_w, image_w, 0, image_h);
    image_thereshold = global_th;

    // 2. 分成 4 条水平带分别计算局部阈值，抗远处/近处光照不均与反光
    uint8 band_th[NUM_OTSU_BANDS];
    uint16 band_h = image_h / NUM_OTSU_BANDS;
    for(uint8 b = 0; b < NUM_OTSU_BANDS; b++)
    {
        uint16 y0 = b * band_h;
        uint16 y1 = (b == NUM_OTSU_BANDS - 1) ? image_h : (uint16)((b + 1) * band_h);

        // 检查该带动态范围，若过窄（如全白反光或全黑）则沿用全局阈值
        uint8 bmin = 255, bmax = 0;
        for(uint16 y = y0; y < y1; y += 4)
        {
            for(uint16 x = 0; x < image_w; x += 4)
            {
                uint8 px = mt9v03x_image[y][x];
                if(px < bmin) bmin = px;
                if(px > bmax) bmax = px;
            }
        }

        if((int)bmax - (int)bmin < 28)
        {
            band_th[b] = global_th;
        }
        else
        {
            uint8 local_th = otsuThreshold_region(&mt9v03x_image[0][0], image_w, image_w, y0, y1);
            // 限幅在全局阈值 ±25 内，防止某带异常跳变
            int diff = (int)local_th - (int)global_th;
            if(diff > 25)  local_th = (uint8)(global_th + 25);
            if(diff < -25) local_th = (uint8)((int)global_th - 25);
            band_th[b] = local_th;
        }
    }

    // 3. 按行线性插值阈值并二值化
    for(uint16 i = 0; i < image_h; i++)
    {
        uint16 band_center_offset = band_h / 2;
        uint8 row_th;
        if(i <= band_center_offset)
        {
            row_th = band_th[0];
        }
        else if(i >= image_h - band_center_offset)
        {
            row_th = band_th[NUM_OTSU_BANDS - 1];
        }
        else
        {
            uint16 pos = i - band_center_offset;
            uint8 b0 = (uint8)(pos / band_h);
            if(b0 >= NUM_OTSU_BANDS - 1) b0 = NUM_OTSU_BANDS - 2;
            uint16 rem = pos - (uint16)b0 * band_h;
            row_th = (uint8)(((uint32)band_th[b0] * (band_h - rem) + (uint32)band_th[b0 + 1] * rem) / band_h);
        }

        for(uint16 j = 0; j < image_w; j++)
        {
            bin_image[i][j] = (mt9v03x_image[i][j] > row_th) ? white_pixel : black_pixel;
        }
    }
}

// 轻量 3x3 孤立噪点剔除（专用于实心二值图，仅消除<=2个邻域的孤立小白点与>=7个邻域的1px黑孔，完全不腐蚀真实赛道边线）
static void despeckle_binary(void)
{
    uint8 prev_row[image_w];
    uint8 curr_row[image_w];

    memcpy(prev_row, bin_image[0], image_w);
    memcpy(curr_row, bin_image[1], image_w);

    for(uint16 i = 1; i < image_h - 1; i++)
    {
        for(uint16 j = 1; j < image_w - 1; j++)
        {
            uint16 w_sum = (uint16)prev_row[j - 1] + (uint16)prev_row[j] + (uint16)prev_row[j + 1]
                         + (uint16)curr_row[j - 1]                       + (uint16)curr_row[j + 1]
                         + (uint16)bin_image[i + 1][j - 1] + (uint16)bin_image[i + 1][j] + (uint16)bin_image[i + 1][j + 1];

            if(curr_row[j] == white_pixel && w_sum <= (uint16)(255 * 2))
            {
                bin_image[i][j] = black_pixel;
            }
            else if(curr_row[j] == black_pixel && w_sum >= (uint16)(255 * 7))
            {
                bin_image[i][j] = white_pixel;
            }
        }
        memcpy(prev_row, curr_row, image_w);
        memcpy(curr_row, bin_image[i + 1], image_w);
    }
}

// 差比和灰度边缘兜底扫描：当强反光或极端工况导致八邻域起点失败/点数过少时，直接用灰度差比和追踪左右边界
static void dos_gray_fallback_borders(uint8 *out_highest)
{
    int16 center_x = (int16)Mid;
    if(center_x < 15) center_x = 15;
    if(center_x > image_w - 16) center_x = image_w - 16;

    uint8 top_y = image_h - 2;
    for(int y = image_h - 2; y >= 4; y--)
    {
        int16 lx = border_min;
        int16 rx = border_max;
        uint8 found_l = 0, found_r = 0;

        for(int16 x = center_x; x >= 4; x--)
        {
            int16 a = (int16)mt9v03x_image[y][x];
            int16 b = (int16)mt9v03x_image[y][x - 3];
            if((a - b) * 256 > SAR_TH * (a + b + 16))
            {
                lx = x - 1;
                found_l = 1;
                break;
            }
        }
        for(int16 x = center_x; x <= image_w - 5; x++)
        {
            int16 a = (int16)mt9v03x_image[y][x];
            int16 b = (int16)mt9v03x_image[y][x + 3];
            if((a - b) * 256 > SAR_TH * (a + b + 16))
            {
                rx = x + 1;
                found_r = 1;
                break;
            }
        }

        l_border[y] = (uint8)lx;
        r_border[y] = (uint8)rx;
        if(found_l && found_r && rx > lx + 8)
        {
            center_x = (lx + rx) >> 1;
            top_y = (uint8)y;
        }
        else if(found_l || found_r)
        {
            top_y = (uint8)y;
        }
    }
    *out_highest = top_y;
}


/*
函数名称：void get_start_point(uint8 start_row)
功能说明：寻找两个边界的边界点作为八邻域循环的起始点
参数说明：输入任意行数
函数返回：无
修改时间：2022年9月8日
备    注：
example：  get_start_point(image_h-2)
 */
uint8 start_point_l[2] = { 0 };//左边起点的x，y值
uint8 start_point_r[2] = { 0 };//右边起点的x，y值
int Mid = 80;
uint8 get_start_point(uint8 start_row)
{
    uint8 i = 0, l_found = 0, r_found = 0;
    start_point_l[0] = 0;
    start_point_l[1] = 0;
    start_point_r[0] = 0;
    start_point_r[1] = 0;

    int seed_x = Mid;
    if(seed_x <= border_min + 2) seed_x = border_min + 3;
    if(seed_x >= border_max - 2) seed_x = border_max - 3;

    // 若上次 Mid 在当前行正好落在黑点上，则扫描该行最长白段中心作为起点
    if(bin_image[start_row][seed_x] == black_pixel)
    {
        int best_len = 0, best_center = seed_x;
        int cur_start = -1;
        for(int x = border_min; x <= border_max; x++)
        {
            if(bin_image[start_row][x] == white_pixel)
            {
                if(cur_start < 0) cur_start = x;
            }
            else if(cur_start >= 0)
            {
                int len = x - cur_start;
                if(len > best_len)
                {
                    best_len = len;
                    best_center = (cur_start + x - 1) >> 1;
                }
                cur_start = -1;
            }
        }
        if(cur_start >= 0)
        {
            int len = (border_max + 1) - cur_start;
            if(len > best_len)
            {
                best_len = len;
                best_center = (cur_start + border_max) >> 1;
            }
        }
        if(best_len >= 6)
        {
            seed_x = best_center;
        }
    }

    // 从中心往左边找起点
    for(i = (uint8)seed_x; i > border_min; i--)
    {
        start_point_l[0] = i;
        start_point_l[1] = start_row;
        if(bin_image[start_row][i] == 255 && bin_image[start_row][i - 1] == 0)
        {
            l_found = 1;
            break;
        }
    }

    // 从中心往右边找起点
    for(i = (uint8)seed_x; i < border_max; i++)
    {
        start_point_r[0] = i;
        start_point_r[1] = start_row;
        if(bin_image[start_row][i] == 255 && bin_image[start_row][i + 1] == 0)
        {
            r_found = 1;
            break;
        }
    }

    if(l_found && r_found) return 1;
    return 0;
}

/*
函数名称：void search_l_r(uint16 break_flag, uint8(*image)[image_w],uint16 *l_stastic, uint16 *r_stastic,
                            uint8 l_start_x, uint8 l_start_y, uint8 r_start_x, uint8 r_start_y,uint8*hightest)

功能说明：八邻域正式开始找右边点的函数，输入参数有点多，调用的时候不要漏了，这个是左右线一次性找完。
参数说明：
break_flag_r            ：最多需要循环的次数
(*image)[image_w]       ：需要进行找点的图像数组，必须是二值图,填入数组名称即可
                       特别注意，不要拿宏定义名字作为输入参数，否则数据可能无法传递过来
*l_stastic              ：统计左边数据，用来输入初始数组成员的序号和取出循环次数
*r_stastic              ：统计右边数据，用来输入初始数组成员的序号和取出循环次数
l_start_x               ：左边起点横坐标
l_start_y               ：左边起点纵坐标
r_start_x               ：右边起点横坐标
r_start_y               ：右边起点纵坐标
hightest                ：循环结束所得到的最高高度
函数返回：无
修改时间：2022年9月25日
备    注：
example：
    search_l_r((uint16)USE_num,image,&data_stastics_l, &data_stastics_r,start_point_l[0],
                start_point_l[1], start_point_r[0], start_point_r[1],&hightest);
 */
#define USE_num (image_h * 4)   // 足够容纳环岛/十字单边绕行时的全部八邻域边界点

 //存放点的x，y坐标
uint16 points_l[(uint16)USE_num][2] = { {  0 } };//左线
uint16 points_r[(uint16)USE_num][2] = { {  0 } };//右线
uint16 dir_r[(uint16)USE_num] = { 0 };//用来存储右边生长方向
uint16 dir_l[(uint16)USE_num] = { 0 };//用来存储左边生长方向
uint16 data_stastics_l = 0;//统计左边找到点的个数
uint16 data_stastics_r = 0;//统计右边找到点的个数
uint8 hightest = 0;//最高点
void search_l_r(uint16 break_flag, uint8(*image)[image_w], uint16 *l_stastic, uint16 *r_stastic, uint8 l_start_x, uint8 l_start_y, uint8 r_start_x, uint8 r_start_y, uint8*hightest)
{
    uint8 i = 0, j = 0;

    // 左边变量
    uint8 search_filds_l[8][2] = { { 0 } };
    uint8 index_l = 0;
    uint8 temp_l[8][2] = { { 0 } };
    uint8 center_point_l[2] = { l_start_x, l_start_y };
    uint16 l_data_statics = *l_stastic;
    static const int8 seeds_l[8][2] = { {0,  1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1},{1,  0},{1, 1} };

    // 右边变量
    uint8 search_filds_r[8][2] = { { 0 } };
    uint8 center_point_r[2] = { r_start_x, r_start_y };
    uint8 index_r = 0;
    uint8 temp_r[8][2] = { { 0 } };
    uint16 r_data_statics = *r_stastic;
    static const int8 seeds_r[8][2] = { {0,  1},{1,1},{1,0}, {1,-1},{0,-1},{-1,-1}, {-1,  0},{-1, 1} };

    uint8 min_y_l = l_start_y;
    uint8 min_y_r = r_start_y;
    uint8 l_done = 0;
    uint8 r_done = 0;

    while(break_flag--)
    {
        if(l_done && r_done) break;
        if(l_data_statics >= (uint16)(USE_num - 1)) l_done = 1;
        if(r_data_statics >= (uint16)(USE_num - 1)) r_done = 1;
        if(l_done && r_done) break;

        // 同步推进：若两边均未结束，优先步进较低的一方；若某一方已结束，另一方不受阻断继续向上爬线
        uint8 step_l = (!l_done && (r_done || center_point_l[1] >= center_point_r[1])) ? 1 : 0;
        uint8 step_r = (!r_done && (l_done || center_point_r[1] >= center_point_l[1])) ? 1 : 0;

        if(step_l)
        {
            points_l[l_data_statics][0] = center_point_l[0];
            points_l[l_data_statics][1] = center_point_l[1];
            if(center_point_l[1] < min_y_l) min_y_l = center_point_l[1];
            l_data_statics++;

            if(center_point_l[1] <= 2)
            {
                l_done = 1;
            }
            else
            {
                index_l = 0;
                for(i = 0; i < 8; i++)
                {
                    int nx = (int)center_point_l[0] + (int)seeds_l[i][0];
                    int ny = (int)center_point_l[1] + (int)seeds_l[i][1];
                    if(nx < 0) nx = 0;
                    if(nx >= image_w) nx = image_w - 1;
                    if(ny < 0) ny = 0;
                    if(ny >= image_h) ny = image_h - 1;
                    search_filds_l[i][0] = (uint8)nx;
                    search_filds_l[i][1] = (uint8)ny;
                }

                for(i = 0; i < 8; i++)
                {
                    uint8 i_next = (uint8)((i + 1) & 7);
                    if(image[search_filds_l[i][1]][search_filds_l[i][0]] == 0 &&
                       image[search_filds_l[i_next][1]][search_filds_l[i_next][0]] == 255)
                    {
                        temp_l[index_l][0] = search_filds_l[i][0];
                        temp_l[index_l][1] = search_filds_l[i][1];
                        index_l++;
                        dir_l[l_data_statics - 1] = i;
                    }
                }

                if(index_l > 0)
                {
                    center_point_l[0] = temp_l[0][0];
                    center_point_l[1] = temp_l[0][1];
                    for(j = 1; j < index_l; j++)
                    {
                        if(center_point_l[1] > temp_l[j][1])
                        {
                            center_point_l[0] = temp_l[j][0];
                            center_point_l[1] = temp_l[j][1];
                        }
                    }
                }
                else
                {
                    l_done = 1;
                }

                // 仅停止卡住的一侧（检测1点停滞与2点往返震荡），绝不连累另一侧
                if(l_data_statics >= 3 &&
                   ((points_l[l_data_statics - 1][0] == points_l[l_data_statics - 2][0] &&
                     points_l[l_data_statics - 1][1] == points_l[l_data_statics - 2][1]) ||
                    (points_l[l_data_statics - 1][0] == points_l[l_data_statics - 3][0] &&
                     points_l[l_data_statics - 1][1] == points_l[l_data_statics - 3][1])))
                {
                    l_done = 1;
                }
            }
        }

        if(step_r)
        {
            points_r[r_data_statics][0] = center_point_r[0];
            points_r[r_data_statics][1] = center_point_r[1];
            if(center_point_r[1] < min_y_r) min_y_r = center_point_r[1];
            r_data_statics++;

            if(center_point_r[1] <= 2)
            {
                r_done = 1;
            }
            else
            {
                index_r = 0;
                for(i = 0; i < 8; i++)
                {
                    int nx = (int)center_point_r[0] + (int)seeds_r[i][0];
                    int ny = (int)center_point_r[1] + (int)seeds_r[i][1];
                    if(nx < 0) nx = 0;
                    if(nx >= image_w) nx = image_w - 1;
                    if(ny < 0) ny = 0;
                    if(ny >= image_h) ny = image_h - 1;
                    search_filds_r[i][0] = (uint8)nx;
                    search_filds_r[i][1] = (uint8)ny;
                }

                for(i = 0; i < 8; i++)
                {
                    uint8 i_next = (uint8)((i + 1) & 7);
                    if(image[search_filds_r[i][1]][search_filds_r[i][0]] == 0 &&
                       image[search_filds_r[i_next][1]][search_filds_r[i_next][0]] == 255)
                    {
                        temp_r[index_r][0] = search_filds_r[i][0];
                        temp_r[index_r][1] = search_filds_r[i][1];
                        index_r++;
                        dir_r[r_data_statics - 1] = i;
                    }
                }

                if(index_r > 0)
                {
                    center_point_r[0] = temp_r[0][0];
                    center_point_r[1] = temp_r[0][1];
                    for(j = 1; j < index_r; j++)
                    {
                        if(center_point_r[1] > temp_r[j][1])
                        {
                            center_point_r[0] = temp_r[j][0];
                            center_point_r[1] = temp_r[j][1];
                        }
                    }
                }
                else
                {
                    r_done = 1;
                }

                if(r_data_statics >= 3 &&
                   ((points_r[r_data_statics - 1][0] == points_r[r_data_statics - 2][0] &&
                     points_r[r_data_statics - 1][1] == points_r[r_data_statics - 2][1]) ||
                    (points_r[r_data_statics - 1][0] == points_r[r_data_statics - 3][0] &&
                     points_r[r_data_statics - 1][1] == points_r[r_data_statics - 3][1])))
                {
                    r_done = 1;
                }
            }
        }

        // 左右相遇退出
        if(l_data_statics >= 1 && r_data_statics >= 1 &&
           my_abs((int)points_r[r_data_statics - 1][0] - (int)points_l[l_data_statics - 1][0]) < 2 &&
           my_abs((int)points_r[r_data_statics - 1][1] - (int)points_l[l_data_statics - 1][1]) < 2)
        {
            break;
        }
    }

    *hightest = (min_y_l > min_y_r) ? min_y_l : min_y_r;
    *l_stastic = l_data_statics;
    *r_stastic = r_data_statics;
}
/*
函数名称：void get_left(uint16 total_L)
功能说明：从八邻域边界里提取需要的边线
参数说明：
total_L ：找到的点的总数
函数返回：无
修改时间：2022年9月25日
备    注：
example： get_left(data_stastics_l );
 */
 uint8 l_border[image_h];//左线数组
 uint8 r_border[image_h];//右线数组
 uint8 center_line[image_h];//中线数组
 static uint8 l_visited[image_h];
 static uint8 r_visited[image_h];

void get_left(uint16 total_L)
{
    uint16 i, j;
    for(i = 0; i < image_h; i++)
    {
        l_border[i] = border_min;
        l_visited[i] = 0;
    }

    // 记录八邻域爬过的每一行左边界（取最靠内侧/首次上行命中的有效点，不再因单行跳转丢弃后续行）
    for(j = 0; j < total_L; j++)
    {
        uint16 y = points_l[j][1];
        if(y < image_h && !l_visited[y])
        {
            uint16 x = points_l[j][0] + 1;
            if(x > border_max) x = border_max;
            l_border[y] = (uint8)x;
            l_visited[y] = 1;
        }
    }
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      Soble固定阈值
//  @return     void
//  @since      v1.2
//  Sample usage:   sobel(Image_use_zip, Image_use, 60);
//-------------------------------------------------------------------------------------------------------------------
void sobel (uint8 imageIn[image_h][image_w], uint8 imageOut[image_h][image_w], uint8 Threshold)
{
    /** 卷积核大小 */
    short KERNEL_SIZE = 3;
    short xStart = KERNEL_SIZE / 2;
    short xEnd = image_w - KERNEL_SIZE / 2;
    short yStart = KERNEL_SIZE / 2;
    short yEnd = image_h - KERNEL_SIZE / 2;
    short i, j;
    short temp[2];
    for (i = yStart; i < yEnd; i++)
    {
        for (j = xStart; j < xEnd; j++)
        {
            /* 计算不同方向梯度幅值  */
            temp[0] = -(short) imageIn[i - 1][j - 1] + (short) imageIn[i - 1][j + 1]     //{{-1, 0, 1},
            - (short) imageIn[i][j - 1] + (short) imageIn[i][j + 1]                      // {-1, 0, 1},
            - (short) imageIn[i + 1][j - 1] + (short) imageIn[i + 1][j + 1];             // {-1, 0, 1}};

            temp[1] = -(short) imageIn[i - 1][j - 1] + (short) imageIn[i + 1][j - 1]     //{{-1, -1, -1},
            - (short) imageIn[i - 1][j] + (short) imageIn[i + 1][j]                      // { 0,  0,  0},
            - (short) imageIn[i - 1][j + 1] + (short) imageIn[i + 1][j + 1];             // { 1,  1,  1}};

            temp[0] = abs(temp[0]);
            temp[1] = abs(temp[1]);

            /* 找出梯度幅值最大值  */
            if (temp[0] < temp[1])
                temp[0] = temp[1];

            if (temp[0] > Threshold) imageOut[i][j] = 0;
            else    imageOut[i][j] = 255;
        }
    }
}

/*
函数名称：void get_right(uint16 total_R)
功能说明：从八邻域边界里提取需要的边线
参数说明：
total_R  ：找到的点的总数
函数返回：无
修改时间：2022年9月25日
备    注：
example：get_right(data_stastics_r);
 */
void get_right(uint16 total_R)
{
    uint16 i, j;
    for(i = 0; i < image_h; i++)
    {
        r_border[i] = border_max;
        r_visited[i] = 0;
    }

    for(j = 0; j < total_R; j++)
    {
        uint16 y = points_r[j][1];
        if(y < image_h && !r_visited[y])
        {
            int16 x = (int16)points_r[j][0] - 1;
            if(x < border_min) x = border_min;
            r_border[y] = (uint8)x;
            r_visited[y] = 1;
        }
    }
}

// 局部接力续扫：当某侧八邻域因局部噪点/小断口提前停止（或仅单侧爬到顶部），
// 从已有有效行向上在上一行赛道中心/边线邻域内接力搜线，确保不丢上半幅急弯与远端直道
static void continue_borders_upward(uint8 *out_highest)
{
    int seed_mid = (int)Mid;
    if(seed_mid < 10) seed_mid = 10;
    if(seed_mid > image_w - 11) seed_mid = image_w - 11;

    uint8 top_valid = (uint8)(image_h - 2);

    for(int y = image_h - 2; y >= 2; y--)
    {
        if(l_visited[y] && r_visited[y])
        {
            seed_mid = ((int)l_border[y] + (int)r_border[y]) >> 1;
            top_valid = (uint8)y;
            continue;
        }

        // 在上一行中心 ±18px 内寻找白色赛道核心作为本行接力起点
        int start_x = -1;
        if(bin_image[y][seed_mid] == white_pixel)
        {
            start_x = seed_mid;
        }
        else
        {
            for(int d = 1; d <= 18; d++)
            {
                if(seed_mid - d >= border_min && bin_image[y][seed_mid - d] == white_pixel)
                {
                    start_x = seed_mid - d;
                    break;
                }
                if(seed_mid + d <= border_max && bin_image[y][seed_mid + d] == white_pixel)
                {
                    start_x = seed_mid + d;
                    break;
                }
            }
        }

        // 若本行在前景中心附近已完全黑区，说明赛道视野真实到顶
        if(start_x < 0)
        {
            break;
        }

        if(!l_visited[y])
        {
            uint8 lx = border_min;
            for(int x = start_x; x > border_min; x--)
            {
                if(bin_image[y][x] == white_pixel && bin_image[y][x - 1] == black_pixel)
                {
                    lx = (uint8)x;
                    break;
                }
            }
            l_border[y] = lx;
            l_visited[y] = 1;
        }

        if(!r_visited[y])
        {
            uint8 rx = border_max;
            for(int x = start_x; x < border_max; x++)
            {
                if(bin_image[y][x] == white_pixel && bin_image[y][x + 1] == black_pixel)
                {
                    rx = (uint8)x;
                    break;
                }
            }
            r_border[y] = rx;
            r_visited[y] = 1;
        }

        if(r_border[y] > l_border[y] + 4)
        {
            seed_mid = ((int)l_border[y] + (int)r_border[y]) >> 1;
            top_valid = (uint8)y;
        }
        else
        {
            break;
        }
    }

    *out_highest = top_valid;
}


//
uint8 ImageSide[MT9V03X_H][2];//0是左线，1是右线
void get_ImageSide(){
    for(int i =0;i<MT9V03X_H;i++){
        ImageSide[i][0]=l_border[i];
        ImageSide[i][1]=r_border[i];
    }
    Mid = (ImageSide[126][0]+ImageSide[126][1])/2;
}

uint8_t UpdowmSide[2][MT9V03X_W];

/*!
  * @brief    获取边线
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  *
  * @return   是否丢线
  *
  * @note     思路：从距离车头较近的行开始从中间向两边搜线
  *
  * @see
  *
  * @date     2021/11/30 星期二
  */
uint8_t UpdownSideGet(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageOut[2][MT9V03X_W])
{
//    uint8_t i = 0, j = 0;
//    uint8_t last = 60;
//
//    imageOut[0][159] = 0;
//    imageOut[1][159] = 119;
//    /* 用中线比较近的行 判断是否丢线 */
//    for(i = last; i >= 0; i--)
//    {
//        if(!imageInput[i][80])
//        {
//            imageOut[0][80] = i;
//            break;
//        }
//    }
//
//    for(i = last; i < 120; i++)
//    {
//        if(!imageInput[i][80])
//        {
//            imageOut[1][80] = i;
//            break;
//        }
//    }
//
//    /* 中线往左 寻找边线 */
//    for(i = 80-1; i > 0; i--)
//    {
//        imageOut[0][i] = 0;
//        imageOut[1][i] = 119;
//
//        /* 根据边界连续特性 寻找边界 */
//        for(j = imageOut[0][i+1] + 10; j > 0; j--)
//        {
//            if(!imageInput[j][i])
//            {
//                imageOut[0][i] = j;
//                break;
//            }
//        }
//        for(j = imageOut[1][i+1] - 10; j < 120; j++)
//        {
//            if(!imageInput[j][i])
//            {
//                imageOut[1][i] = j;
//                break;
//            }
//        }
//    }
//    /*中线往右 寻找边线*/
//    for(i = 80+1; i < 159; i++)
//        {
//            imageOut[0][i] = 0;
//            imageOut[1][i] = 119;
//
//            /* 根据边界连续特性 寻找边界 */
//            for(j = imageOut[0][i-1] + 10; j > 0; j--)
//            {
//                if(!imageInput[j][i])
//                {
//                    imageOut[0][i] = j;
//                    break;
//                }
//            }
//            for(j = imageOut[1][i-1] - 10; j < 120; j++)
//            {
//                if(!imageInput[j][i])
//                {
//                    imageOut[1][i] = j;
//                    break;
//                }
//            }
//        }
//    return 0;

    int up = 0;
    int down = 1;
    uint8_t i = 0, j = 0;
       uint8_t last = image_h/2;

       imageOut[0][image_w-1] = 0;
       imageOut[1][image_w-1] = image_h-1;
        //从图像中间行    从中到下     从中到上      扫描

       //处理中间单独那一列的上下边线
       for(i = last; i >= 2; i--)
       {
           if(!imageInput[i][image_w/2])
           {
               imageOut[up][image_w/2] = i;
               break;
           }
       }

       for(i = last; i < image_h; i++)
       {
           if(!imageInput[i][image_w/2])
           {
               imageOut[down][image_w/2] = i;
               break;
           }
       }
       //其他列的上下边线
       //从中到左
       for(i = image_w/2-1; i > 2; i--)//遍历每一列
       {
           imageOut[up][i] = 0;
           imageOut[down][i] = image_h-1;

           for(j = imageOut[0][i+1] + 5; j > 0; j--)//一列中的扫描每行  从上列的行数+10开始向上扫描
           {
               if(!imageInput[j][i])
               {
                   imageOut[up][i] = j;
                   break;
               }
           }
           for(j = imageOut[1][i+1] - 5; j < image_h; j++)
           {
               if(!imageInput[j][i])
               {
                   imageOut[down][i] = j;
                   break;
               }
           }
       }

       //从中到右
       for(i = image_w/2+1; i < image_w-1; i++)
           {
               imageOut[up][i] = 0;
               imageOut[down][i] = image_h-1;

               for(j = imageOut[0][i-1] + 5; j > 0; j--)
               {
                   if(!imageInput[j][i])
                   {
                       imageOut[up][i] = j;
                       break;
                   }
               }
               for(j = imageOut[1][i-1] - 5; j < image_h; j++)
               {
                   if(!imageInput[j][i])
                   {
                       imageOut[down][i] = j;
                       break;
                   }
               }
           }
       return 0;
}


//定义膨胀和腐蚀的阈值区间
#define threshold_max   255*5//此参数可根据自己的需求调节
#define threshold_min   255*2//此参数可根据自己的需求调节
void image_filter(uint8(*bin_image)[image_w])//形态学滤波，简单来说就是膨胀和腐蚀的思想
{
    uint16 i, j;
    uint32 num = 0;


    for (i = 1; i < image_h - 1; i++)
    {
        for (j = 1; j < (image_w - 1); j++)
        {
            //统计八个方向的像素值
            num =
                bin_image[i - 1][j - 1] + bin_image[i - 1][j] + bin_image[i - 1][j + 1]
                + bin_image[i][j - 1] + bin_image[i][j + 1]
                + bin_image[i + 1][j - 1] + bin_image[i + 1][j] + bin_image[i + 1][j + 1];


            if (num >= threshold_max && bin_image[i][j] == 0)
            {

                bin_image[i][j] = 255;//白  可以搞成宏定义，方便更改

            }
            if (num <= threshold_min && bin_image[i][j] == 255)
            {

                bin_image[i][j] = 0;//黑

            }

        }
    }

}

/*
函数名称：void image_draw_rectan(uint8(*image)[image_w])
功能说明：给图像画一个黑框
参数说明：uint8(*image)[image_w] 图像首地址
函数返回：无
修改时间：2022年9月8日
备    注：
example： image_draw_rectan(bin_image);
 */
void image_draw_rectan(uint8(*image)[image_w])
{

    uint8 i = 0;
    for (i = 0; i < image_h; i++)
    {
        image[i][0] = 0;
        image[i][1] = 0;
        image[i][image_w - 1] = 0;
        image[i][image_w - 2] = 0;

    }
    for (i = 0; i < image_w; i++)
    {
        image[0][i] = 0;
        image[1][i] = 0;
        //image[image_h-1][i] = 0;

    }
}

/*
函数名称：void image_process(void)
功能说明：最终处理函数
参数说明：无
函数返回：无
修改时间：2022年9月8日
备    注：
example： image_process();
 */
float sobel_yu = 40;
void image_process(void)
{
    uint16 i;

    // 1. 直接基于 mt9v03x_image 进行分带自适应大津二值化 + 3x3 孤立噪点剔除
    turn_to_bin();
    despeckle_binary();
    image_draw_rectan(bin_image); // 画外黑框确保八邻域封闭

    // 2. 清零统计量并提取边界（使用全局 hightest，修复原版局部变量遮蔽 Bug）
    hightest = 0;
    data_stastics_l = 0;
    data_stastics_r = 0;

    uint8 found = get_start_point(image_h - 2);
    if(!found) found = get_start_point(image_h - 6);
    if(!found) found = get_start_point(image_h - 12);

    if(found)
    {
        search_l_r((uint16)USE_num, bin_image, &data_stastics_l, &data_stastics_r,
                   start_point_l[0], start_point_l[1], start_point_r[0], start_point_r[1], &hightest);
        get_left(data_stastics_l);
        get_right(data_stastics_r);
        // 若八邻域在局部断口/噪点处提前退出，接力搜完上方所有有效赛道行
        continue_borders_upward(&hightest);

        // 若单边点数异常稀疏（强反光或极端工况），触发灰度差比和兜底重扫
        if(data_stastics_l < 15 || data_stastics_r < 15)
        {
            dos_gray_fallback_borders(&hightest);
        }
    }
    else
    {
        // 八邻域起点未找到时，启用差比和灰度边缘跟踪兜底
        dos_gray_fallback_borders(&hightest);
    }

    get_ImageSide();

    // 3. 赛道元素识别与补线（可原地修正 ImageSide）
    circleL(hightest, data_stastics_r);
    isPo();
    circleR(hightest, data_stastics_l);
    banmaxian();
    Bizhang_Right();

    // 4. 先计算本帧最新中线，再执行路宽自校准、循迹线切换与连续速度规划（消除原版慢一帧 Bug）
    for(i = 0; i < image_h; i++)
    {
        center_line[i] = (uint8)(((uint16)ImageSide[i][0] + (uint16)ImageSide[i][1]) >> 1);
    }

    track_update_road_width();
    switch_trackline();
    velocity();
}




/*

这里是起点（0.0）***************——>*************x值最大
************************************************************
************************************************************
************************************************************
************************************************************
******************假如这是一副图像*************************
***********************************************************
***********************************************************
***********************************************************
***********************************************************
***********************************************************
***********************************************************
y值最大*******************************************(188.120)

*/







/**  @brief    转向误差  */
sint16 g_sSteeringError = 0;
/**  @brief    丢线标志位  */
uint8_t g_ucIsNoSide = 0;

/**  @brief    主跑行  */
#define ROAD_MAIN_ROW      40

/**  @brief    使用起始行  */
uint8 ROAD_START_ROW = 120; //115

/**  @brief    使用结束行  */
uint8 ROAD_END_ROW = 10; //10

/**  @brief    环岛标志位  */
uint8_t g_ucFlagRoundabout  = 0;

/**  @brief    十字标志位  */
uint8_t g_ucFlagCross  = 0;

/**  @brief    斑马线标志位  */
uint8_t g_ucFlagZebra  = 0;

/**  @brief    Y型岔口标志位  */
uint8_t g_ucFlagFork  = 0;
uint8_t g_ucForkNum  = 0;

/**  @brief    T型岔口标志位  */
uint8_t g_ucFlagT = 0;

uint8_t Servo_P = 12;

uint8 arcN = 3;


/*************************************************************************
 *  函数名称：void CameraCar(void)
 *  功能说明：电磁车双电机差速控制
 -->1.入门算法：简单的分段比例控制算法，教学演示控制算法；
 2.进阶算法：PID典型应用控制算法，教学演示控制算法；
 3.高端算法：改进粒子群协同控制算法；
 *  参数说明：无
 *  函数返回：无
 *  修改时间：2020年10月28日
 *  备    注：驱动2个电机
 *************************************************************************/
static uint8_t g_ucFlagRoundabout_flag = 0;

//环岛元素处理，其中自行修改得参数与小车的速度，误差放大比例有关，需要同学们自己根据实际情况来修改
void CameraCar (void)
{


     if(g_ucFlagRoundabout == 0 && g_ucFlagFork == 0 && g_ucFlagT == 0)
     {
         // 检测环岛
         RoadIsRoundabout(UpdowmSide, bin_image, ImageSide, &g_ucFlagRoundabout);
     }
    if(g_ucFlagRoundabout)
     {
        g_ucFlagRoundabout_flag = 1;
       //   环岛处理

        Servo_P = 12;           //误差放大
        RoundaboutProcess(bin_image, ImageSide, UpdowmSide, &g_ucFlagRoundabout);

     }

/*********************************************************************************************************************************/
/*********************************************************************************************************************************/
//      //十字部分未用到
//     if(g_ucFlagRoundabout == 0 && g_ucFlagCross == 0 && g_ucFlagFork == 0)
//     {
//         /* 检测十字 */
//         RoadIsCross(ImageSide, &g_ucFlagCross);
//     }
//     if(g_ucFlagCross)
//     {
//         /* 十字处理 */
//         CrossProcess(Image_Use, ImageSide, &g_ucFlagCross);
//     }

    /********************************************************************************************/
    /********************************T形路口**********************************************/

//    if(g_ucFlagRoundabout == 0 && g_ucFlagFork == 0 && g_ucFlagT == 0)
//    {
//        //检查T字
//        RoadIsT(UpdowmSide, ImageSide, &g_ucFlagT);
//    }
//    if(g_ucFlagT)
//    {
//        Servo_P = 12;
//        //T字处理
//        TProcess(bin_image, UpdowmSide, ImageSide, &g_ucFlagT);
//    }

     /************************************************************************
       2021/7/19测试代码  Y形路口
       ************************************************************************/
//     if(g_ucFlagRoundabout == 0 && g_ucFlagFork == 0 && g_ucFlagT == 0)
//       {
//           RoadIsFork(UpdowmSide, ImageSide, &g_ucFlagFork, &pointY);
//       }
//     if(g_ucFlagFork == 1)
//     {
//         g_ucForkNum += 1;
//     }
//
//       if(g_ucFlagFork)//遇到岔口
//       {
//
//           Servo_P = 10;
//           // Y字处理
//           ForkProcess(UpdowmSide, ImageSide, &g_ucFlagFork);
//       }
       ////////////////////////车库识别代码///////////////////////////
       ////////////////////////这部分未修改///////////////////////////
     //  if(g_ucFlagRoundabout == 0 && g_ucFlagCross == 0 && g_ucFlagZebra == 0&& g_ucFlagFork == 0)
     //  {
           /* 检测车库 */
     //      RoadIsCross(ImageSide, &g_ucFlagZebra);
     //  }
     //  if(g_ucFlagZebra)
     //  {
     //      ZebraProcess(Image_Use,1,1200);
     //  }


     /* 根据主跑行，求取舵机偏差 */
//     g_sSteeringError = RoadGetSteeringError(ImageSide, ROAD_MAIN_ROW);
//     //偏差放大
//     ServoDuty = g_sSteeringError * Servo_P/10;
//     //偏差限幅
//     if(ServoDuty>170) ServoDuty=170;
//     if(ServoDuty<-170) ServoDuty=-170;
//     //舵机打角
//     ServoCtrl(Servo_Center_Mid-ServoDuty);

}


/*!
  * @brief    判断是否是十字
  *
  * @param    imageSide ： 图像边线信息
  * @param    flag      ： 十字状态信息
  *
  * @return   0：不是， 1：是
  *
  * @note     思路：两条边线距离车头近的行丢线 -- 然后一部分行不丢线  --  接着又丢线 则证明有十字
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
//uint8_t RoadIsCross(uint8_t imageSide[MT9V03X_H][2], uint8_t *flag)
//{
//    int i = 0;
//    uint8_t errR = 0, errF = 0;
//    uint8_t  rightState = 0, leftState = 0;
//    int start[5] = {0, 0, 0, 0, 0}, end[5] = {0, 0, 0, 0, 0};
//    uint8_t count = 0;
//    uint8_t index = 0;
//
//    /* 检测右侧边线距离车头近的行丢线 -- 然后一部分行不丢线  --  接着又丢线 */
//    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
//    {
//        if(imageSide[i][1] == 159)
//            count++;
//        else
//        {
//            if(count > 10 && index < 5)
//            {
//                start[index] = i + count;
//                end[index]   = i;
//                index++;
//            }
//            count = 0;
//        }
//    }
//    if(index > 1)
//    {
//        if(end[0] - start[1] > 10)
//            rightState = 1;
//    }
//    index = 0;
//
//    /* 检测左侧边线距离车头近的行丢线 -- 然后一部分行不丢线  --  接着又丢线 */
//    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
//    {
//        if(imageSide[i][0] == 0)
//            count++;
//        else
//        {
//            if(count > 10 && index < 5)
//            {
//                start[index] = i + count;
//                end[index]   = i;
//                index++;
//            }
//            count = 0;
//        }
//    }
//    if(index > 1)
//    {
//        if(end[0] - start[1] > 10)
//            leftState = 1;
//    }
//
//    if(errR && errF)
//    {
//        count = 0;
//        index = 0;
//        //上线是否右突起
//        for(i = 159-1; i > 0; i--)
//        {
//          if(UpdowmSide[0][i] != 1 && UpdowmSide[0][i+1] != 1)
//          {
//              if(UpdowmSide[0][i] >= UpdowmSide[0][i+1])
//                  index++;
//              else
//                  count++;
//              /* 有弧线 */
//              if(index > 20 && count > 20)
//              {
//                  *flag = 1;
//                  return 1;
//              }
//          }
//          else
//          {
//              index = 0;
//              count = 0;
//          }
//        }
//    }
//
//    return 0;
//
//}
//mt9v03x_image[MT9V03X_H][MT9V03X_W]
uint8_t RoadIsRoundabout(uint8_t Upimage[2][MT9V03X_W], uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t image[MT9V03X_H][2], uint8_t *flag)
{
    uint8_t i = 0;
    uint8_t errL=0, errR=0;
    uint8_t leftState = 0, rightState = 0;
    uint8_t count = 0;
    uint8_t num = 0, py;

//片面的更改，因为所用方法不同。 ！！！！！！！！
    if(RoadUpSide_Mono(5, 120, Upimage))
        return 0;

    /* 从车头往前 左边线是否单调 */
    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
    {
        if(image[i][0] == 0)
            continue;
        if(image[i][0] >= image[i+1][0])    // i是Y坐标值  0 是图像左线X坐标
        {
            num++;
            if(num == 50)
            {
                num = 0;
                leftState = 1;   // 左单调标志
                break;
            }
        }
        else
        {
            num = 0;
        }
        if(i == ROAD_END_ROW+1)  // Y加到11  清0
            num = 0;
    }
    errL = RoundaboutGetArc(image, 1, arcN, &py);
    errR = RoundaboutGetArc(image, 2, arcN, &py);

    /* 右边线是否单调 */
    for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
    {
        if(image[i][1] + 3 < image[i+1][1])
        {
            num++;
            if(num == 50)
            {
                num = 0;
                rightState = 1;
                break;
            }
        }
        if(i == ROAD_END_ROW+1)
            num = 0;
    }

    /* 左边单调， 检测右侧是否是环岛 */
    if(leftState == 1 && rightState == 0 && errL == 0)
    {
        count = 0;

        if(RoundaboutGetArc(image, 2, arcN, &count))//右圆弧检测 (5个连续增 且 5个连续减)
        {
            *flag = 1;
            return 1;
        }
        else
        {
            return 0;
        }
    }

    /* 右边单调， 检测左侧是否是环岛 */
    if(rightState == 1 && leftState == 0)
    {
        count = 0;
        if(RoundaboutGetArc(image, 1, arcN, &count))//左圆弧检测 (5个连续增 且 5个连续减)
        {
            *flag = 2;
            return 2;
        }
    }
    return 0;
}


/*!
  * @brief    环岛补线处理
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageSide  ： 边线数组
  * @param    status     ：环岛标志位   奇数为右环岛，偶数为左环岛（0为结束，左环岛没有修改）
  *
  * @return
  *
  * @note     这里只写了左环岛，右环岛大家可以参考左环岛自己完善
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
uint8 circle_Flag = 0;
void RoundaboutProcess(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageSide[MT9V03X_H][2], uint8_t UpdowmSide[2][MT9V03X_W], uint8_t* state)
{
    uint8_t i = 0, err5 = 0;
    uint8_t pointX = 0, pointY = 0, inc = 0, dec = 0;
    uint8_t flag= 0, Down_flag = 0;
//    uint8_t time=0;
    static uint8_t finderr = 0, Up_flag = 0, err1 = 0;
    switch(*state)      // case1,3,5,7右圆环； case2，4，6，8左圆环；
    {
        /* 发现右环岛 环岛出口处补线 */
      case 1:
          circle_Flag = 1;
        /* 重新确定右边界 */
       // RoundaboutGetSide(bin_image, imageSide, 2);      //!!!!!!!!!!!!zijigaid

        /* 检查弧线 */
        err1 = RoundaboutGetArc(imageSide, 2, arcN, &pointY);
        //弧线容易判断失误，导致状态进入state3，是否加弧线滤波？

        /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
        if(err1)
        {
            pointX = imageSide[pointY][1];
//            UART_PutStr(UART0, "err\r\n");
//
//            /* 准备入环岛 */
//            if((pointY + 10) > 100)
//            {
//                * state = 3;
//            }
            //补线
            ImageAddingLine(imageSide, 2, pointX, pointY, 159, ROAD_START_ROW);
            finderr = 1;
        }
        else
        {
//            time++;
            if(finderr) *state = 3;//准备进入环岛
        }

        break;

        /* 发现左环岛 环岛出口处补线 */
      case 2:
          circle_Flag = 2;
          /* 重新确定左边界 */
         // RoundaboutGetSide(bin_image, imageSide, 1);         //!!!!!!!!!!!!zijigaid

          /* 检查弧线 */
          err1 = RoundaboutGetArc(imageSide, 1, arcN, &pointY);

          /* 有弧线 进行补线 连接弧线最右点 和 图像左下角 */
          if(err1)
          {
              pointX = imageSide[pointY][0];
              ImageAddingLine(imageSide, 1, 160-pointX, 160-pointY, 0, ROAD_START_ROW);
              finderr = 1;
          }
          else
          {
              if(finderr)
                  *state = 4;
          }
        break;


        /* 准备进入环岛， 左补线 */
      case 3:
          circle_Flag = 3;
        /* 重新确定上边界 */
        Roundabout_Get_UpDowmSide(bin_image, UpdowmSide, 1);
        pointY = 0;
        pointX = 0;

        /* 寻找上边界最低点 */
        for(i = 130; i < 150; i++)
        {
            if(UpdowmSide[0][i] > pointY)
            {
                pointX = i;
                pointY = UpdowmSide[0][i];
            }
        }
        if(pointY >= 50)//最低点大于50（根据自己实际情况修改）
        {
            if(RoadUpSide_Mono(5, 100,UpdowmSide) == 1)//上线单调增进入下一步
                *state = 5;
            ImageAddingLine(imageSide, 1, 100+30, 40-10,0, ROAD_START_ROW);//补线（自行修改）
        }
        else
            ImageAddingLine(imageSide, 1, 60, 40-15,0, ROAD_START_ROW); //补线（补线角度自行修改）
        break;

      case 4:
          circle_Flag = 4;
          /* 重新确定上边界 */
          Roundabout_Get_UpDowmSide(bin_image, UpdowmSide, 1);
          pointY = 0;
          pointX = 0;

          /* 上边界最低点 */
          for(i = 40; i < 100; i++)
          {
              if(UpdowmSide[0][i] > pointY)
              {
                  pointX = i;
                  pointY = UpdowmSide[0][i];
              }
          }
          if(pointY >= 50)
          {
              if(RoadUpSide_Mono(5, 100,UpdowmSide) == 1)
                  *state = 6;
              ImageAddingLine(imageSide, 2, 10, 40-10, 159, ROAD_START_ROW);
          }
          else
              ImageAddingLine(imageSide, 2, 100, 40-15, 159, ROAD_START_ROW);
        break;
        /* 出环岛， 直道处补线 */
      case 5:
          circle_Flag = 5;
          flag = 0;
          /* 检查弧线 */
          for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
          {
              if(imageSide[i][0] != 0 && imageSide[i+1][0] != 0)
              {
                  if(imageSide[i][0] >= imageSide[i+1][0])
                      inc++;
                  else
                      dec++;
                  /* 有弧线 */
                  if(inc > 10 && dec > 10)err5 = 1;//（参数10：弧的幅度，可自行修改）
              }
              else
              {
                  inc = 0;
                  dec = 0;
              }
          }

          //下线为119
          for(i = 159; i > 0; i--)
            {
                if(UpdowmSide[1][i] == 119)
                    inc++;
                else
                    dec++;
                if( dec <= 15)
                {
                    Down_flag = 1;
                    break;
                }

            }

          //检查上线单调性
          flag = RoadUpSide_Mono(20, 155,UpdowmSide);

          if(flag && err5 && Down_flag)
          {
              *state = 7;
          }
          break;

          /* 出环岛， 直道处补线 */
      case 6:
          circle_Flag = 6;
          flag = 0;
        /* 检查弧线 */
        for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
        {
            if(imageSide[i][1] != 159 && imageSide[i+1][1] != 159)
            {
                if(imageSide[i][1] > imageSide[i+1][1])
                    inc++;
                else
                    dec++;
                /* 有弧线 */
                if(inc > 8 && dec > 8)err5 = 1;
            }
            else
            {
                inc = 0;
                dec = 0;
            }
        }

        //下线为119
        for(i = 159; i > 0; i--)
          {
              if(UpdowmSide[1][i] == 119)
                  inc++;
              else
                  dec++;
              if( dec <= 15)
              {
                  Down_flag = 1;
                  break;
              }

          }

        //检查上线单调性
        flag = RoadUpSide_Mono(20, 155,UpdowmSide);

        if(flag && err5 && Down_flag)
        {
            *state = 8;
//                  ImageAddingLine(imageSide, 1, 145, 30,0, ROAD_START_ROW);
        }
        break;
        //出环
      case 7:
          circle_Flag = 7;
          ImageAddingLine(imageSide, 1, 100, 30, 0, ROAD_START_ROW);//参数自行修改

          //判断上线是否有突起
            for(i = 159-1; i > 0; i--)
            {
                if(UpdowmSide[0][i] != 0 && UpdowmSide[0][i+1] != 0){
                    if(UpdowmSide[0][i] >= UpdowmSide[0][i+1])
                        inc++;
                    else
                        dec++;
                    if(inc > 20 && dec > 20){
                        finderr = 0; Up_flag = 0; err1 = 0; //清空静态变量以便下次使用
//                        Target_Speed1 = 25;               //速度回复
//                        Target_Speed2 = 25;
//                        Servo_P = 18;                     //转向回复
                        *state = 0;                         //环岛结束
                        break;
                    }
                }else{
                    inc = 0;
                    dec = 0;
                }

            }
            break;

      case 8:
          circle_Flag = 8;
        Servo_P = 20;
        ImageAddingLine(imageSide, 1, 30, 30,159, ROAD_START_ROW);
//          Up_flag = RoadUpSide_Mono(20, 155,UpdowmSide);
//          if(flag == 1)
//          {
          for(i = 159-1; i > 0; i--)
          {
              if(UpdowmSide[0][i] != 0 && UpdowmSide[0][i+1] != 0){
                  if(UpdowmSide[0][i] >= UpdowmSide[0][i+1])
                      inc++;
                  else
                      dec++;
                  if(inc > 20 && dec > 20){
                      finderr = 0; Up_flag = 0; err1 = 0; //清空静态变量以便下次使用
                      Servo_P = 15;                      //转向回复
                      *state = 0;
                      break;
                  }
              }else{
                  inc = 0;
                  dec = 0;
              }

          }
          break;
//          }
    }
}

/*!
  * @brief    判断边线是否存在弧形
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  * @param    status     ： 1：左边线  2：右边线
  *
  * @return
  *
  * @note
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
uint8_t RoundaboutGetArc(uint8_t imageSide[image_h][2], uint8_t status, uint8_t num,uint8_t* index)
{
    int i = 0;
    uint8_t inc = 0, dec = 0, n = 0;
    switch(status)
    {
      case 1:

        for(i = ROAD_START_ROW-1; i > ROAD_END_ROW; i--)
        {
            if(imageSide[i][0] != 1 && imageSide[i+1][0] != 1)
            {
                if(imageSide[i][0] == imageSide[i+1][0]){
                    n++;
                    continue;
                }
                if(imageSide[i][0] > imageSide[i+1][0])
                {
                    inc++;
                    //inc+=n;
                    n=0;
                }
                else
                {
                    dec++;
//                    dec+=n;
                    n=0;
                }

                /* 有弧线 */
                if(inc > num && dec > num)
                {
                    *index = i + num;
                    return 1;
                }
            }
            else
            {
                inc = 0;
                dec = 0;n=0;
            }
        }

        break;

      case 2:
        for(i = ROAD_START_ROW-1; i >        ROAD_END_ROW; i--)
        {
            if(imageSide[i][1] != 159 && imageSide[i+1][1] != 159)
            {
                if(imageSide[i][1] == imageSide[i+1][1])
                {
                    n++;
                    continue;
                }
                if(imageSide[i][1] > imageSide[i+1][1] && (imageSide[i][1]-imageSide[i+1][1])<4)
                {
                    inc++;
//                    inc+=n; //??????
                    n = 0;
                }
                else
                {
                    dec++;
                    //dec+=n;
                    n=0;
                }

                /* 有弧线 */
                if(inc > num && dec > num)
                {
                    *index = i + num;
                    return 1;
                }
            }
            else
            {
                inc = 0;
                dec = 0;n=0;
            }
        }

        break;
    }

    return 0;
}

/*!
  * @brief    判断上边线是否单调
  * @param    X1 :起始X点
  * @param    X2 :终止X点              X1 < X2
  * @param    imageIn ： 边线数组
  *
  * @return   0：不单调or错误， 1：单调递增， 2：单调递减
  *
  * @note
  *
  * @see
  *
  * @date     2021/11/30 星期二
  */
uint8_t RoadUpSide_Mono(uint8_t X1, uint8_t X2, uint8_t imageIn[2][image_w])
{
    uint8_t i = 0, num = 0;

    for(i = X1; i < X2-1; i++)
    {
        if(imageIn[0][i] >= imageIn[0][i+1])
            num++;
        else
            num = 0;
        if (num >= (X2-X1)*4/5)
            return 1;
    }

    for(i = X1; i < X2-1; i++)
    {
        if(imageIn[0][i] <= imageIn[0][i+1])
            num++;
        else
            num = 0;
        if (num >= (X2-X1)*4/5)
            return 2;
    }
    return 0;
}

/*!
  * @brief    补线处理
  *
  * @param    imageSide  : 边线
  * @param    status     : 1：左边线补线   2：右边线补线
  * @param    startX     : 起始点 列数
  * @param    startY     : 起始点 行数
  * @param    endX       : 结束点 列数
  * @param    endY       : 结束点 行数
  *
  * @return
  *
  * @note     endY 一定要大于 startY
  *
  * @see
  *
  * @date     2020/6/24 星期三
  */
void ImageAddingLine(uint8_t imageSide[image_h][2], uint8_t status, uint8_t startX, uint8_t startY, uint8_t endX, uint8_t endY)
{
    int i = 0;

    /* 直线 x = ky + b*/
    float k = 0.0f, b = 0.0f;
    switch(status)
    {
      case 1://左补线
        {
            k = (float)((float)endX - (float)startX) / (float)((float)endY - (float)startY);
            b = (float)startX - (float)startY * k;

            for(i = startY; i < endY; i++)
            {
                imageSide[i][0] = (uint8_t)(k * i + b);
            }
            break;
        }

      case 2://右补线
        {
            k = (float)((float)endX - (float)startX) / (float)((float)endY - (float)startY);
            b = (float)startX - (float)startY * k;

            for(i = startY; i < endY; i++)
            {
                imageSide[i][1] = (uint8_t)(k * i + b);
            }
            break;
        }

    }
}

/*!
  * @brief    获取环岛边线
  *
  * @param    imageInput ： 二值图像信息
  * @param    imageOut   ： 边线数组
  * @param    status     ： 1：左环岛(边线)  2：右环岛(边线)
  *
  * @return
  *
  * @note     思路：环岛一边边线严格单调，根据一边边线，获取另一边线
  *
  * @see
  *
  * @date     2020/6/23 星期二
  */
void RoundaboutGetSide(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageSide[MT9V03X_H][2], uint8_t status)
{
    uint8_t i = 0, j = 0;

    switch(status)
    {

        /* 左环岛 */
      case 1:
        {
            /* 重新确定左边界 */
            for(i = ROAD_START_ROW; i > ROAD_END_ROW; i--)
            {
                for(j = MT9V03X_W/2; j > 0; j--)
                {
                    if(!imageInput[i][j])
                    {
                        imageSide[i][0] = j;
                        break;
                    }
                }
            }
            break;
        }

      case 2:
        {
            /* 重新确定右边界 */
            for(i = ROAD_START_ROW; i > ROAD_END_ROW; i--)
            {
                for(j = MT9V03X_W/2; j < MT9V03X_W; j++)
                {
                    if(!imageInput[i][j])
                    {
                        imageSide[i][1] = j;
                        break;
                    }
                }
            }
            break;
        }
    }
}

void Roundabout_Get_UpDowmSide(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageSide[2][MT9V03X_W], uint8_t status)
{
    uint8_t i = 0, j = 0;

    switch(status)
    {
      case 1:
        {
            /* 重新确定上边界 */
            for(i = 159; i > 0; i--)
            {
                for(j = MT9V03X_H/2; j > 0; j--)
                {
                    if(!imageInput[j][i])
                    {
                        imageSide[0][i] = j;
                        break;
                    }
                }
            }
            break;
        }

      case 2:
        {
            /* 重新确定下边界 */
            for(i = 159; i > 0; i--)
            {
                for(j = MT9V03X_H/2; j < MT9V03X_H; j++)
                {
                    if(!imageInput[j][i])
                    {
                        imageSide[1][i] = j;
                        break;
                    }
                }
            }
            break;
        }
    }
}
