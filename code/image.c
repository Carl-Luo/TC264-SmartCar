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
//  @brief     动态阈值
//  @since      v1.0
//------------------------------------------------------------------------------------------------------------------
uint8 otsuThreshold(uint8 *image, uint16 col, uint16 row)
{
#define GrayScale 256
    uint16 Image_Width  = col;
    uint16 Image_Height = row;
    int X; uint16 Y;
    uint8* data = image;
    int HistGram[GrayScale] = {0};

    uint32 Amount = 0;
    uint32 PixelBack = 0;
    uint32 PixelIntegralBack = 0;
    uint32 PixelIntegral = 0;
    int32 PixelIntegralFore = 0;
    int32 PixelFore = 0;
    double OmegaBack=0, OmegaFore=0, MicroBack=0, MicroFore=0, SigmaB=0, Sigma=0; // 类间方差;
    uint8 MinValue=0, MaxValue=0;
    uint8 Threshold = 0;


    for (Y = 0; Y <Image_Height; Y++) //Y<Image_Height改为Y =Image_Height；以便进行 行二值化
    {
        //Y=Image_Height;
        for (X = 0; X < Image_Width; X++)
        {
        HistGram[(int)data[Y*Image_Width + X]]++; //统计每个灰度值的个数信息
        }
    }




    for (MinValue = 0; MinValue < 256 && HistGram[MinValue] == 0; MinValue++) ;        //获取最小灰度的值
    for (MaxValue = 255; MaxValue > MinValue && HistGram[MinValue] == 0; MaxValue--) ; //获取最大灰度的值

    if (MaxValue == MinValue)
    {
        return MaxValue;          // 图像中只有一个颜色
    }
    if (MinValue + 1 == MaxValue)
    {
        return MinValue;      // 图像中只有二个颜色
    }

    for (Y = MinValue; Y <= MaxValue; Y++)
    {
        Amount += HistGram[Y];        //  像素总数
    }

    PixelIntegral = 0;
    for (Y = MinValue; Y <= MaxValue; Y++)
    {
        PixelIntegral += HistGram[Y] * Y;//灰度值总数
    }
    SigmaB = -1;
    for (Y = MinValue; Y < MaxValue; Y++)
    {
          PixelBack = PixelBack + HistGram[Y];    //前景像素点数
          PixelFore = Amount - PixelBack;         //背景像素点数
          OmegaBack = (double)PixelBack / Amount;//前景像素百分比
          OmegaFore = (double)PixelFore / Amount;//背景像素百分比
          PixelIntegralBack += HistGram[Y] * Y;  //前景灰度值
          PixelIntegralFore = PixelIntegral - PixelIntegralBack;//背景灰度值
          MicroBack = (double)PixelIntegralBack / PixelBack;//前景灰度百分比
          MicroFore = (double)PixelIntegralFore / PixelFore;//背景灰度百分比
          Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore);//g
          if (Sigma > SigmaB)//遍历最大的类间方差g
          {
              SigmaB = Sigma;
              Threshold = (uint8)Y;
          }
    }
   return Threshold;
}
//------------------------------------------------------------------------------------------------------------------
//  @brief      图像二值化，这里用的是大津法二值化。
//  @since      v1.0
//------------------------------------------------------------------------------------------------------------------
uint8 bin_image[image_h][image_w];//图像数组
void turn_to_bin(void)
{
  uint8 i,j;
 image_thereshold = otsuThreshold(original_image[0], image_w, image_h);
  for(i = 0;i<image_h;i++)
  {
      for(j = 0;j<image_w;j++)
      {
          if(original_image[i][j]>image_thereshold)bin_image[i][j] = white_pixel;
          else bin_image[i][j] = black_pixel;
      }
  }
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

    uint8 i = 0,l_found = 0,r_found = 0;
    //清零
    start_point_l[0] = 0;//x
    start_point_l[1] = 0;//y

    start_point_r[0] = 0;//x
    start_point_r[1] = 0;//y

        //从中间往左边，先找起点
    for (i = Mid; i > border_min; i--)
    {
        start_point_l[0] = i;//x
        start_point_l[1] = start_row;//y
        if (bin_image[start_row][i] == 255 && bin_image[start_row][i - 1] == 0)
        {
            //printf("找到左边起点image[%d][%d]\n", start_row,i);
            l_found = 1;
            break;
        }
    }

    for (i = Mid; i < border_max; i++)
    {
        start_point_r[0] = i;//x
        start_point_r[1] = start_row;//y
        if (bin_image[start_row][i] == 255 && bin_image[start_row][i + 1] == 0)
        {
            //printf("找到右边起点image[%d][%d]\n",start_row, i);
            r_found = 1;
            break;
        }
    }

    if(l_found&&r_found)return 1;
    else {
        //printf("未找到起点\n");
        return 0;
    }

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
#define USE_num image_h*3   //定义找点的数组成员个数按理说300个点能放下，但是有些特殊情况确实难顶，多定义了一点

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

    //左边变量
    uint8 search_filds_l[8][2] = { {  0 } };
    uint8 index_l = 0;
    uint8 temp_l[8][2] = { {  0 } };
    uint8 center_point_l[2] = {  0 };
    uint16 l_data_statics;//统计左边
    //定义八个邻域
    static int8 seeds_l[8][2] = { {0,  1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1},{1,  0},{1, 1}, };
    //{-1,-1},{0,-1},{+1,-1},
    //{-1, 0},       {+1, 0},
    //{-1,+1},{0,+1},{+1,+1},
    //这个是顺时针

    //右边变量
    uint8 search_filds_r[8][2] = { {  0 } };
    uint8 center_point_r[2] = { 0 };//中心坐标点
    uint8 index_r = 0;//索引下标
    uint8 temp_r[8][2] = { {  0 } };
    uint16 r_data_statics;//统计右边
    //定义八个邻域
    static int8 seeds_r[8][2] = { {0,  1},{1,1},{1,0}, {1,-1},{0,-1},{-1,-1}, {-1,  0},{-1, 1}, };
    //{-1,-1},{0,-1},{+1,-1},
    //{-1, 0},       {+1, 0},
    //{-1,+1},{0,+1},{+1,+1},
    //这个是逆时针

    l_data_statics = *l_stastic;//统计找到了多少个点，方便后续把点全部画出来
    r_data_statics = *r_stastic;//统计找到了多少个点，方便后续把点全部画出来

    //第一次更新坐标点  将找到的起点值传进来
    center_point_l[0] = l_start_x;//x
    center_point_l[1] = l_start_y;//y
    center_point_r[0] = r_start_x;//x
    center_point_r[1] = r_start_y;//y

        //开启邻域循环
    while (break_flag--)
    {

        //左边
        for (i = 0; i < 8; i++)//传递8F坐标
        {
            search_filds_l[i][0] = center_point_l[0] + seeds_l[i][0];//x
            search_filds_l[i][1] = center_point_l[1] + seeds_l[i][1];//y
        }
        //中心坐标点填充到已经找到的点内
        points_l[l_data_statics][0] = center_point_l[0];//x
        points_l[l_data_statics][1] = center_point_l[1];//y
        l_data_statics++;//索引加一

        //右边
        for (i = 0; i < 8; i++)//传递8F坐标
        {
            search_filds_r[i][0] = center_point_r[0] + seeds_r[i][0];//x
            search_filds_r[i][1] = center_point_r[1] + seeds_r[i][1];//y
        }
        //中心坐标点填充到已经找到的点内
        points_r[r_data_statics][0] = center_point_r[0];//x
        points_r[r_data_statics][1] = center_point_r[1];//y

        index_l = 0;//先清零，后使用
        for (i = 0; i < 8; i++)
        {
            temp_l[i][0] = 0;//先清零，后使用
            temp_l[i][1] = 0;//先清零，后使用
        }

        //左边判断
        for (i = 0; i < 8; i++)
        {
            if (image[search_filds_l[i][1]][search_filds_l[i][0]] == 0
                && image[search_filds_l[(i + 1) & 7][1]][search_filds_l[(i + 1) & 7][0]] == 255)
            {
                temp_l[index_l][0] = search_filds_l[(i)][0];
                temp_l[index_l][1] = search_filds_l[(i)][1];
                index_l++;
                dir_l[l_data_statics - 1] = (i);//记录生长方向
            }

            if (index_l)
            {
                //更新坐标点
                center_point_l[0] = temp_l[0][0];//x
                center_point_l[1] = temp_l[0][1];//y
                for (j = 0; j < index_l; j++)
                {
                    if (center_point_l[1] > temp_l[j][1])
                    {
                        center_point_l[0] = temp_l[j][0];//x
                        center_point_l[1] = temp_l[j][1];//y
                    }
                }
            }

        }
        if ((points_r[r_data_statics][0]== points_r[r_data_statics-1][0]&& points_r[r_data_statics][0] == points_r[r_data_statics - 2][0]
            && points_r[r_data_statics][1] == points_r[r_data_statics - 1][1] && points_r[r_data_statics][1] == points_r[r_data_statics - 2][1])
            ||(points_l[l_data_statics-1][0] == points_l[l_data_statics - 2][0] && points_l[l_data_statics-1][0] == points_l[l_data_statics - 3][0]
                && points_l[l_data_statics-1][1] == points_l[l_data_statics - 2][1] && points_l[l_data_statics-1][1] == points_l[l_data_statics - 3][1]))
        {
            //printf("三次进入同一个点，退出\n");
            break;
        }
        if (my_abs(points_r[r_data_statics][0] - points_l[l_data_statics - 1][0]) < 2
            && my_abs(points_r[r_data_statics][1] - points_l[l_data_statics - 1][1] < 2)
            )
        {
            //printf("\n左右相遇退出\n");
            *hightest = (points_r[r_data_statics][1] + points_l[l_data_statics - 1][1]) >> 1;//取出最高点
            //printf("\n在y=%d处退出\n",*hightest);
            break;
        }
        if ((points_r[r_data_statics][1] < points_l[l_data_statics - 1][1]))
        {
            //printf("\n如果左边比右边高了，左边等待右边\n");
            continue;//如果左边比右边高了，左边等待右边
        }
        if (dir_l[l_data_statics - 1] == 7
            && (points_r[r_data_statics][1] > points_l[l_data_statics - 1][1]))//左边比右边高且已经向下生长了
        {
            //printf("\n左边开始向下了，等待右边，等待中... \n");
            center_point_l[0] = points_l[l_data_statics - 1][0];//x
            center_point_l[1] = points_l[l_data_statics - 1][1];//y
            l_data_statics--;
        }
        r_data_statics++;//索引加一

        index_r = 0;//先清零，后使用
        for (i = 0; i < 8; i++)
        {
            temp_r[i][0] = 0;//先清零，后使用
            temp_r[i][1] = 0;//先清零，后使用
        }

        //右边判断
        for (i = 0; i < 8; i++)
        {
            if (image[search_filds_r[i][1]][search_filds_r[i][0]] == 0
                && image[search_filds_r[(i + 1) & 7][1]][search_filds_r[(i + 1) & 7][0]] == 255)
            {
                temp_r[index_r][0] = search_filds_r[(i)][0];
                temp_r[index_r][1] = search_filds_r[(i)][1];
                index_r++;//索引加一
                dir_r[r_data_statics - 1] = (i);//记录生长方向
                //printf("dir[%d]:%d\n", r_data_statics - 1, dir_r[r_data_statics - 1]);
            }
            if (index_r)
            {

                //更新坐标点
                center_point_r[0] = temp_r[0][0];//x
                center_point_r[1] = temp_r[0][1];//y
                for (j = 0; j < index_r; j++)
                {
                    if (center_point_r[1] > temp_r[j][1])
                    {
                        center_point_r[0] = temp_r[j][0];//x
                        center_point_r[1] = temp_r[j][1];//y
                    }
                }

            }
        }


    }


    //取出循环次数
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
void get_left(uint16 total_L)
{
    uint8 i = 0;
    uint16 j = 0;
    uint8 h = 0;
    //初始化
    for (i = 0;i<image_h;i++)
    {
        l_border[i] = border_min;
    }
    h = image_h - 2;
    //左边
    for (j = 0; j < total_L; j++)
    {
        //printf("%d\n", j);
        if (points_l[j][1] == h)
        {
            l_border[h] = points_l[j][0]+1;
        }
        else continue; //每行只取一个点，没到下一行就不记录
        h--;
        if (h == 0)
        {
            break;//到最后一行退出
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
    uint8 i = 0;
    uint16 j = 0;
    uint8 h = 0;
    for (i = 0; i < image_h; i++)
    {
        r_border[i] = border_max;//右边线初始化放到最右边，左边线放到最左边，这样八邻域闭合区域外的中线就会在中间，不会干扰得到的数据
    }
    h = image_h - 2;
    //右边
    for (j = 0; j < total_R; j++)
    {
        if (points_r[j][1] == h)
        {
            r_border[h] = points_r[j][0] - 1;
        }
        else continue;//每行只取一个点，没到下一行就不记录
        h--;
        if (h == 0)break;//到最后一行退出
    }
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
uint8 hightest = 0;//定义一个最高行，tip：这里的最高指的是y值的最小
/*这是离线调试用的*/
Get_image(mt9v03x_image);
//turn_to_bin();
sobel(mt9v03x_image, bin_image, sobel_yu);

/*提取赛道边界*/
image_filter(bin_image);//滤波
image_draw_rectan(bin_image);//预处理
//清零
data_stastics_l = 0;
data_stastics_r = 0;
if (get_start_point(image_h - 2))//找到起点了，再执行八领域，没找到就一直找
{
    //printf("正在开始八领域\n");
    search_l_r((uint16)USE_num, bin_image, &data_stastics_l, &data_stastics_r, start_point_l[0], start_point_l[1], start_point_r[0], start_point_r[1], &hightest);
    //printf("八邻域已结束\n");
    // 从爬取的边界线内提取边线 ， 这个才是最终有用的边线
    get_left(data_stastics_l);
    get_right(data_stastics_r);
//    for(int i =0;i<10;i++){
//        averageCenter+=center_line[MT9V03X_H/2+i];
//    }
//    averageCenter = averageCenter/10;
   // tft180_show_int(100,18,hightest,3);
    get_ImageSide();
   // velocity();
           circleL(hightest,data_stastics_r);
             isPo();
           circleR(hightest,data_stastics_l);
          // crossFlagCheck(hightest);
           banmaxian();
           Bizhang_Right();
    switch_trackline();



    //UpdownSideGet(bin_image,UpdowmSide);//该函数有bug
    //处理函数放这里，不要放到if外面去了，不要放到if外面去了，不要放到if外面去了，重要的事说三遍
    //CameraCar ();
}




//显示图像   改成你自己的就行 等后期足够自信了，显示关掉，显示屏挺占资源的
    //tft180_displayimage03x((const uint8 *)bin_image, MT9V03X_W, MT9V03X_H);   //原图像
    //tft180_displayimage03x((const uint8 *)bin_image, MT9V03X_W, MT9V03X_H);       //二值化图像
  //  tft180_draw_line(80,2,80,125,uesr_BLUE);
  //  tft180_draw_line(2,64,158,64,uesr_BLUE);
   // tft180_draw_line(2,78,158,78,uesr_RED);
   // tft180_draw_line(2,64,158,64,uesr_RED);

//起始点
//    tft180_draw_point(3,ImageSide[3][1],uesr_RED);
//    tft180_draw_point(3,ImageSide[3][0],uesr_RED);
//    tft180_draw_point(start_point_r[0],start_point_r[1],uesr_RED);

//    根据最终循环次数画出边界点
//    for (i = 0; i < data_stastics_l; i++)
//    {
//        tft180_draw_point (points_l[i][0]+2, points_l[i][1], uesr_BLUE);//显示起点
//    }
//    for (i = 0; i < data_stastics_r; i++)
//    {
//        tft180_draw_point (points_r[i][0]-2, points_r[i][1], uesr_RED);//显示起点
//    }

//    for(i = 5;i<image_w-5;i++){
//        if(UpdowmSide[0][i]==0) UpdowmSide[0][i] = 1;
//        if(UpdowmSide[0][i]==160) UpdowmSide[0][i] = 159;
//    }
//    for(i =5;i< image_w-5;i++){
//        tft180_draw_point (i, UpdowmSide[0][i], uesr_RED);
//    }

//求中线
    for (i = hightest+2; i < image_h-1; i++)
    {
        center_line[i] = (ImageSide[i][0]+ImageSide[i][1])>> 1;
        //center_line[i] = (l_border[i] + r_border[i]) >> 1;//求中线
        //求中线最好最后求，不管是补线还是做状态机，全程最好使用一组边线，中线最后求出，不能干扰最后的输出
        //当然也有多组边线的找法，但是个人感觉很繁琐，不建议
//        tft180_draw_point (center_line[i], i, uesr_GREEN);//显示起点 显示中线
//        tft180_draw_point (l_border[i], i, uesr_GREEN);//显示起点 显示左边线
//        tft180_draw_point (r_border[i], i, uesr_GREEN);//显示起点 显示右边线

//        tft180_draw_point (trackline[i], i, uesr_RED);//显示起点 显示中线
             //  tft180_draw_point (ImageSide[i][0], i, uesr_BLUE);//显示起点 显示左边线
              // tft180_draw_point (ImageSide[i][1], i, uesr_GREEN);//显示起点 显示右边线
    }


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
