#include "zf_common_headfile.h"

int leftside[MT9V03X_H];
int rightside[MT9V03X_H];
int centerline[MT9V03X_H];

uint8 leftline_num;//左线点数量
uint8 rightline_num;//右线点数量

uint8 pix_per_meter = 20;//每米的像素数


int WHITE_TH ;     //二值化阈值

//逐行寻找边界点
void image_boundary_process(void){
    int16 i;
    int16 init_y = MT9V03X_W/2;

    leftline_num = 0;
    rightline_num = 0;
    for(i = MT9V03X_H-1 ; i>=1 ; i--){
        //边界搜索起点设置，选用上一行的中线作为下一行的起始点
        if(i != MT9V03X_H-1){
            init_y = (uint8)(0.4 * centerline[i] + 0.3 * init_y + 0.1 * MT9V03X_W);
//            init_y = centerline[i+1];
        }
        else{
            init_y = MT9V03X_W/2;
        }
        row_boundary_process(i, init_y);
        centerline[i] = (leftside[i]+rightside[i])/2;
    }
}

void row_boundary_process(int pos_x, int pos_y){
    int j; //列循环变量

    float cha, he, sar;    //差，和，差和比值

    //计算第pos_x行左边界
    leftside[pos_x] = 0;//左边界找不到时默认为0
    for(j = pos_y ; j >=3 ; j-=2){
        //此处选用这种方法是因为可以不用浮点数乘法，加快运算速度
        cha = (float)((mt9v03x_image[pos_x][j] - mt9v03x_image[pos_x][j-3])<<8);
        he = (float)((mt9v03x_image[pos_x][j] + mt9v03x_image[pos_x][j-3])+1);
        sar = abs_f(cha/he);
        if(sar > SAR_TH){
            leftside[pos_x] = j-2;
            leftline_num ++;//左线点计数+
            break;
        }
    }

    rightside[pos_x] = MT9V03X_W-1;//左边界找不到时默认为MT9V03X_W-1
    for(j = pos_y ; j <= MT9V03X_W-3 ; j+=2){
        //此处选用这种方法是因为可以不用浮点数乘法，加快运算速度
        cha = (float)((mt9v03x_image[pos_x][j] - mt9v03x_image[pos_x][j+3])<<8);
        he = (float)((mt9v03x_image[pos_x][j] + mt9v03x_image[pos_x][j+3])+1);
        sar = abs_f(cha/he);
        if(sar > SAR_TH){
            rightside[pos_x] = j+2;
            rightline_num ++;//右线点计数+
            break;
        }
    }

}

float abs_f(float x){
    if(x<0){
        return -x;
    }
    else{
        return x;
    }
}

void show_image(void){
    tft180_displayimage03x(mt9v03x_image[0], MT9V03X_W, MT9V03X_H); //90，90   需要调整图像大小，但不裁剪时，调整W,H两个参数   需要裁剪时，为W-80
}


void erzhihua (void)//二值化函数
{   int i,j,th;
    th=WHITE_TH;//阈值

    for (i=0;i<MT9V03X_H;i++)//行数遍历
    {
        for (j=0;j<MT9V03X_W;j++)//列数遍历
        {
            //如果灰度值大于阈值(WHITE_TH),那么将该点灰度值转换成255，小于则转化//成0
            if(mt9v03x_image[i][j]<th)mt9v03x_image[i][j]=0;//该点变黑
            else mt9v03x_image[i][j]=255;//该点变白
        }
    }
}


/*----------------------------------------------------------------------------------------------------------------
*  @brief   图像减半函数  数据量减少3/4
*  @param   *p 图像数组地址
*       *p1 转换图像地址
*       row图像行
*                  col图像列
*  @return  void
*  @since   v1.0
*  Sample usage:      halve_image(image_buff[0],image[0],ROW,COL);    //输出image[0]
*  乐哥YYDS
*  乐哥YYDS
*  乐哥YYDS

//-----------------------------------------------------------------------------------------------------------------*/
void halve_image(unsigned char *p_in,unsigned char  *p_out,unsigned char row,unsigned char col) //图像减半
{

       uint8 i, j;
       for (i = 0; i<row/2; i++)
       {
          for (j = 0;j<col/2; j++)
          {
             *(p_out+i*col/2+j)=*(p_in+i*2*col+j*2);
          }
       }

}


/***************************************************************
简化大津法  1.01ms  计算量大时 1.5ms    计算量小时0.7ms
隔点扫描获取阈值
* 函数名称：uint8 otsuThreshold(uint8 Image[ROW][COL], uint16 col, uint16 row)
* 功能说明：获取图像的灰度信息 取最佳阈值
* 参数说明：
* 函数返回：void uint8 threshold
* 修改时间：2018年3月7日
* 备 注：
***************************************************************/
//unsigned char adapt_otsuThreshold(uint8 *image, uint8 col, uint8 row,unsigned char *threshold)   //注意计算阈值的一定要是原图像
//{
//       #define GrayScale 256
//       uint8 width = col;
//       uint8 height = row;
//       int16 pixelCount[GrayScale];  //每个像素点的个数
//       float pixelPro[GrayScale];  //每个像素点占总像素点的比例
//       int16  pixelSum = width * height/4;
//       int16 i, j;
//       //uint8 threshold = 0;
//       uint8* data = image;  //指向像素数据的指针
//       for (i = 0; i < GrayScale; i++)
//       {
//          pixelCount[i] = 0;
//          pixelPro[i] = 0;
//       }
//       uint32 gray_sum=0;
//       //统计灰度级中每个像素在整幅图像中的个数
//       for (i = 0; i < height; i+=2)
//       {
//          for (j = 0; j < width; j+=2)
//          {
//             pixelCount[(int)data[i * width + j]]++;  //将当前的点的像素值作为计数数组的下标
//             gray_sum+=(int)data[i * width + j];       //灰度值总和
//          }
//       }
//
//       //计算每个像素值的点在整幅图像中的比例
//
//       for (i = 0; i < GrayScale/2; i++)
//       {
//         pixelPro[i] = (float)pixelCount[i] / pixelSum;
//        //  pixelPro[i+2] = (float)pixelCount[i+2] / pixelSum;
//        //  pixelPro[i+3] = (float)pixelCount[i+3] / pixelSum;
//       }
//
//       //遍历灰度级[0,255]
//       float w0, w1, u0tmp, u1tmp, u0, u1, u, deltaTmp, deltaMax = 0;
//
//
//
//       w0 = w1 = u0tmp = u1tmp = u0 = u1 = u = deltaTmp = 0;
//       for (j = 0; j < GrayScale/2; j++)
//       {
//
//          w0 += pixelPro[j];  //背景部分每个灰度值的像素点所占比例之和   即背景部分的比例
//          u0tmp += j * pixelPro[j];  //背景部分 每个灰度值的点的比例 *灰度值
//
//          w1=1-w0;
//          u1tmp=gray_sum/pixelSum-u0tmp;
//
//          u0 = u0tmp / w0;              //背景平均灰度
//          u1 = u1tmp / w1;              //前景平均灰度
//          u = u0tmp + u1tmp;            //全局平均灰度
//         // deltaTmp = w0 * pow((u0 - u), 2) + w1 * pow((u1 - u), 2);
//         deltaTmp = w0 * (u0 - u)*(u0 - u) + w1 * (u1 - u)*(u1 - u);
//          if (deltaTmp > deltaMax)
//          {
//             deltaMax = deltaTmp;
//             *threshold = j;
//          }
//          if (deltaTmp < deltaMax)
//          {
//             *threshold+=0;
//             break;
//          }
//       }
//       return *threshold;
//}

/*************************************************************************
 *  函数名称：short GetOTSU (unsigned char tmImage[LCDH][LCDW])
 *  功能说明：大津法求阈值大小
 *  参数说明：tmImage ： 图像数据
 *  函数返回：无
*************************************************************************/
short GetOTSU (unsigned char tmImage[MT9V03X_H][MT9V03X_W])
{
    signed short i, j;
    unsigned long Amount = 0;
    unsigned long PixelBack = 0;
    unsigned long PixelshortegralBack = 0;
    unsigned long Pixelshortegral = 0;
    signed long PixelshortegralFore = 0;
    signed long PixelFore = 0;
    float OmegaBack, OmegaFore, MicroBack, MicroFore, SigmaB, Sigma; // 类间方差;
    signed short MinValue, MaxValue;
    signed short Threshold = 0;
    unsigned short HistoGram[256];     //原先为unsigned char ，但是同一个灰度值的像素点可能会超过255个，因此造成溢出，扩大数据范围，感谢评论区指正。

    for (j = 0; j < 256; j++)
        HistoGram[j] = 0; //初始化灰度直方图

    for (j = 0; j < MT9V03X_H; j++)
    {
        for (i = 0; i < MT9V03X_W; i++)
        {
            HistoGram[tmImage[j][i]]++; //统计灰度级中每个像素在整幅图像中的个数
        }
    }

    for (MinValue = 0; MinValue < 256 && HistoGram[MinValue] == 0; MinValue++);        //获取最小灰度的值
    for (MaxValue = 255; MaxValue > MinValue && HistoGram[MaxValue] == 0; MaxValue--); //获取最大灰度的值

    if (MaxValue == MinValue)
        return MaxValue;         // 图像中只有一个颜色
    if (MinValue + 1 == MaxValue)
        return MinValue;        // 图像中只有二个颜色

    for (j = MinValue; j <= MaxValue; j++)
        Amount += HistoGram[j];        //  像素总数

    Pixelshortegral = 0;
    for (j = MinValue; j <= MaxValue; j++)
    {
        Pixelshortegral += HistoGram[j] * j;        //灰度值总数
    }
    SigmaB = -1;
    for (j = MinValue; j < MaxValue; j++)
    {
        PixelBack = PixelBack + HistoGram[j];     //前景像素点数
        PixelFore = Amount - PixelBack;           //背景像素点数
        OmegaBack = (float) PixelBack / Amount;   //前景像素百分比
        OmegaFore = (float) PixelFore / Amount;   //背景像素百分比
        PixelshortegralBack += HistoGram[j] * j;  //前景灰度值
        PixelshortegralFore = Pixelshortegral - PixelshortegralBack;  //背景灰度值
        MicroBack = (float) PixelshortegralBack / PixelBack;   //前景灰度百分比
        MicroFore = (float) PixelshortegralFore / PixelFore;   //背景灰度百分比
        Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore);   //计算类间方差
        if (Sigma > SigmaB)                    //遍历最大的类间方差g //找出最大类间方差以及对应的阈值
        {
            SigmaB = Sigma;
            Threshold = j;
        }
    }
    return Threshold;                        //返回最佳阈值;
}
