/*
 * image.h
 *
 *  Created on: 2023年11月6日
 *      Author: Lenovo
 */

#ifndef CODE_IMAGE_H_
#define CODE_IMAGE_H_

#include "zf_common_headfile.h"
//数据类型声明（方便移植——移植的时候可以删掉，改成你自己的）
//typedef   signed          char int8;
//typedef   signed short     int int16;
//typedef   signed           int int32;
//typedef unsigned          char uint8;
//typedef unsigned short     int uint16;
//typedef unsigned           int uint32;

//颜色定义  因为有先例，连颜色都改不来，我直接放这了
#define uesr_RED     0XF800    //红色
#define uesr_GREEN   0X07E0    //绿色
#define uesr_BLUE    0X001F    //蓝色
//    RGB565_WHITE    = (0xFFFF),                                                     // 白色
//    RGB565_BLACK    = (0x0000),                                                     // 黑色
//    RGB565_BLUE     = (0x001F),                                                     // 蓝色
//    RGB565_PURPLE   = (0xF81F),                                                     // 紫色
//    RGB565_PINK     = (0xFE19),                                                     // 粉色
//    RGB565_RED      = (0xF800),                                                     // 红色
//    RGB565_MAGENTA  = (0xF81F),                                                     // 品红
//    RGB565_GREEN    = (0x07E0),                                                     // 绿色
//    RGB565_CYAN     = (0x07FF),                                                     // 青色
//    RGB565_YELLOW   = (0xFFE0),                                                     // 黄色
//    RGB565_BROWN    = (0xBC40),                                                     // 棕色
//    RGB565_GRAY     = (0x8430),                                                     // 灰色

extern int averageCenter;

//宏定义
#define image_h 128//图像高度
#define image_w 160//图像宽度
extern int Mid;
extern float sobel_yu;
extern uint8 l_border[image_h];//左线数组
extern uint8 r_border[image_h];//右线数组
extern uint8 center_line[image_h];//中线数组
extern uint8 hightest; // 有效巡线最高行（y越小越靠前）
extern uint16 data_stastics_l;
extern uint16 data_stastics_r;

extern uint8 bin_image[image_h][image_w];//erzhihua图像数组
extern uint8_t UpdowmSide[2][MT9V03X_W];
extern uint8 ImageSide[MT9V03X_H][2];
extern int count;

#define white_pixel 255
#define black_pixel 0

#define bin_jump_num    1//跳过的点数
#define border_max  image_w-2 //边界最大值
#define border_min  1   //边界最小值
extern uint8 original_image[image_h][image_w];
extern uint8 UpdowmSide[2][MT9V03X_W];   //上下边界
extern uint8 circle_Flag;
extern uint8 arcN;

extern uint8 start_point_l[2];
//extern uint8_t time;

extern void image_process(void); //直接在中断或循环里调用此程序就可以循环执行了
void sobel (uint8 imageIn[image_h][image_w], uint8 imageOut[image_h][image_w], uint8 Threshold);
extern uint8_t g_ucFlagRoundabout;
/**  @brief    使用起始行  */
extern uint8 ROAD_START_ROW ; //115

/**  @brief    使用结束行  */
extern uint8 ROAD_END_ROW; //10
//LQ
void get_ImageSide();
uint8_t UpdownSideGet(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageOut[2][MT9V03X_W]);
void CameraCar (void);
uint8_t RoadIsRoundabout(uint8_t Upimage[2][MT9V03X_W], uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t image[MT9V03X_H][2], uint8_t *flag);
void RoundaboutProcess(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageSide[MT9V03X_H][2], uint8_t UpdowmSide[2][MT9V03X_W], uint8_t* state);
uint8_t RoundaboutGetArc(uint8_t imageSide[image_h][2], uint8_t status, uint8_t num,uint8_t* index);
uint8_t RoadUpSide_Mono(uint8_t X1, uint8_t X2, uint8_t imageIn[2][image_w]);
void ImageAddingLine(uint8_t imageSide[image_h][2], uint8_t status, uint8_t startX, uint8_t startY, uint8_t endX, uint8_t endY);
void RoundaboutGetSide(uint8_t imageInput[image_h][MT9V03X_W], uint8_t imageSide[image_h][2], uint8_t status);
void Roundabout_Get_UpDowmSide(uint8_t imageInput[MT9V03X_H][MT9V03X_W], uint8_t imageSide[2][MT9V03X_W], uint8_t status);
#endif /* CODE_IMAGE_H_ */
