/*
 * camera.h
 *
 *  Created on: 2023年10月30日
 *      Author: Lenovo
 */

#ifndef CODE_CAMERA_H_
#define CODE_CAMERA_H_

#define SAR_TH 50
extern int WHITE_TH;



extern int centerline[MT9V03X_H];
extern int leftside[MT9V03X_H];
extern int rightside[MT9V03X_H];
extern uint8 leftline_num;//左线点数量
extern uint8 rightline_num;//右线点数量
extern uint8 pix_per_meter;//每米的像素数

float abs_f(float x);

void show_image(void);     //显示原始图像
void erzhihua (void);
void halve_image(unsigned char *p_in,unsigned char  *p_out,unsigned char row,unsigned char col);
unsigned char adapt_otsuThreshold(uint8 *image, uint8 col, uint8 row,unsigned char *threshold);
short GetOTSU (unsigned char tmImage[MT9V03X_H][MT9V03X_W]);

void image_boundary_process(void);    //逐行寻找边界点
void row_boundary_process(int pos_x, int pos_y);


#endif /* CODE_CAMERA_H_ */
