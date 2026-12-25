#include "track.h"
#include "image.h"
uint8 trackline[MT9V03X_H];//跟踪线

//extern uint8 l_border[image_h];//左线数组
//extern uint8 r_border[image_h];//右线数组
//extern uint8 center_line[image_h];//中线数组

float average_point;
float moveMidLine = 0;
enum track_type_e track_type = TRACK_MID;//默认循中线


//将边线赋值给循迹跟踪线

//车在中心时，左线为25，取值为H/2
void switch_trackline(void){
    if(track_type == TRACK_MID){
        for(int i = 0; i < MT9V03X_H;i++){
            //trackline[i] = centerline[i];//循中线
            trackline[i] = center_line[i]-moveMidLine;//循中线
        }
    }
    if(track_type == TRACK_LEFT){
        for(int i = 0; i < MT9V03X_H;i++){
            //trackline[i] = (leftside[i] + pix_per_meter) > 187 ? 187 : (int16)(leftside[i] + 0.2 * pix_per_meter);//循左线，左线应向右侧偏移道路宽度一半，即0.2米对应的像素数
            trackline[i] = (l_border[i] + 1.96*pix_per_meter) > 160 ? 160 : (int16)(l_border[i] + 1.96 * pix_per_meter);
        }
    }
    if(track_type == TRACK_RIGHT){
        for(int i = 0; i < MT9V03X_H;i++){
            //trackline[i] = ((rightside[i]) - pix_per_meter) < 0 ? 0 : (int16)(rightside[i] - 0.2 * pix_per_meter);//循左线，右线应向左侧偏移
            trackline[i] = ((r_border[i]) - 2.25*pix_per_meter) < 0 ? 0 : (int16)(r_border[i] - 2.25 * pix_per_meter);//循左线，右线应向左侧偏移

        }
    }
}

void get_average_point(void){
    for(int i = 69;i>=59;i--){
        average_point +=center_line[i] ;
    }
    average_point = average_point/10;
}

//-------------------------------------------------------------------------------------------------------------------
//  函数功能：选择循线方式（寻左线，寻右线，寻中线）
//  参数：TRACK_LEFT ：寻左线—TRACK_LEFT ，寻中线-TRACK_MID ， 寻右线-TRACK_RIGHT, 不巡线，舵机摆正、差速摆正、走直线-TRACK_FORWARD
//  返回值：void
//-------------------------------------------------------------------------------------------------------------------
void choose_tracktype (enum track_type_e TRACK_TYPE)
{

    track_type = TRACK_TYPE;

}
