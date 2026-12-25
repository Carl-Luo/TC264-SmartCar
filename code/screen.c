#include "screen.h"
void show_line(void){    //显示边界和中线
    for(uint16 i = 0; i < MT9V03X_H; i = i + 2){
        tft180_draw_point((uint16)trackline[i], i, RGB565_BLACK);//黑色跟踪
    }
    for(uint16 i = 0; i < MT9V03X_H; i++){
        tft180_draw_point((uint16)leftside[i], i, RGB565_RED);//红色左线
        tft180_draw_point((uint16)rightside[i], i, RGB565_BLUE);//蓝色右线
        tft180_draw_point((uint16)centerline[i], i, RGB565_PURPLE);//紫色中线
   }
}

void button_control_show(void){
    if(color_change == true){

    }
}

