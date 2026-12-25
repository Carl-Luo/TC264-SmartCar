#include "tof.h"

//此处选择TOF传感器型号
#define DL1A_MODE 1
#define DL1B_MODE 0



#if DL1A_MODE
void tof_init(void){
    dl1a_init();
}
uint16 tof_distance_mm = 1000;
uint16 tof_distance[20];
void tof_get_distance(void){
    dl1a_get_distance();
    if(dl1a_finsh_flag == 1)
    {
       dl1a_finsh_flag = 0;
    }
    //滑动平均滤波
    long int tof_distance_blur;
    tof_distance[0] = dl1a_distance_mm;
    for(int i=19;i>0;i--){
        tof_distance[i] = tof_distance[i-1];
    }
    int count = 0;
    for(int i=0;i<20;i++){
        if(tof_distance[i] != 0){
            tof_distance_blur = tof_distance_blur + tof_distance[i];
            count++;
        }
    }
    //一阶低通滤波
    tof_distance_mm =0.8 * (uint16)(tof_distance_blur/count) + 0.2 * tof_distance_mm;


}
#endif



#if DL1B_MODE
void tof_init(void){
    dl1b_init();
}
uint16 tof_distance_mm = 1000;
uint16 tof_distance[20];
void tof_get_distance(void){
    dl1b_get_distance();
    if(dl1b_finsh_flag == 1)
    {
       dl1b_finsh_flag = 0;
    }
    //滑动平均滤波
    long int tof_distance_blur;
    tof_distance[0] = dl1b_distance_mm;
    for(int i=19;i>0;i--){
        tof_distance[i] = tof_distance[i-1];
    }
    int count = 0;
    for(int i=0;i<20;i++){
        if(tof_distance[i] != 0){
            tof_distance_blur = tof_distance_blur + tof_distance[i];
            count++;
        }
    }
    //一阶低通滤波
    tof_distance_mm =0.8 * (uint16)(tof_distance_blur/count) + 0.2 * tof_distance_mm;


}
#endif




