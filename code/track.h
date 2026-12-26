#ifndef CODE_TRACK_H_
#define CODE_TRACK_H_

#include "zf_common_headfile.h"
#include "camera.h"

extern uint8 trackline[MT9V03X_H];
extern float road_half_width[MT9V03X_H];

extern float average_point;
extern float moveMidLine;

// 定义巡线模式枚举类型
enum track_type_e {
    TRACK_LEFT,   // 沿左边线 + 透视半宽
    TRACK_RIGHT,  // 沿右边线 - 透视半宽
    TRACK_MID,    // 沿中线
};

// 定义当前循线模式
extern enum track_type_e track_type;

void track_init_road_width(void);
void track_update_road_width(void);
void switch_trackline(void);
void choose_tracktype(enum track_type_e TRACK_TYPE);
void get_average_point(void);

#endif /* CODE_TRACK_H_ */
