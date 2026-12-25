
#include "ramp.h"


int64 ramp_encoder = 0;
int16 ramp_flag = 0;
uint8 ramp_num = 0;//当前坡道次数
uint8 ramp_num_total = 1;//赛道内总坡道次数
enum ramp_type_e ramp_type = RAMP_NONE;



