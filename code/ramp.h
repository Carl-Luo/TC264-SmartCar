
#ifndef CODE_RAMP_H_
#define CODE_RAMP_H_

#include "zf_common_headfile.h"

#include "gyro.h"



enum ramp_type_e {
    RAMP_NONE = 0,                            // 非坡道模式
    RAMP_IN,
    RAMP_UP,
    RAMP_TOP,
    RAMP_DOWN,
    RAMP_SPEEDUP
};
extern enum ramp_type_e ramp_type;
extern uint8 ramp_num;
extern uint8 ramp_num_total;


#endif /* CODE_RAMP_H_ */
