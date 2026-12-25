/*
 * tof.h
 *
 *  Created on: 2024Äê2ÔÂ21ÈÕ
 *      Author: Lenovo
 */

#ifndef CODE_TOF_H_
#define CODE_TOF_H_

#include "zf_common_headfile.h"


extern uint16 tof_distance_mm;
extern uint16 tof_distance[20];
void tof_init(void);
void tof_get_distance(void);

#endif /* CODE_TOF_H_ */
