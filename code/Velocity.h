/*
 * Velocity.h
 *
 *  Created on: 2024Äê5ÔÂ11ÈÕ
 *      Author: 31947
 */

#ifndef CODE_VELOCITY_H_
#define CODE_VELOCITY_H_



extern float threshold;

void velocity(void);
bool check_slope_difference(int diff, int prediff, int scale, int threshold);
bool check_straight_optimized(uint8 imageSide[], int num, int min_points, int scale, int threshold);

bool check_straight(int ImageSide[], int num, int min_points, float k_thres);



#endif /* CODE_VELOCITY_H_ */
