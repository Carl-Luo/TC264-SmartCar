#include "zf_common_headfile.h"
bool LeftLineStraight = false;
bool RightLineStraight = false;
int min_points = 3; // 至少需要多少个点来判断直线
int scale = 10; // 缩放因子，用于将斜率差异转换为整数
float threshold = 20; // 斜率阈值（缩放后）示例
int num_left = sizeof(l_border) / sizeof(l_border[0]);
int num_right = sizeof(r_border) / sizeof(r_border[0]);
void velocity(void){
    LeftLineStraight = check_straight_optimized(l_border, 120, min_points,scale,  threshold);
    RightLineStraight = check_straight_optimized(r_border, 120, min_points,scale, threshold);
    if(LeftLineStraight==true && RightLineStraight==true && !lostLeftLine(40,60) &&!lostRightLine(40,60) ){
        Target_L = 22;
        Target_R = 22;
    }
    else{
        Target_L = 16;
        Target_R = 16;
    }

    //heigtest   shangdian   arc     duandian


}



// 使用整数运算近似斜率差异
bool check_slope_difference(int diff, int prediff, int scale, int threshold) {
    // 计算两个斜率之间的差值（近似为整数运算）
    int slope_diff = abs(diff * scale - prediff * scale);
    tft180_show_int(10,50,slope_diff,5);
   // tft180_show_int(0,70,y_diff,3);
    return slope_diff <= threshold;
}

// 检查是否检测到直线（优化版）
bool check_straight_optimized(uint8 imageSide[], int num, int min_points, int scale, int threshold) {
   // if (num < min_points) return false; // 如果点数太少，直接返回false
   //int count = 0;
    int prev_y_diff = imageSide[4] - imageSide[3]; // 初始化y的差值
    tft180_show_uint(10,70,imageSide[1],5);
    for (int i = 4; i < num - 3; i=i+3) {
        int y_diff = imageSide[i + 3] - imageSide[i];
       // count++;
        if (!check_slope_difference(y_diff, prev_y_diff, scale, threshold)) {
            return false;
        }
        prev_y_diff = y_diff; // 更新前一个y的差值
    }

    // 如果循环完成且未返回false，则认为检测到直线
    return true;
}


// 计算两点之间的斜率
float calculate_slope(int y1, int y2, int x1, int x2) {
    if (x1 == x2) return INFINITY; // 避免除以零的情况
    return (float)(y2 - y1) / (x2 - x1);
}

// 检查是否检测到直线
bool check_straight(int ImageSide[], int num, int min_points, float k_thres) {
    if (num < min_points) return false; // 如果点数太少，直接返回false

    float prev_slope = calculate_slope(ImageSide[1], ImageSide[0], 1, 0); // 初始化斜率

    for (int i = 1; i < num - 1; i++) {
        float current_slope = calculate_slope(ImageSide[i + 1], ImageSide[i], i + 1, i);

        // 如果当前斜率和前一个斜率之间的绝对差值超过了阈值，则认为这不是直线
        if (fabs(current_slope - prev_slope) > k_thres) {
            return false;
        }

        prev_slope = current_slope; // 更新前一个斜率
    }

    // 如果循环完成且未返回false，则认为检测到直线
    return true;
}

