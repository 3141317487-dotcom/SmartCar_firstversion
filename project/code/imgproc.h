#ifndef IMGPROC_H
#define IMGPROC_H

#include "zf_common_typedef.h"

int find_frame_error(int scan_row, uint8 threshold, int *error);

// num 调用前为 pts 的容量，调用后为实际写入的点数。
void findline_lefthand_adaptive(int block_size, int clip_value,
                               int x, int y, int pts[][2], int *num);
void findline_righthand_adaptive(int block_size, int clip_value,
                                int x, int y, int pts[][2], int *num);

// 左右点数调用前为各自数组容量，调用后为各自有效点数。
void find_frame_edges(int scan_row, uint8 threshold, int block_size, int clip_value,
                      int left_pts[][2], int *left_num,
                      int right_pts[][2], int *right_num);

// 输入和输出使用独立数组，窗口大小为正奇数。
void blur_points(float pts_in[][2], int num, float pts_out[][2], int kernel);

// Use separate input and output arrays. num2 is capacity in, point count out.
void resample_points(float pts_in[][2], int num1, float pts_out[][2],
                     int *num2, float dist);

void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist);

// Use separate input and output arrays and a positive odd kernel.
void nms_angle(float angle_in[], int num, float angle_out[], int kernel);

#endif
