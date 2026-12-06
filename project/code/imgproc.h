#ifndef IMGPROC_H
#define IMGPROC_H

#include "zf_common_typedef.h"

int find_frame_error(int scan_row, uint8 threshold, int *error);

// num 调用前为 pts 的容量，调用后为实际写入的点数。
void findline_lefthand_adaptive(int block_size, int clip_value,
                               int x, int y, int pts[][2], int *num);
void findline_righthand_adaptive(int block_size, int clip_value,
                                int x, int y, int pts[][2], int *num);

// 输入和输出使用独立数组，窗口大小为正奇数。
void blur_points(float pts_in[][2], int num, float pts_out[][2], int kernel);

// 输入和输出使用独立数组。调用前 *num2 是输出容量，调用后是有效点数。
void resample_points(float pts_in[][2], int num1, float pts_out[][2],
                     int *num2, float dist);

void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist);

// 输入和输出使用独立数组，窗口大小为正奇数。
void nms_angle(float angle_in[], int num, float angle_out[], int kernel);

// 从左边线向赛道内侧偏移得到中线。approx_num 为前后取点间隔，dist 为偏移距离。
void track_leftline(float pts_in[][2], int num, float pts_out[][2],
                    int approx_num, float dist);
// 从右边线向赛道内侧偏移得到中线。参数含义同 track_leftline。
void track_rightline(float pts_in[][2], int num, float pts_out[][2],
                     int approx_num, float dist);

#endif
