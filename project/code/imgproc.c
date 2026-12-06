#include "zf_common_headfile.h"
#include "imgproc.h"
#include <assert.h>
#include <math.h>

int find_left_edge(const uint8 row[], int width, int start_col, uint8 threshold){
    if (start_col < 0 || start_col >= width)
    {
        return -1;
    }

    for(int col = start_col; col > 0; col--){
        if (row[col] >= threshold && row[col - 1] < threshold)
        {
            return col;
        }
        
    }

    return -1;
    
}

int find_right_edge(const uint8 row[], int width, int start_col, uint8 threshold)
{
    if (start_col < 0 || start_col >= width)
    {
        return -1;
    }

    for (int col = start_col; col < width - 1; col++)
    {
        if (row[col] >= threshold && row[col + 1] < threshold)
        {
            return col;
        }
    }

    return -1;
}

int find_center(const uint8 row[], int width, int start_col, uint8 threshold){
    int left = find_left_edge(row, width, start_col, threshold);
    int right = find_right_edge(row, width, start_col, threshold);

    if (left == -1 || right == -1)
    {
        return -1;
    }

    return (left+right)/2;
    
}

int find_error(const uint8 row[], int width, int start_col, int reference_col, uint8 threshold, int *error){
    int center = find_center(row, width, start_col, threshold);
    if(center==-1) return 0;
    *error = center - reference_col;
    return 1;
}

int find_frame_error(int scan_row, uint8 threshold, int *error){ 
    if(scan_row < 0 || scan_row >= MT9V03X_H) return 0;

    int reference_col = MT9V03X_W / 2;

    return find_error(mt9v03x_image[scan_row], MT9V03X_W, reference_col, reference_col, threshold, error); // ## 传行宽，阈��名与函数头丢�臄1�7
}

// block_size 为大亄1�7 1 的奇数，且整个邻域须位于图像内��1�7
static int calc_local_threshold(int x, int y, int block_size, int clip_value)
{
    int half = block_size / 2;
    int sum = 0;

    for (int dy = -half; dy <= half; dy++)
    {
        for (int dx = -half; dx <= half; dx++)
        {
            sum += mt9v03x_image[y + dy][x + dx];
        }
    }

    return sum / (block_size * block_size) - clip_value;
}

static void findline_adaptive(int block_size, int clip_value, int x, int y,
                              int pts[][2], int *num, int wall_turn)
{
    // 朝向依次为上、右、下、左，偏移按 (刄1�7, 衄1�7) 排列〄1�7
    static const int dir_front[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
    int capacity = *num;
    *num = 0;
    if (block_size < 3 || block_size % 2 == 0)
    {
        return;
    }

    int half = block_size / 2;
    int step = 0;
    int dir = 0;
    int turn = 0;
    while (step < capacity && turn < 4 &&
           half < x && x < MT9V03X_W - half - 1 &&
           half < y && y < MT9V03X_H - half - 1)
    {
        int local_thres = calc_local_threshold(x, y, block_size, clip_value);
        int front_x = x + dir_front[dir][0];
        int front_y = y + dir_front[dir][1];
        if (mt9v03x_image[front_y][front_x] < local_thres)
        {
            dir = (dir + 4 - wall_turn) % 4;
            turn++;
            continue;
        }

        int wall_dir = (dir + wall_turn) % 4;
        int diagonal_x = front_x + dir_front[wall_dir][0];
        int diagonal_y = front_y + dir_front[wall_dir][1];
        if (mt9v03x_image[diagonal_y][diagonal_x] < local_thres)
        {
            x = front_x;
            y = front_y;
        }
        else
        {
            x = diagonal_x;
            y = diagonal_y;
            dir = wall_dir;
        }

        pts[step][0] = x;
        pts[step][1] = y;
        step++;
        turn = 0;
    }
    *num = step;
}

void findline_lefthand_adaptive(int block_size, int clip_value,
                               int x, int y, int pts[][2], int *num)
{
    findline_adaptive(block_size, clip_value, x, y, pts, num, 3);
}

void findline_righthand_adaptive(int block_size, int clip_value,
                                int x, int y, int pts[][2], int *num)
{
    findline_adaptive(block_size, clip_value, x, y, pts, num, 1);
}

static int clip_point_index(int index, int min, int max)
{
    if (index < min)
    {
        return min;
    }
    if (index > max)
    {
        return max;
    }
    return index;
}

void blur_points(float pts_in[][2], int num, float pts_out[][2], int kernel)
{
    assert(kernel % 2 == 1);
    int half = kernel / 2;
    for (int i = 0; i < num; i++)
    {
        pts_out[i][0] = pts_out[i][1] = 0;
        for (int j = -half; j <= half; j++)
        {
            int index = clip_point_index(i + j, 0, num - 1);
            pts_out[i][0] += pts_in[index][0] * (half + 1 - abs(j));
            pts_out[i][1] += pts_in[index][1] * (half + 1 - abs(j));
        }
        pts_out[i][0] /= (2 * half + 2) * (half + 1) / 2;
        pts_out[i][1] /= (2 * half + 2) * (half + 1) / 2;
    }
}

void resample_points(float pts_in[][2], int num1, float pts_out[][2],
                     int *num2, float dist)
{
    if (!(dist > 0.0f))
    {
        *num2 = 0;
        return;
    }

    float remain = 0.0f;
    int len = 0;
    for (int i = 1; i < num1 && len < *num2; i++)
    {
        float x0 = pts_in[i - 1][0];
        float y0 = pts_in[i - 1][1];
        float dx = pts_in[i][0] - x0;
        float dy = pts_in[i][1] - y0;
        float dn = sqrtf(dx * dx + dy * dy);
        if (dn == 0.0f)
        {
            continue;
        }

        dx /= dn;
        dy /= dn;
        while (remain < dn && len < *num2)
        {
            x0 += dx * remain;
            y0 += dy * remain;
            pts_out[len][0] = x0;
            pts_out[len][1] = y0;
            len++;

            dn -= remain;
            remain = dist;
        }
        remain -= dn;
    }
    *num2 = len;
}

void local_angle_points(float pts_in[][2], int num, float angle_out[], int dist)
{
    for (int i = 0; i < num; i++)
    {
        if (i == 0 || i == num - 1 || dist <= 0)
        {
            angle_out[i] = 0.0f;
            continue;
        }

        int prev_index = clip_point_index(i - dist, 0, num - 1);
        int next_index = i + clip_point_index(dist, 0, num - 1 - i);

        float dx1 = pts_in[i][0] - pts_in[prev_index][0];
        float dy1 = pts_in[i][1] - pts_in[prev_index][1];
        float dx2 = pts_in[next_index][0] - pts_in[i][0];
        float dy2 = pts_in[next_index][1] - pts_in[i][1];

        if ((dx1 == 0.0f && dy1 == 0.0f) || (dx2 == 0.0f && dy2 == 0.0f))
        {
            angle_out[i] = 0.0f;
            continue;
        }

        float cross = dx1 * dy2 - dy1 * dx2;
        float dot = dx1 * dx2 + dy1 * dy2;
        angle_out[i] = atan2f(cross, dot);
    }
}

void nms_angle(float angle_in[], int num, float angle_out[], int kernel)
{
    assert(kernel % 2 == 1);
    int half = kernel / 2;
    for (int i = 0; i < num; i++)
    {
        angle_out[i] = angle_in[i];
        for (int j = -half; j <= half; j++)
        {
            int index = clip_point_index(i + j, 0, num - 1);
            if (fabsf(angle_in[index]) > fabsf(angle_out[i]))
            {
                angle_out[i] = 0.0f;
                break;
            }
        }
    }
}

// 左边线跟踪中线
void track_leftline(float pts_in[][2], int num, float pts_out[][2], int approx_num, float dist) {
    for (int i = 0; i < num; i++) {
        float dx = pts_in[clip_point_index(i + approx_num, 0, num - 1)][0] - pts_in[clip_point_index(i - approx_num, 0, num - 1)][0];
        float dy = pts_in[clip_point_index(i + approx_num, 0, num - 1)][1] - pts_in[clip_point_index(i - approx_num, 0, num - 1)][1];
        float dn = sqrt(dx * dx + dy * dy);
        if (dn == 0.0f)
        {
            pts_out[i][0] = pts_in[i][0];
            pts_out[i][1] = pts_in[i][1];
            continue;
        }
        dx /= dn;
        dy /= dn;
        pts_out[i][0] = pts_in[i][0] - dy * dist;
        pts_out[i][1] = pts_in[i][1] + dx * dist;
    }
}

// 右边线跟踪中线
void track_rightline(float pts_in[][2], int num, float pts_out[][2], int approx_num, float dist) {
    for (int i = 0; i < num; i++) {
        float dx = pts_in[clip_point_index(i + approx_num, 0, num - 1)][0] - pts_in[clip_point_index(i - approx_num, 0, num - 1)][0];
        float dy = pts_in[clip_point_index(i + approx_num, 0, num - 1)][1] - pts_in[clip_point_index(i - approx_num, 0, num - 1)][1];
        float dn = sqrt(dx * dx + dy * dy);
        if (dn == 0.0f)
        {
            pts_out[i][0] = pts_in[i][0];
            pts_out[i][1] = pts_in[i][1];
            continue;
        }
        dx /= dn;
        dy /= dn;
        pts_out[i][0] = pts_in[i][0] + dy * dist;
        pts_out[i][1] = pts_in[i][1] - dx * dist;
    }
}