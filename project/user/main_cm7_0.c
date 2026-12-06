/*********************************************************************************************************************
* CYT4BB Opensource Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 CYT4BB 开源库的一部分
*
* CYT4BB 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main_cm7_0
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 9.40.1
* 适用平台          CYT4BB
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2024-1-4       pudding            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "imgproc.h"
#include "camera_param.h"
#include <math.h>
// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完

// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设
// 本例程是开源库空工程 可用作移植或者测试各类内外设

// **************************** 代码区域 ****************************

/* 追踪结果：每个点存一对 (x, y) 坐标 */
static int ipts0[MT9V03X_H][2];
static int ipts1[MT9V03X_H][2];
static int ipts0_num;
static int ipts1_num;

/* 逆透视后的左右边线点，每个点存一对俯视坐标 */
static float rpts0[MT9V03X_H][2];
static float rpts1[MT9V03X_H][2];
static int rpts0_num;
static int rpts1_num;

/* 滤波后的左右边线点及点数 */
static float rpts0b[MT9V03X_H][2];
static float rpts1b[MT9V03X_H][2];
static int rpts0b_num;
static int rpts1b_num;
static float line_blur_kernel = 7.0f;

/* 等距采样后的左右边线点及点数 */
static float rpts0s[MT9V03X_H][2];
static float rpts1s[MT9V03X_H][2];
static int rpts0s_num;
static int rpts1s_num;

static float sample_dist = 0.02f;      // 采样间距，单位是米
static float pixel_per_meter = 102.0f; // 俯视图每米对应的像素数，暂用上交的值

/* 左右边线各点的局部转角及个数 */
static float rpts0a[MT9V03X_H];
static float rpts1a[MT9V03X_H];
static int rpts0a_num;
static int rpts1a_num;
static float angle_dist = 0.2f;  // 计算转角时，向前和向后各取 0.2 米

/* 非极大值抑制后的左右边线角度及个数 */
static float rpts0an[MT9V03X_H];
static float rpts1an[MT9V03X_H];
static int rpts0an_num;
static int rpts1an_num;

/* 分别由左右边线推算出的中线点及点数 */
static float rptsc0[MT9V03X_H][2];
static float rptsc1[MT9V03X_H][2];
static int rptsc0_num;
static int rptsc1_num;

#define ROAD_WIDTH (0.45f)  // 赛道宽度，单位是米，暂沿用上交的值

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M); 	// 时钟配置及系统初始化<务必保留>
    debug_init();                       // 调试串口信息初始化
    // 此处编写用户代码 例如外设初始化代码等
    
    
    
        
    // 此处编写用户代码 例如外设初始化代码等
    while(true)
    {
        // 此处编写需要循环执行的代码

 
        
      
        // 此处编写需要循环执行的代码
    }
}

// **************************** 代码区域 ****************************
void process_image(){
    const int begin_y = 90;       // 在第 90 行找起点
    const int begin_x = 16;       // 从中心列分别向左右偏开 16 列
    const uint8 threshold = 140;  // 找起点时用的固定阈值
    const int block_size = 7;      // 追踪时用 7×7 的邻域算局部阈值
    const int clip_value = 2;      // 局部平均灰度减去 2

    int x1 = MT9V03X_W / 2 - begin_x;
    int y1 = begin_y;
    ipts0_num = sizeof(ipts0) / sizeof(ipts0[0]);

    for(; x1 > 0; x1--){
        if (mt9v03x_image[y1][x1 - 1] < threshold) break;
    }
    if (mt9v03x_image[y1][x1] >= threshold)
    {
        findline_lefthand_adaptive(block_size, clip_value, x1, y1, ipts0, &ipts0_num);
    }else{
        ipts0_num = 0;
    }

    int x2 = MT9V03X_W / 2 + begin_x;
    int y2 = begin_y;
    ipts1_num = sizeof(ipts1) / sizeof(ipts1[0]);

    for (; x2 < MT9V03X_W - 1; x2++) {
        if (mt9v03x_image[y2][x2 + 1] < threshold) break;
    }
    if (mt9v03x_image[y2][x2] >= threshold)
    {
        findline_righthand_adaptive(block_size, clip_value, x2, y2, ipts1, &ipts1_num);
    }else{
        ipts1_num = 0;
    }

    for (int i = 0; i < ipts0_num; i++)
    {
        rpts0[i][0] = mapx[ipts0[i][1]][ipts0[i][0]];
        rpts0[i][1] = mapy[ipts0[i][1]][ipts0[i][0]];
    }
     rpts0_num = ipts0_num;

     for (int i = 0; i < ipts1_num; i++) {
        rpts1[i][0] = mapx[ipts1[i][1]][ipts1[i][0]];
        rpts1[i][1] = mapy[ipts1[i][1]][ipts1[i][0]];
    }
    rpts1_num = ipts1_num;

    // 边线滤波
    blur_points(rpts0, rpts0_num, rpts0b, (int)round(line_blur_kernel));
    rpts0b_num = rpts0_num;
    blur_points(rpts1, rpts1_num, rpts1b, (int)round(line_blur_kernel));
    rpts1b_num = rpts1_num;

    // 边线等距采样
    rpts0s_num = sizeof(rpts0s) / sizeof(rpts0s[0]);
    resample_points(rpts0b, rpts0b_num, rpts0s, &rpts0s_num, sample_dist * pixel_per_meter);
    rpts1s_num = sizeof(rpts1s) / sizeof(rpts1s[0]);
    resample_points(rpts1b, rpts1b_num, rpts1s, &rpts1s_num, sample_dist * pixel_per_meter);

    // 边线局部角度变化率
    local_angle_points(rpts0s, rpts0s_num, rpts0a, (int)round(angle_dist / sample_dist));
    rpts0a_num = rpts0s_num;
    local_angle_points(rpts1s, rpts1s_num, rpts1a, (int)round(angle_dist / sample_dist));
    rpts1a_num = rpts1s_num;

    // 角度变化率非极大抑制
    nms_angle(rpts0a, rpts0a_num, rpts0an, (int) round(angle_dist / sample_dist) * 2 + 1);
    rpts0an_num = rpts0a_num;
    nms_angle(rpts1a, rpts1a_num, rpts1an, (int) round(angle_dist / sample_dist) * 2 + 1);
    rpts1an_num = rpts1a_num;

    // 左右中线追踪
    track_leftline(rpts0s, rpts0s_num, rptsc0, (int)round(angle_dist / sample_dist), pixel_per_meter * ROAD_WIDTH / 2);
    rptsc0_num = rpts0s_num;
    track_rightline(rpts1s, rpts1s_num, rptsc1, (int)round(angle_dist / sample_dist), pixel_per_meter * ROAD_WIDTH / 2);
    rptsc1_num = rpts1s_num;
}