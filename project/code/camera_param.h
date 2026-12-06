#ifndef CAMERA_PARAM_H
#define CAMERA_PARAM_H

#include "zf_device_mt9v03x.h"

// 按原图的 [行][列] 查找对应的俯视坐标，表数据由相机标定生成。
extern const float mapx[MT9V03X_H][MT9V03X_W];
extern const float mapy[MT9V03X_H][MT9V03X_W];

#endif
