/***********************************************
模块：OLED显示与串口调试输出头文件
***********************************************/
#ifndef __SHOW_H
#define __SHOW_H
#include "sys.h"

extern float Velocity_Left,Velocity_Right; //左轮速度、右轮速度(mm/s)

void oled_show(void);
void APP_Show(void);
void Debug_UART1_Show(void);

#endif
