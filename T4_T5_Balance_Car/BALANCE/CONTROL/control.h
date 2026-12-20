/***********************************************
模块：平衡小车核心控制头文件
功能：直立环PD、速度环PI、转向环PD及保护逻辑声明
***********************************************/
#ifndef __CONTROL_H
#define __CONTROL_H
#include "sys.h"

#define PI                 3.14159265 //圆周率
#define Control_Frequency  200.0      //编码器读取频率(Hz)
#define Diameter_67        67.0       //轮子直径(mm)
#define EncoderMultiples   4.0        //编码器倍频数
#define Encoder_precision  13.0       //编码器精度(线)
#define Reduction_Ratio    30.0       //减速比
#define Perimeter          210.4867   //轮子周长(mm)

#define DIFFERENCE 100
#define INT PAin(12)                  //PA12连接到MPU6050的中断引脚

int Balance(float angle,float gyro);
int Velocity(int encoder_left,int encoder_right);
int Turn(float gyro);
void Set_Pwm(int motor_left,int motor_right);
void Key(void);
int PWM_Limit(int IN,int max,int min);
u8 Turn_Off(float angle, int voltage);
void Get_Angle(u8 way);
int myabs(int a);
int Pick_Up(float Acceleration,float Angle,int encoder_left,int encoder_right);
int Put_Down(float Angle,int encoder_left,int encoder_right);
void Get_Velocity_Form_Encoder(int encoder_left,int encoder_right);

#endif
