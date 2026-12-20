/***********************************************
模块：平衡小车核心控制模块
功能：5ms外部中断闭环控制（姿态解算、编码器测速、直立/速度/转向三环PID、安全保护）
***********************************************/
#include "control.h"

/**************************************************************************
函数功能：核心控制中断回调，由MPU6050的INT引脚每5ms触发一次
入口参数：GPIO_Pin 触发中断的引脚
返回  值：无
**************************************************************************/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	static int Voltage_Temp,Voltage_Count,Voltage_All;  //电压测量相关变量
	static u8 Flag_Target;                              //提供10ms分频基准
	int Encoder_Left,Encoder_Right;                     //左右编码器的脉冲计数
	int Balance_Pwm,Velocity_Pwm,Turn_Pwm;              //平衡环、速度环、转向环PWM变量
	if(GPIO_Pin==MPU6050_EXTI_Pin)
	{
		Flag_Target=!Flag_Target;
		Get_Angle(Way_Angle);                             //更新姿态，5ms一次
		Encoder_Left=-Read_Encoder(3);                    //读取左轮编码器，前进为正
		Encoder_Right=-Read_Encoder(4);                   //读取右轮编码器，前进为正
		Get_Velocity_Form_Encoder(Encoder_Left,Encoder_Right); //编码器读数转速度(mm/s)

		if(Flag_Target==1)                                //10ms采集一次电压并求均值
		{
			Voltage_Temp=Get_battery_volt();
			Voltage_Count++;
			Voltage_All+=Voltage_Temp;
			if(Voltage_Count==100)
			{
				Voltage=Voltage_All/100;
				Voltage_All=0;
				Voltage_Count=0;
			}
		}

		if(delay_flag==1)
		{
			delay_50++;
			if(delay_50==10) delay_50=0,delay_flag=0;       //为主循环提供50ms基准延时
		}

		Key();                                            //扫描按键，单击切换电机启停
		Balance_Pwm=Balance(Angle_Balance,Gyro_Balance);  //直立环PD控制
		Velocity_Pwm=Velocity(Encoder_Left,Encoder_Right);//速度环PI控制
		Turn_Pwm=Turn(Gyro_Turn);                         //转向环PD控制

		Motor_Left=Balance_Pwm+Velocity_Pwm+Turn_Pwm;     //左轮最终PWM
		Motor_Right=Balance_Pwm+Velocity_Pwm-Turn_Pwm;    //右轮最终PWM

		Motor_Left=PWM_Limit(Motor_Left,6900,-6900);      //PWM限幅
		Motor_Right=PWM_Limit(Motor_Right,6900,-6900);

		if(Pick_Up(Acceleration_Z,Angle_Balance,Encoder_Left,Encoder_Right)) //拿起保护
			Flag_Stop=1;
		if(Put_Down(Angle_Balance,Encoder_Left,Encoder_Right))               //放下恢复
			Flag_Stop=0;
		if(Turn_Off(Angle_Balance,Voltage)==0)            //无异常则输出PWM
			Set_Pwm(Motor_Left,Motor_Right);
	}
}

/**************************************************************************
函数功能：直立PD控制
入口参数：Angle 倾角；Gyro 角速度
返回  值：直立控制PWM
**************************************************************************/
int Balance(float Angle,float Gyro)
{
	float Angle_bias,Gyro_bias;
	int balance;
	Angle_bias=Middle_angle-Angle;
	Gyro_bias=0-Gyro;
	balance=-Balance_Kp/100*Angle_bias-Gyro_bias*Balance_Kd/100;
	return balance;
}

/**************************************************************************
函数功能：速度PI控制（支持远程前进/后退调速）
入口参数：encoder_left 左轮编码器读数；encoder_right 右轮编码器读数
返回  值：速度控制PWM
**************************************************************************/
int Velocity(int encoder_left,int encoder_right)
{
	static float velocity,Encoder_Least,Encoder_bias,Movement;
	static float Encoder_Integral,Target_Velocity;

	//================遥控前进后退目标速度====================//
	Target_Velocity = 50;
	if(Flag_front==1)       Movement=Target_Velocity/Flag_velocity;   //收到前进信号
	else if(Flag_back==1)   Movement=-Target_Velocity/Flag_velocity;  //收到后退信号
	else                    Movement=0;

	//================速度PI控制器=====================//
	Encoder_Least = 0-(encoder_left+encoder_right);     //速度偏差 = 目标速度 - 测量速度
	Encoder_bias *= 0.86;                               //一阶低通滤波
	Encoder_bias += Encoder_Least*0.14;
	Encoder_Integral += Encoder_bias;                   //积分出位移
	Encoder_Integral = Encoder_Integral + Movement;     //叠加遥控速度指令
	if(Encoder_Integral>10000)   Encoder_Integral=10000;  //积分限幅
	if(Encoder_Integral<-10000)  Encoder_Integral=-10000;
	velocity = -Encoder_bias*Velocity_Kp/100 - Encoder_Integral*Velocity_Ki/100;
	if(Turn_Off(Angle_Balance,Voltage)==1||Flag_Stop==1) Encoder_Integral=0; //电机关闭后清零积分
	return velocity;
}

/**************************************************************************
函数功能：转向PD控制
入口参数：gyro Z轴角速度
返回  值：转向控制PWM
**************************************************************************/
int Turn(float gyro)
{
	static float Turn_Target,turn,Turn_Amplitude=54;
	float Kp=Turn_Kp,Kd;

	if(1==Flag_Left)        Turn_Target=-Turn_Amplitude/Flag_velocity;
	else if(1==Flag_Right)  Turn_Target=Turn_Amplitude/Flag_velocity;
	else                    Turn_Target=0;

	if(1==Flag_front||1==Flag_back) Kd=Turn_Kd;
	else Kd=0;

	turn=Turn_Target*Kp/100+gyro*Kd/100;
	return turn;
}

/**************************************************************************
函数功能：赋值给电机PWM寄存器与方向引脚
入口参数：motor_left 左轮PWM；motor_right 右轮PWM
返回  值：无
**************************************************************************/
void Set_Pwm(int motor_left,int motor_right)
{
	if(motor_left>0)   AIN1=1, AIN2=0; //左轮前进
	else               AIN1=0, AIN2=1; //左轮后退
	PWMA=myabs(motor_left);

	if(motor_right>0)  BIN1=1, BIN2=0; //右轮前进
	else               BIN1=0, BIN2=1; //右轮后退
	PWMB=myabs(motor_right);
}

/**************************************************************************
函数功能：限制PWM幅值
**************************************************************************/
int PWM_Limit(int IN,int max,int min)
{
	int OUT = IN;
	if(OUT>max) OUT = max;
	if(OUT<min) OUT = min;
	return OUT;
}

/**************************************************************************
函数功能：按键控制小车启停
**************************************************************************/
void Key(void)
{
	u8 tmp;
	tmp=click_N_Double(50);
	if(tmp==1)
	{
		Flag_Stop=!Flag_Stop; //单击切换电机启停
	}
}

/**************************************************************************
函数功能：异常关闭电机（倾角过大、低电压或手动停止）
返回  值：1 异常；0 正常
**************************************************************************/
u8 Turn_Off(float angle, int voltage)
{
	u8 temp;
	if(angle<-40||angle>40||1==Flag_Stop||voltage<1000)
	{
		temp=1;
		AIN1=0;
		AIN2=0;
		BIN1=0;
		BIN2=0;
	}
	else
		temp=0;
	return temp;
}

/**************************************************************************
函数功能：获取姿态角
入口参数：way 1:DMP  2:卡尔曼滤波  3:互补滤波
**************************************************************************/
void Get_Angle(u8 way)
{
	float gyro_x,gyro_y;
	float Accel_Y,Accel_Z,Accel_X,Accel_Angle_x,Accel_Angle_y,Gyro_X,Gyro_Z,Gyro_Y;
	Temperature=Read_Temperature();
	if(way==1)
	{
		Read_DMP();
		Angle_Balance=Pitch;
		Gyro_Balance=gyro[0];
		Gyro_Turn=gyro[2];
		Acceleration_Z=accel[2];
	}
	else
	{
		Gyro_X=(I2C_ReadOneByte(devAddr,MPU6050_RA_GYRO_XOUT_H)<<8)+I2C_ReadOneByte(devAddr,MPU6050_RA_GYRO_XOUT_L);
		Gyro_Y=(I2C_ReadOneByte(devAddr,MPU6050_RA_GYRO_YOUT_H)<<8)+I2C_ReadOneByte(devAddr,MPU6050_RA_GYRO_YOUT_L);
		Gyro_Z=(I2C_ReadOneByte(devAddr,MPU6050_RA_GYRO_ZOUT_H)<<8)+I2C_ReadOneByte(devAddr,MPU6050_RA_GYRO_ZOUT_L);
		Accel_X=(I2C_ReadOneByte(devAddr,MPU6050_RA_ACCEL_XOUT_H)<<8)+I2C_ReadOneByte(devAddr,MPU6050_RA_ACCEL_XOUT_L);
		Accel_Y=(I2C_ReadOneByte(devAddr,MPU6050_RA_ACCEL_YOUT_H)<<8)+I2C_ReadOneByte(devAddr,MPU6050_RA_ACCEL_YOUT_L);
		Accel_Z=(I2C_ReadOneByte(devAddr,MPU6050_RA_ACCEL_ZOUT_H)<<8)+I2C_ReadOneByte(devAddr,MPU6050_RA_ACCEL_ZOUT_L);
		if(Gyro_X>32768)  Gyro_X-=65536;
		if(Gyro_Y>32768)  Gyro_Y-=65536;
		if(Gyro_Z>32768)  Gyro_Z-=65536;
		if(Accel_X>32768) Accel_X-=65536;
		if(Accel_Y>32768) Accel_Y-=65536;
		if(Accel_Z>32768) Accel_Z-=65536;
		Gyro_Balance=-Gyro_X;
		Accel_Angle_x=atan2(Accel_Y,Accel_Z)*180/PI;
		Accel_Angle_y=atan2(Accel_X,Accel_Z)*180/PI;
		gyro_x=Gyro_X/16.4;
		gyro_y=Gyro_Y/16.4;
		if(Way_Angle==2)
		{
			Pitch = -Kalman_Filter_x(Accel_Angle_x,gyro_x);
			Roll  = -Kalman_Filter_y(Accel_Angle_y,gyro_y);
		}
		else if(Way_Angle==3)
		{
			Pitch = -Complementary_Filter_x(Accel_Angle_x,gyro_x);
			Roll  = -Complementary_Filter_y(Accel_Angle_y,gyro_y);
		}
		Angle_Balance=Pitch;
		Gyro_Turn=Gyro_Z;
		Acceleration_Z=Accel_Z;
	}
}

/**************************************************************************
函数功能：绝对值函数
**************************************************************************/
int myabs(int a)
{
	int temp;
	if(a<0)  temp=-a;
	else     temp=a;
	return temp;
}

/**************************************************************************
函数功能：检测小车是否被拿起（安全保护）
**************************************************************************/
int Pick_Up(float Acceleration,float Angle,int encoder_left,int encoder_right)
{
	static u16 flag,count0,count1,count2;
	if(flag==0)
	{
		if(myabs(encoder_left)+myabs(encoder_right)<30) count0++;
		else count0=0;
		if(count0>10) flag=1,count0=0;
	}
	if(flag==1)
	{
		if(++count1>200) count1=0,flag=0;
		if(Acceleration>26000&&(Angle>(-20+Middle_angle))&&(Angle<(20+Middle_angle)))
			flag=2;
	}
	if(flag==2)
	{
		if(++count2>100) count2=0,flag=0;
		if(myabs(encoder_left+encoder_right)>70)
		{
			flag=0;
			return 1;
		}
	}
	return 0;
}

/**************************************************************************
函数功能：检测小车是否被放下
**************************************************************************/
int Put_Down(float Angle,int encoder_left,int encoder_right)
{
	static u16 flag,count;
	if(Flag_Stop==0) return 0;
	if(flag==0)
	{
		if(Angle>(-10+Middle_angle)&&Angle<(10+Middle_angle)&&encoder_left==0&&encoder_right==0)
			flag=1;
	}
	if(flag==1)
	{
		if(++count>50)
		{
			count=0;flag=0;
		}
		if(encoder_left>3&&encoder_right>3&&encoder_left<40&&encoder_right<40)
		{
			flag=0;
			return 1;
		}
	}
	return 0;
}

/**************************************************************************
函数功能：编码器读数转换为线速度（mm/s）
**************************************************************************/
void Get_Velocity_Form_Encoder(int encoder_left,int encoder_right)
{
	float Rotation_Speed_L,Rotation_Speed_R;
	Rotation_Speed_L = encoder_left*Control_Frequency/EncoderMultiples/Reduction_Ratio/Encoder_precision;
	Velocity_Left = Rotation_Speed_L*PI*Diameter_67;
	Rotation_Speed_R = encoder_right*Control_Frequency/EncoderMultiples/Reduction_Ratio/Encoder_precision;
	Velocity_Right = Rotation_Speed_R*PI*Diameter_67;
}
