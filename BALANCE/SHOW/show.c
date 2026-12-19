/***********************************************
模块：OLED显示与串口调试输出模块
功能：OLED实时状态刷新、串口3蓝牙APP状态回传、串口1电脑调试信息打印
***********************************************/
#include "show.h"

float Velocity_Left,Velocity_Right; //车轮速度(mm/s)

/**************************************************************************
函数功能：OLED显示姿态、速度、PWM与电池电压
**************************************************************************/
void oled_show(void)
{
	//=============第一行显示滤波方式与运行模式=======================//
	if(Way_Angle==1)      OLED_ShowString(0,0,"DMP   ");
	else if(Way_Angle==2) OLED_ShowString(0,0,"Kalman");
	else if(Way_Angle==3) OLED_ShowString(0,0,"C F   ");
	OLED_ShowString(60,0,"Normal  ");

	//=============第二行显示倾角=======================//
	OLED_ShowString(0,10,"Angle");
	if(Angle_Balance<0) OLED_ShowString(48,10,"-");
	else                OLED_ShowString(48,10,"+");
	OLED_ShowNumber(56,10,myabs((int)Angle_Balance),3,12);

	//=============第三行显示角速度===============//
	OLED_ShowString(0,20,"Gyrox");
	if(Gyro_Balance<0)  OLED_ShowString(42,20,"-");
	else                OLED_ShowString(42,20,"+");
	OLED_ShowNumber(50,20,myabs((int)Gyro_Balance),4,12);

	//=============第四行显示左轮PWM与速度=======================//
	OLED_ShowString(0,30,"L");
	if(Motor_Left<0)    OLED_ShowString(16,30,"-");
	else                OLED_ShowString(16,30,"+");
	OLED_ShowNumber(26,30,myabs((int)Motor_Left),4,12);

	if(Velocity_Left<0) OLED_ShowString(60,30,"-");
	else                OLED_ShowString(60,30,"+");
	OLED_ShowNumber(68,30,myabs((int)Velocity_Left),4,12);
	OLED_ShowString(96,30,"mm/s");

	//=============第五行显示右轮PWM与速度=======================//
	OLED_ShowString(0,40,"R");
	if(Motor_Right<0)    OLED_ShowString(16,40,"-");
	else                 OLED_ShowString(16,40,"+");
	OLED_ShowNumber(26,40,myabs((int)Motor_Right),4,12);

	if(Velocity_Right<0) OLED_ShowString(60,40,"-");
	else                 OLED_ShowString(60,40,"+");
	OLED_ShowNumber(68,40,myabs((int)Velocity_Right),4,12);
	OLED_ShowString(96,40,"mm/s");

	//=============第六行显示电压与电机开关=======================//
	OLED_ShowString(0,50,"V");
	OLED_ShowString(30,50,".");
	OLED_ShowString(64,50,"V");
	OLED_ShowNumber(19,50,Voltage/100,2,12);
	OLED_ShowNumber(42,50,Voltage/10%10,1,12);
	OLED_ShowNumber(50,50,Voltage%10,1,12);
	if(Flag_Stop) OLED_ShowString(95,50,"OFF");
	else          OLED_ShowString(95,50,"ON ");

	OLED_Refresh_Gram();
}

/**************************************************************************
函数功能：通过串口3向遥控APP发送状态数据
**************************************************************************/
void APP_Show(void)
{
	static u8 flag;
	int Encoder_Left_Show,Encoder_Right_Show,Voltage_Show;
	Voltage_Show=(Voltage-1000)*2/3;
	if(Voltage_Show<0)Voltage_Show=0;
	if(Voltage_Show>100)Voltage_Show=100;

	Encoder_Right_Show=Velocity_Right*1.1;
	if(Encoder_Right_Show<0) Encoder_Right_Show=-Encoder_Right_Show;
	Encoder_Left_Show=Velocity_Left*1.1;
	if(Encoder_Left_Show<0) Encoder_Left_Show=-Encoder_Left_Show;

	flag=!flag;
	if(PID_Send==1)
	{
		printf("{C%d:%d:%d:%d:%d:%d:%d:%d:%d}$",(int)Balance_Kp,(int)Balance_Kd,(int)Velocity_Kp,(int)Velocity_Ki,(int)Turn_Kp,(int)Turn_Kd,0,0,0);
		PID_Send=0;
	}
	else if(flag==0)
		printf("{A%d:%d:%d:%d}$",(int)Encoder_Left_Show,(int)Encoder_Right_Show,(int)Voltage_Show,(int)Angle_Balance);
	else
		printf("{B%d:%d:%d}$",(int)Pitch,(int)Roll,(int)Yaw);
}

/**************************************************************************
函数功能：通过串口1(115200bps)向电脑串口助手输出实时调试信息
说明：每4个主循环周期(约200ms)发送一次，避免刷屏过快
**************************************************************************/
void Debug_UART1_Show(void)
{
	static u8 uart1_div = 0;
	char debug_buf[160];
	int len;

	if(++uart1_div < 4) return;
	uart1_div = 0;

	len = snprintf(debug_buf, sizeof(debug_buf),
		"State:%s | Angle:%.2f deg | VelL:%.1f VelR:%.1f mm/s | PWM:%d,%d | Volt:%.2fV | Cmd:F%d B%d L%d R%d\r\n",
		Flag_Stop ? "STOP" : "RUN ",
		Angle_Balance,
		Velocity_Left,
		Velocity_Right,
		Motor_Left,
		Motor_Right,
		Voltage / 100.0f,
		Flag_front, Flag_back, Flag_Left, Flag_Right);

	if(len > 0)
	{
		if(len >= (int)sizeof(debug_buf)) len = sizeof(debug_buf) - 1;
		HAL_UART_Transmit(&huart1, (uint8_t *)debug_buf, (uint16_t)len, 50);
	}
}
