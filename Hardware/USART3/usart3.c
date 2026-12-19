/***********************************************
模块：串口3遥控指令解包与PID在线调参模块
***********************************************/
#include "usart3.h"

u8 Usart3_Receive_buf[1]; //串口3接收中断单字节缓冲
u8 Usart3_Receive;        //最近接收到的指令字节

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *UartHandle)
{
	if(UartHandle->Instance == USART3)
	{
		static int uart_receive = 0;
		static u8 Flag_PID, i, j, Receive[50];
		static float Data;

		uart_receive = Usart3_Receive_buf[0];
		Usart3_Receive = uart_receive;

		// 速度挡位切换
		if(uart_receive == 0x59) Flag_velocity = 2; //低速挡
		if(uart_receive == 0x58) Flag_velocity = 1; //高速挡

		// 遥控方向指令解包
		if(uart_receive > 10)
		{
			if(uart_receive == 0x5A)                                              Flag_front=0, Flag_back=0, Flag_Left=0, Flag_Right=0; //刹车
			else if(uart_receive == 0x41)                                         Flag_front=1, Flag_back=0, Flag_Left=0, Flag_Right=0; //前
			else if(uart_receive == 0x45)                                         Flag_front=0, Flag_back=1, Flag_Left=0, Flag_Right=0; //后
			else if(uart_receive == 0x42 || uart_receive == 0x43 || uart_receive == 0x44)
			                                                                      Flag_front=0, Flag_back=0, Flag_Left=0, Flag_Right=1; //右
			else if(uart_receive == 0x46 || uart_receive == 0x47 || uart_receive == 0x48)
			                                                                      Flag_front=0, Flag_back=0, Flag_Left=1, Flag_Right=0; //左
			else                                                                  Flag_front=0, Flag_back=0, Flag_Left=0, Flag_Right=0; //刹车
		}
		else
		{
			if(uart_receive == 0x00)                                              Flag_front=0, Flag_back=0, Flag_Left=0, Flag_Right=0;
			else if(uart_receive == 0x01)                                         Flag_front=1, Flag_back=0, Flag_Left=0, Flag_Right=0;
			else if(uart_receive == 0x05)                                         Flag_front=0, Flag_back=1, Flag_Left=0, Flag_Right=0;
			else if(uart_receive == 0x02 || uart_receive == 0x03 || uart_receive == 0x04)
			                                                                      Flag_front=0, Flag_back=0, Flag_Left=0, Flag_Right=1;
			else if(uart_receive == 0x06 || uart_receive == 0x07 || uart_receive == 0x08)
			                                                                      Flag_front=0, Flag_back=0, Flag_Left=1, Flag_Right=0;
			else                                                                  Flag_front=0, Flag_back=0, Flag_Left=0, Flag_Right=0;
		}

		// 在线PID参数帧解包 ({...})
		if(Usart3_Receive == 0x7B) Flag_PID = 1; //起始符 '{'
		if(Usart3_Receive == 0x7D) Flag_PID = 2; //结束符 '}'

		if(Flag_PID == 1)
		{
			if(i < sizeof(Receive) - 1) Receive[i++] = Usart3_Receive;
		}
		if(Flag_PID == 2)
		{
			if(Receive[3] == 0x50) PID_Send = 1;
			else if(Receive[1] != 0x23)
			{
				for(j = i; j >= 4; j--)
				{
					Data += (Receive[j - 1] - 48) * pow(10, i - j);
				}
				switch(Receive[1])
				{
					case 0x30: Balance_Kp  = Data; break;
					case 0x31: Balance_Kd  = Data; break;
					case 0x32: Velocity_Kp = Data; break;
					case 0x33: Velocity_Ki = Data; break;
					case 0x34: Turn_Kp     = Data; break;
					case 0x35: Turn_Kd     = Data; break;
					default: break;
				}
			}
			Flag_PID = 0;
			i = 0;
			j = 0;
			Data = 0;
			memset(Receive, 0, sizeof(Receive));
		}

		HAL_UART_Receive_IT(&huart3, Usart3_Receive_buf, sizeof(Usart3_Receive_buf));
	}
}
