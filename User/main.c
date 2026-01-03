#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "PID.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>//包含strtok，strcmp，atoi/atof
#include "Track.h"
#include "gw_gray_serial.h"
int16_t AX, AY, AZ, GX, GY, GZ;
uint8_t TimerErrorFlag;
uint16_t TimerCount;

float AngleAcc;
float AngleGyro;
float Angle;

uint8_t KeyNum, RunFlag;//RunFlag：PID运行标志位，0停止1运行

int16_t LeftPWM, RightPWM;

int16_t AvePWM, DifPWM;//平均PWM，差分PWM

float LeftSpeed , RightSpeed;//存储左右轮速

float AveSpeed , DifSpeed;//存储平均速度与差分速度
//*** 全局变量新增
uint8_t TrackMode = 0; // 0：手动模式  1：循迹自动模式
//***



PID_t AnglePID = {//运用位置式pid实现角度环（直立环）的控制
	.Kp = 4,
	.Ki = 0.15,
	.Kd = 4,
	
	.OutMax = 60,
	.OutMin = -60,
};

PID_t SpeedPID = {//运用位置式pid实现速度环的控制
	.Kp = -1.8,
	.Ki = -0.02,
	.Kd = 0,
	
	.OutMax = 20,
	.OutMin = -20,//角度环的最大倾斜角-20 - 20(可修改)
};

PID_t TurnPID = {//运用位置式pid实现转向环的控制
	.Kp = 5,
	.Ki = 2,
	.Kd = 0,
	
	.OutMax = 10,
	.OutMin = -10,//转向环的最大倾斜角-50 - 50(可修改)
};

int main(void)
{
	MPU6050_Init();
	BlueSerial_Init();
	LED_Init();
	Key_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	Timer_Init();
	
	//***
	xunji_Init(); // 新增：循迹传感器GPIO初始化
	//***
  
	while (1)
	{
		if (RunFlag) {LED_ON();} else {LED_OFF();}//PC13灯亮，小车运行
		
		
		KeyNum = Key_GetNum();
		if (KeyNum == 1)
		{
			if (RunFlag == 0)
			{
				PID_Init(&AnglePID);//启动PID并清零之前操作
				PID_Init(&SpeedPID);
				PID_Init(&TurnPID);
				
				RunFlag = 1;
			}
			else
			{
				RunFlag = 0;
				TrackMode = 0; // 停止时退出循迹模式
			}
		 }
		//***
		 // 新增：按键2切换循迹模式
         else if (KeyNum == 2 && RunFlag == 1)
         {
                TrackMode = !TrackMode;
			 //***
			 // 切换模式时重置相关PID，避免突变
			    PID_Init(&SpeedPID);
			    PID_Init(&TurnPID);
			 
			 
		 }
		
//BlueSerial_Printf("Angle:%f\r\n",Angle);

	}
}

void TIM1_UP_IRQHandler(void)//周期1ms
{
	//因为pid周期在10ms，所以要计次分频
	static uint16_t Count0 , Count1 ;//Count: pid周期(10ms) Count1：读取电机编码器周期(50ms)

	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		Key_Tick();
		
		Count0 ++;
		if (Count0 >= 10)//实现角度环控制
		{
			Count0 = 0;
			//第一步：获取最新的俯仰角；300ms几
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
			
			GY -= 24;
			
			AngleAcc = -atan2(AX, AZ) / 3.14159 * 180;
			
			AngleAcc -= 4;//校准角度
			
			AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01;//0.01计算周期（10ms）
			
			float Alpha = 0.01;//互补滤波也要用计算周期增大十倍
			Angle = Alpha * AngleAcc + (1 - Alpha) * AngleGyro;

			
			if (Angle > 60 || Angle < -60)
			{
				RunFlag = 0;//认为小车在Angle不在50 - -50，小车无法直立，停止运行
			}
			
			
			
			//第三步：pid计算,自平衡
			if (RunFlag)
			{
				AnglePID.Actual = Angle ;//实际俯仰角
				PID_Update(&AnglePID);//传递AnglePID地址
				
				AvePWM = -AnglePID.Out;//得出AvePWM，反转极性
				
				LeftPWM = AvePWM + DifPWM / 2;
				RightPWM = AvePWM - DifPWM / 2;
				
				//给PWM限幅在100之内
				if (LeftPWM > 100) {LeftPWM = 100;} else if (LeftPWM < -100) {LeftPWM = -100;}
				if (RightPWM > 100) {RightPWM = 100;} else if (RightPWM < -100) {RightPWM = -100;}
				
				//第三步：把pid输出的控制量作用于电机；
				Motor_SetPWM(1, LeftPWM);
				Motor_SetPWM(2, RightPWM);
			}
			else
			{
				Motor_SetPWM(1, 0);//电机停转，防止小车失控
				Motor_SetPWM(2, 0);
			}
		}
		
		   Count1++;
		
		if(Count1 >= 50)//速度环(不能太慢，不然编码器读取误差大
		{
			Count1 = 0;
			
			LeftSpeed = Encoder_Get(1) / 44.0 / 0.05 / 9.27666;//左电机计次 / 编码器极数 / 计数周期 / 减速比(转/s)
			RightSpeed = Encoder_Get(2) / 44.0 / 0.05 / 9.27666;
			
			AveSpeed = (LeftSpeed + RightSpeed) / 2.0;
			DifSpeed = LeftSpeed - RightSpeed;
			
			if(RunFlag)
			{
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = SpeedPID.Out;
			//转向环
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = -TurnPID.Out;

			}
			
			//***
			if (RunFlag && TrackMode == 1)
            {
				xunji_Update(); // 实时更新循迹状态，控制PID Target
//		        xunji_PrintData();
            }
			//***
		}
		
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			TimerErrorFlag = 1;
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}
		TimerCount = TIM_GetCounter(TIM1);
	}
}
