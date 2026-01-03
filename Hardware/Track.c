#include "stm32f10x.h"
#include "stdio.h"
#include "string.h"
#include "BlueSerial.h"
#include "gw_gray_serial.h"
#include "gw_grayscale_sensor.h"
#include "delay.h"
#include "Track.h"
#include "PID.h"

#define GW_GRAY_SERIAL_GPIO_GROUP GPIOB
#define GW_GRAY_SERIAL_GPIO_CLK GPIO_Pin_8
#define GW_GRAY_SERIAL_GPIO_DAT GPIO_Pin_9


/*
全局变量
*/
uint8_t rx_buff[256]={0};//uart1打印用的，不用管，不要动
uint8_t Digtal;//数字量数据
float xun;     // 循迹加权计算结果***
float last_xun = 0; // 上一次的循迹结果（用于异常补偿）
uint8_t Digtal_stable = 0; // 稳定的8位传感器数据，初始值0即可


extern PID_t SpeedPID;
extern PID_t TurnPID;
extern uint8_t KeyNum;
extern uint8_t  RunFlag;
extern uint8_t TrackMode;

/**
 * 初始化gpio
 */
void spl_gw_gray_serial_init()
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GW_GRAY_SERIAL_GPIO_DAT;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GW_GRAY_SERIAL_GPIO_GROUP, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GW_GRAY_SERIAL_GPIO_CLK;
	GPIO_Init(GW_GRAY_SERIAL_GPIO_GROUP, &GPIO_InitStructure);
}

// 循迹初始化（仅初始化GPIO）
void xunji_Init(void)
{
    spl_gw_gray_serial_init();  // 灰度传感器GPIO初始化
	
}

void xunji_Update(void)
{
    
    uint8_t Digtal_tmp1, Digtal_tmp2, Digtal_tmp3;
    // 连续快速读取3次传感器数据（快速读取可避免真实状态变化的影响）
    Digtal_tmp1 = gw_gray_serial_read(GW_GRAY_SERIAL_GPIO_GROUP, GW_GRAY_SERIAL_GPIO_CLK, GW_GRAY_SERIAL_GPIO_DAT);
    Digtal_tmp2 = gw_gray_serial_read(GW_GRAY_SERIAL_GPIO_GROUP, GW_GRAY_SERIAL_GPIO_CLK, GW_GRAY_SERIAL_GPIO_DAT);
    Digtal_tmp3 = gw_gray_serial_read(GW_GRAY_SERIAL_GPIO_GROUP, GW_GRAY_SERIAL_GPIO_CLK, GW_GRAY_SERIAL_GPIO_DAT);

    // 只有3次采样完全一致，才认为是真实状态，更新稳定状态
    if((Digtal_tmp1 == Digtal_tmp2) && (Digtal_tmp2 == Digtal_tmp3)){
        Digtal_stable = Digtal_tmp1; // 更新稳定状态
    }
    // 若3次不一致，不更新Digtal_stable，沿用之前的稳定状态（过滤跳变）
    Digtal = Digtal_stable; // 后续解析使用稳定状态，而非瞬时状态

	if (TrackMode == 1)
   {  
        switch(Digtal) {
            // 直行状态：匹配多个直行状态
            case 0x18: //00011000
                SpeedPID.Target = 1.0; // 大幅降速，减少惯性导致的摆幅
                TurnPID.Target = 0;
                break;
             
            // 小右转（传感器轻微右偏）
            case 0x0E:  // 0000 1110
			case 0x0C:  //0000 1100
				
                SpeedPID.Target = 0.8; 
                TurnPID.Target = -2.5; 
                break;
            // 大右转（传感器大幅右偏/冲出）
            case 0x0F:   //0000 1111
                SpeedPID.Target = 0.65; 
                TurnPID.Target = -1.5; 
                break;
			case 0x03:   //0000 0011
			case 0x01:   //0000 0001
                SpeedPID.Target = 0.65; 
                TurnPID.Target = -0.6; 
                break;
			
			// 全右转（传感器轻微左偏）
//            case 0xFF:  // 11111111
//                SpeedPID.Target = 0.45;
//                TurnPID.Target = -2.0;  // 对称减小左转幅度
//			    break;
			// 全右转（传感器轻微左偏）
            case 0xFF:  // 11111111
                SpeedPID.Target = 0.6;
                TurnPID.Target = 0;  // 对称减小左转幅度
			    break;
//			
			
			
//			
            // 小左转（传感器轻微左偏）
            case 0x70:  // 0111 0000
                SpeedPID.Target = 0.8;
                TurnPID.Target = 0.8;  // 对称减小左转幅度
                break;
	
            // 大左转（传感器大幅左偏）
            case 0xF0:  // 1111 0000
                SpeedPID.Target = 0.6;
                TurnPID.Target = 1.4;  // 对称减小左转幅度
                break;
//			
                
                
			
             default: // 异常情况：小幅减速+回正
               SpeedPID.Target = 1.0; // 大幅降速，减少惯性导致的摆幅
                TurnPID.Target = 0;
                break;
//		}

       
    }
   
 }
   }
//***
// 蓝牙打印灰度传感器数据（复用官方的打印格式）
//void xunji_PrintData(void)
//{
//    // 1. 清空缓存（避免残留数据）
//    memset(rx_buff, 0, 256);
//    
//    // 2. 按官方格式格式化数据（和官方输出完全一致）
//    sprintf((char *)rx_buff, 
//            "Digtal %d-%d-%d-%d-%d-%d-%d-%d\r\n",
//            (Digtal>>0)&0x01,  // 第1路
//            (Digtal>>1)&0x01,  // 第2路
//            (Digtal>>2)&0x01,  // 第3路
//            (Digtal>>3)&0x01,  // 第4路
//            (Digtal>>4)&0x01,  // 第5路
//            (Digtal>>5)&0x01,  // 第6路
//            (Digtal>>6)&0x01,  // 第7路
//            (Digtal>>7)&0x01); // 第8路
//    
//    // 3. 蓝牙串口发送（替换官方的uart1_send_string）
//	Delay_ms(50);
//    BlueSerial_Printf("%s", rx_buff);
////	
//}

//***

