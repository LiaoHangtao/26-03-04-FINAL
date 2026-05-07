/*
这个模块原本为了蓝牙串口收发而设计
现在临时征用为：所有串口收发的统一文件
*/



#include "bluetooth.h"
#include "main.h"
#include "motor.h"
#include <stdio.h>


extern UART_HandleTypeDef UART_BLUETOOTH_PORT;

uint8_t uart1_rx_buf[20];//接收缓存区
uint8_t uart1_rx_flag=0;//接收一帧结束标志
uint8_t uart1_rx_len=0;//接收字节长度

uint8_t msg[]="1";

//接收缓存数组
//8路循迹模块：
uint16_t msg_8adc[8];

int cpltTag=0;



/*指令：
f前进
b后退
l左转
r右转

*/


void Bluetooth_Init(void){
	HAL_UART_Receive_DMA(&UART_BLUETOOTH_PORT,uart1_rx_buf,1);
	
}

//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
//	if(huart==&UART_BLUETOOTH_PORT){
//		sprintf((char *)msg,"%d\n",cpltTag);
//		HAL_UART_Transmit(&UART_BLUETOOTH_PORT,uart1_rx_buf,sizeof(uart1_rx_buf),HAL_MAX_DELAY);
//		HAL_UART_Transmit(&UART_BLUETOOTH_PORT,msg,sizeof(msg),HAL_MAX_DELAY);
//		
//		cpltTag=1;
//		
//		sprintf((char *)msg,"%d\n",cpltTag);
//		HAL_UART_Transmit(&UART_BLUETOOTH_PORT,msg,sizeof(msg),HAL_MAX_DELAY);
//		
//		HAL_UART_Receive_DMA(&UART_BLUETOOTH_PORT,uart1_rx_buf,1);
//	}
//}

void Command_Analyze(void){
	if(cpltTag==1){
		if(uart1_rx_buf[0]=='f'){
			Motor_forward();
			HAL_Delay(1000);
			cpltTag=0;
		}else if(uart1_rx_buf[0]=='b'){
			Motor_backward();
			HAL_Delay(1000);
			cpltTag=0;
		}else if(uart1_rx_buf[0]=='l'){
			Motor_turnLeft();
			HAL_Delay(100);
			cpltTag=0;
		}else if(uart1_rx_buf[0]=='r'){
			Motor_turnRight();
			HAL_Delay(100);
			cpltTag=0;
		}else if(uart1_rx_buf[0]=='s'){
			Motor_Brake();
			cpltTag=0;
		}
		
	
	}
	
	if(cpltTag==0)Motor_Brake();
}


/*===========================================================*/

/*printf函数重定向，方便串口解析*/
int fputc(int ch,FILE *f){
	HAL_UART_Transmit(&UART_BLUETOOTH_PORT,(uint8_t*)&ch,1,HAL_MAX_DELAY);
	return ch;
}


//发送八路ADC到串口：
void Message_Send_8ADC(uint16_t* data){
	//串口发送数据：
	for(int i=0;i<8;i++){
		msg_8adc[i] = data[i];
	}
	  
	printf("%d,%d,%d,%d,%d,%d,%d,%d\n",msg_8adc[0],msg_8adc[1],msg_8adc[2],msg_8adc[3],msg_8adc[4],msg_8adc[5],msg_8adc[6],msg_8adc[7]);
	
}

