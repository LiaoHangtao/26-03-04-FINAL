#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H


//串口引脚定义：
/*
*uart1	PA9：TX		PA10：RX
*		PB6:TX		PB7:RX	<--
*uart2	PA2：TX		PA3：RX
*uart3	PB10：TX		PB11：RX
*/
#define UART_BLUETOOTH_PORT huart1

#include <stdint.h>


void Bluetooth_Init(void);
void Command_Analyze(void);

void Message_Send_8ADC(uint16_t* data);


#endif



