/*
此文件用于实现声光提示功能：
每到一处顶点，应当有明确的声、光提示

关键难点：在循环中做到“只响起/亮起一次”
*/


#include "alarm.h"
#include "main.h"
#include "tracking.h"
#include "total_task.h"


// 状态枚举
typedef enum {
    IDLE,
    ON_1S,
    OFF_1S,
	EXECUTED
} Alarm_StateTypeDef;

static Alarm_StateTypeDef 	Alarm_State = IDLE; //关键记忆变量
static uint32_t      		start_tick = 0;




// 关键：触发标志（调用一次 = 置1，执行完自动清0）
static uint8_t	trigger	= 0;



// 外部调用这个 = 触发一次
void Alarm_Buzzer_LED_Trigger(int LED)
{

	// 只有空闲时才能被触发（避免一亮一灭的过程被打断）
	if(Alarm_State == IDLE){
		if(LED == 1){
			trigger = 1;
		}else if(LED ==2){
			trigger = 2;
		}else trigger =0;
	}else trigger =0 ;
	
//	if(LED == 1){
//		trigger = 1;
//	}else{
//		trigger = 2;
//	}
	
}

// 主循环里一直调用这个，不阻塞
void Alarm_Buzzer_LED_Task(void)
{
    uint32_t now = HAL_GetTick();
	
	
//	//
//	if(current_mode != last_mode){
//		if(current_mode == MODE_GO_STRAIGHT){
//			trigger = 1;
//		}else if(current_mode == MODE_TRACKING){
//			trigger = 2;
//		}else trigger = 1;
//		
//		last_mode = current_mode;
//	}

    switch(Alarm_State)
    {
	case IDLE:
		// 只有被触发，才开始跑流程
		if(trigger == 1)
		{
			// 亮响
			HAL_GPIO_WritePin(ALARM_LED1_PORT, ALARM_LED1_PIN, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(ALARM_BUZZER_PORT, ALARM_BUZZER_PIN, GPIO_PIN_RESET);

			start_tick = now;
			Alarm_State = ON_1S;
			trigger = 0; // 执行后立刻清标志 ?
		}
		if(trigger == 2)
		{
			// 亮响
			HAL_GPIO_WritePin(ALARM_LED2_PORT, ALARM_LED2_PIN, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(ALARM_BUZZER_PORT, ALARM_BUZZER_PIN, GPIO_PIN_RESET);

			start_tick = now;
			Alarm_State = ON_1S;
			trigger = 0; // 执行后立刻清标志 ?
		}
		
		break;

	case ON_1S:
		if(now - start_tick >= 1000)
		{
			// 熄灭停止
			HAL_GPIO_WritePin(ALARM_LED1_PORT, ALARM_LED1_PIN, GPIO_PIN_SET);
			HAL_GPIO_WritePin(ALARM_LED2_PORT, ALARM_LED2_PIN, GPIO_PIN_SET);
			
			HAL_GPIO_WritePin(ALARM_BUZZER_PORT, ALARM_BUZZER_PIN, GPIO_PIN_SET);

			start_tick = now;
			Alarm_State = OFF_1S;
			trigger = 0; // 执行后立刻清标志 ?
		}
		break;

	case OFF_1S:
		if(now - start_tick >= 1000)
		{
			trigger = 0;
			Alarm_State = IDLE; // 回到空闲，等下次调用
			
		}
		break;
		
//	case EXECUTED:
//		
//		if(trigger == 0) count++Alarm_State = IDLE;
//		break;
//    }
		
		default:break;
	}
}






