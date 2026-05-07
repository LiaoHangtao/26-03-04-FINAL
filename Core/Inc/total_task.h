#ifndef __TOTAL_TASK_H
#define __TOTAL_TASK_H


#include "stdint.h"


/*=====================枚举、结构体类型定义====================*/

//最小动作单元，枚举类型：
typedef enum {
	
    MODE_IDLE = 0,		// 待机
	
	MODE_CORRECT,
	
    MODE_GO_STRAIGHT,   // 走直线
    MODE_TRACKING,      // 循线（含圆弧）
	
	MODE_TRACKING_L_L,  // 两个直角弯的循迹
	
	MODE_CORRECT_YAW,	//循迹完成时纠正YAW角
	
    MODE_TURN_90_LEFT,	// 左转
    MODE_TURN_90_RIGHT,	// 右转
	
    MODE_TURN_ANGLE_1,  // 第一次定角转向（右转）
	MODE_TURN_ANGLE_2,	// 第二次定角转向（左转）
	
	MODE_STOP_AT_A,	// 在A点停止
	MODE_STOP_AT_B	// 在B点停止
} RunMode_TypeDef;


//任务节点结构体类型：
typedef struct{
	RunMode_TypeDef mode;
	uint8_t (*finish_condition)(void);
}FlowStep_TypeDef;


//枚举类型。作为任务编号:
typedef enum{
	TASK_IDLE = 0,
	TASK_TEST,
	TASK_1,
	TASK_2,
	TASK_3,
	TASK_4
}Task_TypeDef;


//10ms中断完成标志枚举：
typedef enum {
	TIM_IDLE = 0,
	TIM_OK = 1
}TIM_10ms_It_TypeDef,TIM_50ms_It_TypeDef;


//全局变量：中断10ms标记：
extern TIM_10ms_It_TypeDef TIMit10ms;
extern TIM_50ms_It_TypeDef TIMit50ms;

//全局变量，声明行驶模式：
//定义一个枚举变量，记录当前行驶模式：
extern RunMode_TypeDef current_mode;
//上一个模式：
extern RunMode_TypeDef last_mode;


/*=======================函数声明=======================*/

uint8_t cond_always_false(void);
uint8_t cond_always_true(void);
uint8_t cond_straight_ok(void);
uint8_t cond_tracking_curve_ok(void);
uint8_t cond_tracking_line_ok(void);
uint8_t Is_Black_any (void);
uint8_t cond_turn_angle_ok(void);
uint8_t cond_yaw_corrected(void);
uint8_t cond_is_all_white(void);



void task_start(Task_TypeDef task);
void mode_run(RunMode_TypeDef mode);
void flow_scheduler(void);


//声光提示，声明：
extern void Alarm_Buzzer_LED_Trigger(int LED);







#endif


