/*
此文件负责：总流程控制，任务与模式的选择和切换功能
*/


#include "total_task.h"

#include "motor.h"
#include "YawPid.h"
#include "tracking.h"
#include <math.h>

//防抖，条件判断次数：
#define		LOST_CNT	5
#define 	RAD2DEG		57.295779513

static int tag=0;

/*=============================任务状态变量全局定义===============================*/

Task_TypeDef current_task = TASK_IDLE;			//当前总任务
FlowStep_TypeDef* current_flow = 0;			//当前遵循的步骤流程表.指针，指向步骤数组
uint8_t step_idx = 0;						//当前为第几步
RunMode_TypeDef current_mode = MODE_IDLE;	//当前动作


//上一个模式：
RunMode_TypeDef last_mode = MODE_IDLE;

//全局变量，声明行驶模式：
//定义一个枚举变量，记录当前行驶模式：

TIM_10ms_It_TypeDef TIMit10ms = TIM_IDLE;
TIM_50ms_It_TypeDef TIMit50ms = TIM_IDLE;

/*========================================================*/



uint8_t (*finish_condition)(void);




//思想：用一个结构体数组来存储步骤状态
//任务一：A->B

FlowStep_TypeDef Task_IDLE[]={
	{MODE_IDLE,cond_always_true}
	
};


FlowStep_TypeDef Task_TEST[]={
		{MODE_TRACKING,cond_is_all_white},
		{MODE_TURN_90_RIGHT,cond_turn_angle_ok},
		{MODE_TRACKING,cond_is_all_white},
		
		{MODE_STOP_AT_A,cond_always_true}	//停止
};




FlowStep_TypeDef Task_1[]={
	{MODE_GO_STRAIGHT,Is_Black_any},	//直线行驶
	{MODE_STOP_AT_B,cond_always_true} //停止
};

////任务二：完整一圈
//FlowStep_TypeDef Task_2[]={
//	{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},	//直线行驶
//	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
//	{MODE_CORRECT_YAW,/*cond_yaw_corrected*/Is_Black_any}, //车头YAW角纠偏
//	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},	//直线行驶
//	{MODE_TRACKING,/*cond_tracking_line_ok*/cond_is_all_white}, //直线循迹 //此处的终止条件应该设置为全白（冲出之后）吗？
//	
//	
//	//是否要把转直角弯单独拆分开？需要.
//	{MODE_TURN_90_RIGHT,cond_turn_angle_ok},
//	{MODE_TRACKING,/*cond_tracking_line_ok*/cond_is_all_white}, //直线循迹
//	{MODE_TURN_90_RIGHT,cond_turn_angle_ok},
//	{MODE_TRACKING,/*cond_tracking_line_ok*/cond_is_all_white}, //直线循迹
//		
//	{MODE_STOP_AT_A,cond_always_true}	//停止
//};



//任务二：完整一圈(直角弯不分离)
FlowStep_TypeDef Task_2[]={
	//MODE_CORRECT,cond_always_true},
	{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},	//直线行驶
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_CORRECT_YAW,/*cond_yaw_corrected*/Is_Black_any}, //车头YAW角纠偏
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},	//直线行驶
	
	
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	//{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
//	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
//	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹


	//{MODE_TRACKING_L_L,/*cond_tracking_line_ok*/}, //直线循迹 //此处的终止条件应该设置为全白（冲出之后）吗？
	
	
	
		
	{MODE_STOP_AT_A,cond_always_true}	//停止
};




//任务三：交叉一圈
FlowStep_TypeDef Task_3[]={
	//似乎不再需要单独的“直线循迹”了

	{MODE_TURN_ANGLE_1,/*cond_turn_angle_ok*/Is_Black_any},	//车头右转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_CORRECT_YAW,/*cond_yaw_corrected*/cond_always_true}, //车头YAW角纠偏
	
	{MODE_TURN_ANGLE_2,/*cond_turn_angle_ok*/Is_Black_any},	//车头左转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	
	
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	
	{MODE_STOP_AT_A,cond_always_true} //停止
};

//任务四：限时绕圈
FlowStep_TypeDef Task_4[]={
	//似乎不再需要单独的“直线循迹”了

	{MODE_TURN_ANGLE_1,/*cond_turn_angle_ok*/Is_Black_any},	//车头右转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_CORRECT_YAW,/*cond_yaw_corrected*/cond_always_true}, //车头YAW角纠偏
	
	{MODE_TURN_ANGLE_2,/*cond_turn_angle_ok*/Is_Black_any},	//车头左转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	
	
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	
	{MODE_STOP_AT_A,cond_always_true}, //停止
	
	
	
	
	
	
	//似乎不再需要单独的“直线循迹”了

	{MODE_TURN_ANGLE_1,/*cond_turn_angle_ok*/Is_Black_any},	//车头右转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_CORRECT_YAW,/*cond_yaw_corrected*/cond_always_true}, //车头YAW角纠偏
	
	{MODE_TURN_ANGLE_2,/*cond_turn_angle_ok*/Is_Black_any},	//车头左转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	
	
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	
	{MODE_STOP_AT_A,cond_always_true}, //停止
	
	
	
	
	
	//似乎不再需要单独的“直线循迹”了

	{MODE_TURN_ANGLE_1,/*cond_turn_angle_ok*/Is_Black_any},	//车头右转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_CORRECT_YAW,/*cond_yaw_corrected*/cond_always_true}, //车头YAW角纠偏
	
	{MODE_TURN_ANGLE_2,/*cond_turn_angle_ok*/Is_Black_any},	//车头左转一个角度
	//{MODE_GO_STRAIGHT,/*cond_straight_ok*/Is_Black_any},//直线行驶
	
	
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	{MODE_TRACKING,cond_is_all_white}, //圆弧循迹
	
	{MODE_STOP_AT_A,cond_always_true} //停止
	
};





/*=========================条件判断函数=============================*/

uint8_t cond_always_false(void){
	return 0;
}


uint8_t cond_always_true(void){
	return 1;
}

//抓任意一根黑线：
uint8_t Is_Black_any (void){
	int cnt = 0;
	for(int i=0 ; i<8 ; i++)
	{
		if(bin[i] == 1) cnt++;
	}
	if(cnt>=2){
		cnt = 0;
		return 1;
	}else return 0;

}

uint8_t cond_turn_2_OK(void){
	
}


//中心黑线：
uint8_t cond_straight_ok(void){
	//防抖计数值：
	static uint8_t lost_cnt = 0;
	//获取八路循迹状态码：
	uint8_t code = Tracking_getStateCode(bin);
	
	//	0001 1000,		0011 1100, 		0011 1000,		0001 1100	
	if(code == 0x18 || code == 0x3c || code == 0x38 || code == 0x1c ){
		lost_cnt ++;
		if(lost_cnt >= LOST_CNT) return 1;
		else return 0;
	}else return 0;
}


uint8_t cond_is_all_white(void){
	//防抖计数值：
	static uint8_t lost_cnt = 0;
	//获取八路循迹状态码：
	uint8_t code = Tracking_getStateCode(bin);
	
	//0000 0000，全空表示驶出黑线范围：
	if(code == 0x00){
		lost_cnt ++;
		if(lost_cnt >= LOST_CNT) return 1;
		else return 0;
		
	}else return 0;
	
}


uint8_t cond_tracking_curve_ok(void){
	if(cond_is_all_white() == 1 && fabs((fabs(current_yaw) - 180.0)) <= 1.0f )
	{
		return 1;
	}else return 0;
	
	
	
}
	

uint8_t cond_yaw_corrected(void){
	
	return 1;
}


uint8_t cond_tracking_line_ok(void){
	return 1;
}


uint8_t cond_turn_angle_ok(void){

	
	if(fabs( current_yaw - target_yaw ) <= 1.0f){
		int count;
		count++;
		if(count >= LOST_CNT) return 1; 
	}else if(Is_Black_any() == 1){
		return 1;
	}else return 0;

	
}









// 封装判断函数，代码更整洁

// 判断是否全黑（路口）:
uint8_t Is_Track_AllBlack(uint16_t* data)  
{
  // 读取8路红外值（1=黑，0=白）
    for(int i=0; i<8; i++)
    {
        if(data[i] == 0) return 0; // 有一个白，不是路口
    }
    return 1; // 全黑，是路口
}

// 判断是否全白（丢线）:
uint8_t Is_Track_AllWhite(uint16_t* data) 
{
	if(data[0]&&data[1]&&data[2]&&data[3]&&data[4]&&data[5]&&data[6]&&data[7] == 1){
		return 1;
	}else{
		for(int i=0; i<8; i++)
		{
			if(data[i] == 1) return 0; // 有一个黑，没丢线
		}
		return 1; // 全白，丢线
	}
}

//判断是否走到指定距离处：
uint8_t Is_Straight_Reach_Dist(target_dist){
	if(Motor_getDistance() >= 100){
		return 1;
	}else{
		return 0;
	}
}




/*=============================主要功能函数================================*/
//任务选择。考虑搭配按键中断/蓝牙串口使用。
//放在循环外。初始调用一次。
void task_start(Task_TypeDef task)
{
	//current_task为全局变量
    current_task = task;
    step_idx = 0;

    switch(task) {
		//current_flow为全局变量
			case TASK_TEST: current_flow = Task_TEST; break;
		
        case TASK_1: current_flow = Task_1; break;
        case TASK_2: current_flow = Task_2; break;
        case TASK_3: current_flow = Task_3; break;
				case TASK_4: current_flow = Task_4; break;
        default:
						current_flow = Task_IDLE;
            current_task = TASK_IDLE;
				break;
      //return;
    }

    if(current_flow != Task_IDLE) {
		//current_mode为全局变量
        current_mode = current_flow[step_idx].mode;
    }
}



//流程管理，负责判断动作是否完成，并按照流程表切换到下一个动作
//放在主循环中，10ms调用一次：
void flow_scheduler(void)
{
	
	
	
	if(TIMit10ms == TIM_OK){
		
		/*================= 读取相关数据 ===============*/
		current_yaw = BMI088_Get_Yaw();
		//printf("%f\n",current_yaw);
		
//		if(TIMit50ms == TIM_OK){
//			static float left_RPM;
//			static float right_RPM;
//			left_RPM = Motor_getRPM_left();
//			right_RPM = Motor_getRPM_right();
//			
//			//printf("vl,vr: %.2f,%.2f\n",left_RPM,right_RPM);
//		}
		
		/*============ 任务状态判断与执行 ==============*/
//		if(current_task == TASK_IDLE || current_flow == 0){
//			//TIMit10ms = TIM_IDLE;
//			
//			//重新回到任务1.
//			//current_task = TASK_1;
//			//return;
//		}

		// 运行当前模式
		mode_run(current_mode);

		// 判断是否切换下一步
		//1.动作结束 2.间隔至少0.5s
		if(current_task != TASK_IDLE){
			if(current_flow[step_idx].finish_condition() != 0 && TIMit50ms == TIM_OK) {
				step_idx++;
				current_mode = current_flow[step_idx].mode;
				
				//切换动作时，发出声光提示：
				Alarm_Buzzer_LED_Trigger(1);
				//Alarm_Buzzer_LED_Trigger(0);
			}
		}else{
			return;
		}
	

	
	TIMit10ms = TIM_IDLE;
	TIMit50ms = TIM_IDLE;
	}
}


//只负责执行当前动作。把执行函数都放在这里：
//此处为间隔10ms循环运行：
void mode_run(RunMode_TypeDef mode)
{
    switch(mode) {
        case MODE_IDLE:
			Motor_Brake();
            break;
		
				case  MODE_CORRECT:
					BMI088_Init();
		BMI088_Calibrate_Gyro(); //矫正零漂
		YawPid_Init(); 
				break;
				
		case MODE_GO_STRAIGHT:
			
			//YawPid_Init();
			target_yaw = base_yaw;
			Tracking_FollowLine();
			break;
		
        case MODE_TRACKING:
            Trace_Control_Loop(smooth);
            break;
		
				
//				case MODE_TRACKING_L_L:
//						Trace_Control_Loop(smooth);
//					if(cond_is_all_white() == 1){
//							
//					}
//				
//					break;
				
//       
//        
//        
//		
//        
//        
//        
//		
//		case MODE_TURN_ASSIGN:
//			//
//			break;
		
		
		case MODE_CORRECT_YAW:
			 target_yaw = 180;
			Tracking_FollowLine();
			break;
		
		case MODE_TURN_ANGLE_1:
			//YawPid_Turn_Angle(atan(80.0/100.0));
			target_yaw = - (atan(0.5) + atan(80.0/100.0) ) * RAD2DEG; // 仅仅改变目标角度，仍会与终点存在偏差
			Tracking_FollowLine();
			break;
		
		case MODE_TURN_ANGLE_2:
			//YawPid_Turn_Angle(atan(80.0/100.0));
			target_yaw = -180.0 + atan(80.0/100.0) * RAD2DEG;
			Tracking_FollowLine();
			break;
		
		
		case MODE_TURN_90_RIGHT:
		    //YawPid_Turn_Angle_to(90.0);
		target_yaw = 0.0;
		Tracking_FollowLine();
		
		    break;
		
		case MODE_TURN_90_LEFT:
		    YawPid_Turn_Angle_to(90.0);
		    break;
		
		
		
		
		
		case MODE_STOP_AT_A:
        case MODE_STOP_AT_B:
            Motor_Brake();
				current_task = TASK_IDLE;
				current_flow = Task_IDLE;
				current_mode = MODE_IDLE;
				step_idx = 0;
				
//			BMI088_Init();
//		BMI088_Calibrate_Gyro(); //矫正零漂
//		YawPid_Init();
				
				tag=1;
			break;
		
        default:
            break;
    }
}










//主函数调用示例：
//while(1)
//{
//    // 按键启动任务
//    if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) {

//        task_start(TASK_1); //选择当前任务模式

//        HAL_Delay(200);
//    }

//    // 跑流程
//    flow_scheduler();
//}



