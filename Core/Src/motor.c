/*
此文件负责：电机驱动与控制
*/



#include "motor.h"
#include <stdio.h>


extern enum TIM_10ms_It_TypeDef TIMit10ms;




/*==========注意：以下函数如果没和PID结合，则全部默认都是开环控制！！========*/

/*=====================电机相关函数=======================*/
//初始化：重点！STBY 必须拉高！PWM 必须启动！
void Motor_Init(void)
{
    // 使能 TB6612
    HAL_GPIO_WritePin(TB6612_STBY_PORT, TB6612_STBY_PIN, GPIO_PIN_SET); //STBY = 1

    HAL_TIM_PWM_Start(&LEFT_PWM_HANDLE, LEFT_PWM_CHANNEL);		//使能左电机PWM
    HAL_TIM_PWM_Start(&RIGHT_PWM_HANDLE,RIGHT_PWM_CHANNEL);	//使能右电机PWM

    Motor_Set_Left(0);
    Motor_Set_Right(0);
}


// 左电机设置速度（PWM值）：
void Motor_Set_Left(int16_t speed)
{
    if (speed > 0)
    {
		if(speed>(PWM_COUNTER_PERIOD+1))speed=PWM_COUNTER_PERIOD+1;
		
        HAL_GPIO_WritePin(LEFT_IN1_PORT, LEFT_IN1_PIN, GPIO_PIN_RESET);			/*in1=0*/
        HAL_GPIO_WritePin(LEFT_IN2_PORT, LEFT_IN2_PIN, GPIO_PIN_SET);  			/*in2=1*/
        __HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE, LEFT_PWM_CHANNEL, speed);   	/*正转*/
    }                                                                         
    else if (speed < 0)                                                      
    {                                                                         
		if(speed<-(PWM_COUNTER_PERIOD+1))speed=-(PWM_COUNTER_PERIOD+1);        
		                                                                    
        HAL_GPIO_WritePin(LEFT_IN1_PORT, LEFT_IN1_PIN, GPIO_PIN_SET);  			/*in1=1*/
        HAL_GPIO_WritePin(LEFT_IN2_PORT, LEFT_IN2_PIN, GPIO_PIN_RESET);			/*in2=0*/
        __HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE, LEFT_PWM_CHANNEL, -speed);  	/*反转*/
    }                                                                         
    else                                                                      
    {                                                                         
        HAL_GPIO_WritePin(LEFT_IN1_PORT, LEFT_IN1_PIN, GPIO_PIN_RESET);			/*in1=0*/
        HAL_GPIO_WritePin(LEFT_IN2_PORT, LEFT_IN2_PIN, GPIO_PIN_RESET);			/*in2=0*/
        __HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE, LEFT_PWM_CHANNEL, 0);       	/*pwm=0,制动*/
    }
}

// 右电机设置速度：
void Motor_Set_Right(int16_t speed)
{
    if (speed > 0)
    {
		//限速：
		if(speed>(PWM_COUNTER_PERIOD+1)) speed=PWM_COUNTER_PERIOD+1;
			
		HAL_GPIO_WritePin(RIGHT_IN1_PORT,RIGHT_IN1_PIN,GPIO_PIN_RESET);			/*in1=0*/
		HAL_GPIO_WritePin(RIGHT_IN2_PORT,RIGHT_IN2_PIN,GPIO_PIN_SET);			/*in2=1*/
		__HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE, RIGHT_PWM_CHANNEL, speed);		/*正转*/
    }
    else if (speed < 0)
    {
		if(speed<-(PWM_COUNTER_PERIOD+1)) speed=-(PWM_COUNTER_PERIOD+1);
		
        HAL_GPIO_WritePin(RIGHT_IN1_PORT, RIGHT_IN1_PIN, GPIO_PIN_SET);			/*in1=1*/
        HAL_GPIO_WritePin(RIGHT_IN2_PORT, RIGHT_IN2_PIN, GPIO_PIN_RESET);		/*in2=0*/
        __HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE, RIGHT_PWM_CHANNEL,-speed);		/*反转*/
    }
    else //speed=0
    {
        HAL_GPIO_WritePin(RIGHT_IN1_PORT, RIGHT_IN1_PIN, GPIO_PIN_RESET);		/*in1=0*/
        HAL_GPIO_WritePin(RIGHT_IN2_PORT, RIGHT_IN2_PIN, GPIO_PIN_RESET);		/*in2=0*/
        __HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE, RIGHT_PWM_CHANNEL, 0);			/*pwm=0,制动*/
    }
}



////直线行进（开环）：
//void Motor_Line(int16_t speed){
//	Motor_Set_Left(speed);
//	Motor_Set_Right(speed);
//}


//左右轮差速运动（转弯/直行）：
//左轮，右轮
void Motor_Set(int16_t left_speed,int16_t right_speed){
	Motor_Set_Left(left_speed);
	Motor_Set_Right(right_speed);
}


////指定角速度转弯：
//void Motor_turn_byRad(){
//	
//}


//刹车：
void Motor_Brake(void){
	Motor_Set_Left(0);
	__HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE,LEFT_PWM_CHANNEL,0);
	
	Motor_Set_Right(0);
	__HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE,RIGHT_PWM_CHANNEL,0);
	
}



/*=====================编码器相关函数=======================*/
//编码器初始化
void Encoder_Init(void){
	HAL_TIM_Encoder_Start(&LEFT_ENCODER_TIM_PORT,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&RIGHT_ENCODER_TIM_PORT,TIM_CHANNEL_ALL);
}


// 3次滑动平均滤波
float rpm_filter(float new_rpm)
{
	static float rpm_buf[3] = {0};
	static uint8_t buf_idx = 0;
	
    rpm_buf[buf_idx++] = new_rpm;
    if(buf_idx >= 3) buf_idx = 0;
    return (rpm_buf[0] + rpm_buf[1] + rpm_buf[2]) / 3.0f;
}


/*获取左电机的RPM（每分钟转速）*//*俯视车体，车头朝向前*/
float Motor_getRPM_left(){
	 
	static uint16_t last_cnt = 0;
	static uint16_t current_cnt = 0;
	int16_t d_count = 0;
	
	
	current_cnt = __HAL_TIM_GET_COUNTER(&LEFT_ENCODER_TIM_PORT);
	d_count = (int16_t)(current_cnt - last_cnt);
	last_cnt = current_cnt;
	
	
	
	/*由编码器脉冲数，换算，除以采样周期，计算RPM（每分钟转速）*/
	float left_RPM = ( d_count * 60.0f ) / (float)( 4.0f * ENCODER_PPR * (SAMPLING_PERIOD/1000.0f) * REDUCTION_RATIO );
		
	//return -rpm_filter(left_RPM);
	return left_RPM;
}

/*获取右电机的RPM（每分钟转速）*/
float Motor_getRPM_right(){
//	static uint32_t last_time;
//	uint32_t time_temp;
//	
//	if(( time_temp = HAL_GetTick() ) - last_time >= SAMPLING_PERIOD){
//		last_time = time_temp;
//		
//		int16_t right_count = __HAL_TIM_GET_COUNTER(&RIGHT_ENCODER_TIM_PORT);
//		__HAL_TIM_SET_COUNTER(&RIGHT_ENCODER_TIM_PORT, 0);
//		
//		float right_RPM = (float)( right_count * 60 ) / ( 4 * ENCODER_PPR * (SAMPLING_PERIOD/1000.0) * REDUCTION_RATIO );
//		return right_RPM;
//	}	
	
	
	
	static uint16_t last_cnt = 0;
	static uint16_t current_cnt = 0;
	int16_t d_count = 0;
	
	
	current_cnt = __HAL_TIM_GET_COUNTER(&RIGHT_ENCODER_TIM_PORT);
	d_count = (int16_t)(current_cnt - last_cnt);
	last_cnt = current_cnt;
	
	
	
	/*由编码器脉冲数，换算，除以采样周期，计算RPM（每分钟转速）*/
	float right_RPM = ( d_count * 60.0f ) / (float)( 4.0f * ENCODER_PPR * (SAMPLING_PERIOD/1000.0f) * REDUCTION_RATIO );
		
	//return rpm_filter(right_RPM);
	return right_RPM;
}


////获取编码器计数，放在循环里一直调用：
//uint16_t last_encoder = 0;
//uint32_t total_pulse = 0;
//float total_dist = 0.0f;

void Encoder_getCounter(){
	static uint16_t counter_left = 0;
	static uint16_t counter_right = 0;
	
	counter_left = __HAL_TIM_GET_COUNTER(&LEFT_ENCODER_TIM_PORT);
	counter_right = __HAL_TIM_GET_COUNTER(&RIGHT_ENCODER_TIM_PORT);
	
	//printf("%d,%d\n",counter_left,counter_right);
	
}




static float distance = 0.0;
//开始记录小车累计行驶的路程：
float Motor_getDistance(){
	//distance += velocity * dt;
	//static ds;
	
	//微分：ds = v * dt;
	
	
	
	return distance;
}





/*====================电机相关函数（旧版本）-简单设置电机转速，简单转弯函数========================*/

//规定：轮胎朝前转为正转
//左转：
void Motor_turnLeft(void){
	//右轮正转
	HAL_GPIO_WritePin(RIGHT_IN1_PORT,RIGHT_IN1_PIN,GPIO_PIN_RESET);		//in1=0
	HAL_GPIO_WritePin(RIGHT_IN2_PORT,RIGHT_IN2_PIN, GPIO_PIN_SET);  		//in2=1  
	__HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE,RIGHT_PWM_CHANNEL,500); 		//正转
	                                                             
	//左轮反转                                                    
	HAL_GPIO_WritePin(LEFT_IN1_PORT,LEFT_IN1_PIN,GPIO_PIN_SET);     		//in1=1
	HAL_GPIO_WritePin(LEFT_IN2_PORT,LEFT_IN2_PIN, GPIO_PIN_RESET);  		//in2=0 
	__HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE,LEFT_PWM_CHANNEL,500);   		//反转
																		
}                                                                
                                                                 
                                                                 
//右转：                                                        
void Motor_turnRight(void){                                        	
	//右轮反转                                                    	
	HAL_GPIO_WritePin(RIGHT_IN1_PORT,RIGHT_IN1_PIN,GPIO_PIN_SET);
	HAL_GPIO_WritePin(RIGHT_IN2_PORT,RIGHT_IN2_PIN, GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE,RIGHT_PWM_CHANNEL,500);
	
	//左轮正转
	HAL_GPIO_WritePin(LEFT_IN1_PORT,LEFT_IN1_PIN,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(LEFT_IN2_PORT,LEFT_IN2_PIN, GPIO_PIN_SET);
	__HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE,LEFT_PWM_CHANNEL,500);
	
}


//前进：
void Motor_forward(void){
	//右轮正转
	HAL_GPIO_WritePin(RIGHT_IN1_PORT,RIGHT_IN1_PIN,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(RIGHT_IN2_PORT,RIGHT_IN2_PIN, GPIO_PIN_SET);
	__HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE,RIGHT_PWM_CHANNEL,500);
	
	//左轮正转
	HAL_GPIO_WritePin(LEFT_IN1_PORT,LEFT_IN1_PIN,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(LEFT_IN2_PORT,LEFT_IN2_PIN, GPIO_PIN_SET);
	__HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE,LEFT_PWM_CHANNEL,500);
	
}


//后退：
void Motor_backward(void){
	//右轮反转
	HAL_GPIO_WritePin(RIGHT_IN1_PORT,RIGHT_IN1_PIN,GPIO_PIN_SET);
	HAL_GPIO_WritePin(RIGHT_IN2_PORT,RIGHT_IN2_PIN, GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&RIGHT_PWM_HANDLE,RIGHT_PWM_CHANNEL,500);
	
	//左轮反转
	HAL_GPIO_WritePin(LEFT_IN1_PORT,LEFT_IN1_PIN,GPIO_PIN_SET);
	HAL_GPIO_WritePin(LEFT_IN2_PORT,LEFT_IN2_PIN, GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&LEFT_PWM_HANDLE,LEFT_PWM_CHANNEL,500);
	
}






