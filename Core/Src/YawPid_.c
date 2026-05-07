/*
*yaw角闭环使用方法：
*	1.上电时，自动执行yaw角归零。以当前朝向定位0°
*	2.需要时，读取当前yaw角，作为PID的输入量
*	3.输出量输出到电机
*	4.10ms定时读取
*/




#include "YawPid.h"
#include "motor.h" // 电机头文件（根据硬件修改）

/************************ 全局变量（仅本文件可见） ************************/
static float target_yaw = 0.0f;  // 直线基准Yaw角
static float integral = 0.0f;    // PID积分项
static float last_error = 0.0f;  // PID上次偏差
static uint32_t last_pid_time = 0; // PID时间戳

/************************ PID核心算法实现 ************************/
static float PID_Calculate(float error, float dt)
{
    // 1. 比例项
    float p_out = YAW_KP * error;
    
    // 2. 积分项（限幅防止饱和）
    integral += YAW_KI * error * dt;
    integral = (integral > 5.0f) ? 5.0f : integral;
    integral = (integral < -5.0f) ? -5.0f : integral;
    float i_out = integral;
    
    // 3. 微分项
    float derivative = (error - last_error) / dt;
    float d_out = YAW_KD * derivative;
    last_error = error;
    
    // PID总输出
    return p_out + i_out + d_out;
}

/************************ 对外接口实现 ************************/
// 初始化Yaw PID：标定直线基准Yaw角（小车需摆正）
void YawPid_Init(void)
{
    // 读取初始Yaw角作为全程的坐标基准（0°角）
    target_yaw = BMI088_Get_Yaw(); 
	
	//考虑加入一个消抖？
	
	// 这里需要再区分一下：
	//读取到的初始yaw角不应当作为全程的“目标yaw角”，而只是一个0°“基准角”而已！
	//具体的目标yaw角应当在过程中依据任务要求确定。
	//比如：目标yaw角取180°、arctan（80/100）
	
	
    // 初始化PID变量
    integral = 0.0f;
    last_error = 0.0f;
    last_pid_time = HAL_GetTick();
}

// Yaw角偏差修正（解决360°跨0问题）
float YawPid_CorrectError(float current_yaw, float target_yaw)
{
    float error = current_yaw - target_yaw;
    // 跨0°修正：偏差超过180°则取反
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    return error;
}

// PID计算：输入当前Yaw角，输出左右轮速度（通过指针返回）
void YawPid_Calculate(float current_yaw, int16_t *left_speed, int16_t *right_speed)
{
    // 1. 计算时间间隔dt（秒）
    uint32_t now = HAL_GetTick();
    float dt = (now - last_pid_time) / 1000.0f;
    last_pid_time = now;
    if (dt < 0.005f) dt = 0.005f; // 防止dt过小
    
    // 2. 计算修正后的Yaw偏差。目标yaw角在这里的变量确定
    float error = YawPid_CorrectError(current_yaw, target_yaw);
    
    // 3. PID计算速度修正量
    float pid_output = PID_Calculate(error, dt);
    
    // 4. 计算左右轮速度
    *left_speed = CAR_BASE_SPEED + pid_output;
    *right_speed = CAR_BASE_SPEED - pid_output;
    
    // 5. 速度限幅
    *left_speed = (*left_speed > CAR_MAX_SPEED) ? CAR_MAX_SPEED : *left_speed;
    *left_speed = (*left_speed < CAR_MIN_SPEED) ? CAR_MIN_SPEED : *left_speed;
    *right_speed = (*right_speed > CAR_MAX_SPEED) ? CAR_MAX_SPEED : *right_speed;
    *right_speed = (*right_speed < CAR_MIN_SPEED) ? CAR_MIN_SPEED : *right_speed;
}


//放在主任务中。每10ms执行一次：
void Tracking_FollowLine(void){
  // 4.1 读取当前Yaw角
	float current_yaw = BMI088_Get_Yaw();
	  int16_t left_speed,right_speed;
	
	// 4.2 PID计算左右轮速度
	YawPid_Calculate(current_yaw, &left_speed, &right_speed);
	
	// 4.3 执行速度控制（闭环核心）
	Motor_Set(left_speed, right_speed);
}


void YawPid_Turn_Angle(float angle){
	
	
}





//////////////////////////////////
//    // 闭环控制主循环示例
//    int left_speed, right_speed;
//    while (1)
//    {
//        // 4.1 读取当前Yaw角
//        float current_yaw = BMI088_Get_Yaw();
//        
//        // 4.2 PID计算左右轮速度
//        YawPid_Calculate(current_yaw, &left_speed, &right_speed);
//        
//        // 4.3 执行速度控制（闭环核心）
//        Car_Set_Speed(left_speed, right_speed);
//        
//        // 4.4 匹配10ms调用频率
//        HAL_Delay(10);
//    }




