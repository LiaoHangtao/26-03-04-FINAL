#ifndef __YAW_PID_H
#define __YAW_PID_H

#include "main.h"
#include "BMI088.h" // 依赖BMI088的Yaw角读取函数

/************************ 闭环控制参数配置（可根据小车修改） ************************/
// 1. PID核心参数（调试重点）
#define YAW_KP  4.0f   // 比例系数（0.4~0.8）
#define YAW_KI  1.4f  // 积分系数（0.01~0.05）
#define YAW_KD  0.0f  //分系数（0.02~0.1）

// 2. 小车速度参数（适配电机PWM范围）
#define CAR_BASE_SPEED_L  300    // 基础前进速度（PWM值，0-100/0-255）
#define CAR_BASE_SPEED_R  310    // 基础前进速度（PWM值，0-100/0-255）
#define CAR_MAX_SPEED   1000    // 最大速度（防止过载）
#define CAR_MIN_SPEED   30    // 最小速度（防止停转）



/********************** 变量声明 *********************/

extern float base_yaw;
extern float target_yaw;  // 直线基准Yaw角

extern float current_yaw;



/************************ 函数声明 ************************/
// 初始化Yaw PID（标定直线基准Yaw角）
void YawPid_Init(void);

// PID计算核心函数（输入当前Yaw角，输出左右轮速度）
void YawPid_Calculate(float current_yaw, int16_t *left_speed, int16_t *right_speed);

// 电机速度设置函数（需根据硬件适配）
void Car_Set_Speed(int left_pwm, int right_pwm);

// Yaw角偏差修正（解决360°跨0问题）
float YawPid_CorrectError(float current_yaw, float target_yaw);

void Tracking_FollowLine(void);

void YawPid_Turn_Angle_to(float);

#endif

