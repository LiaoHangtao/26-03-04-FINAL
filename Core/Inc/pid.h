#ifndef __PID_H
#define __PID_H

#include <stdint.h>

#define		SPEED_FILETER_ALPHA		0.2f


/*======================速度PID======================*/
typedef struct {
    // 设定与反馈
    float target;        // 目标转速
    float feedback;      // 当前转速
    float last_feedback; // 上一帧转速（D 专用）

    // PID 参数
    float Kp;
    float Ki;
    float Kd;

    // 误差与积分
    float err;
    float integral;      // 积分值

    // 输出与限幅
    float out;           // 上一帧输出
    float out_max;       // PWM 最大值(如999)
    float min_pwm;       // 电机死区补偿(启动最低PWM)
    float max_step;      // 输出每帧最大变化量
    float integral_max;  // 积分限幅(防饱和)

    // 不完全微分滤波（三项 D，抗噪）
    float D_filter;
} SpeedPID;

extern SpeedPID left_motor,right_motor;


// 对外接口
void SpeedPID_Init(SpeedPID *pid, float Kp, float Ki, float Kd, 
                   float out_max, float min_pwm);
float SpeedPID_Calc(SpeedPID *pid);

void Motor_Set_SpeedPID(int16_t left_target_speed,int16_t right_target_speed);



/*=====================循迹PID======================*/
/************************* 寻线 PID 宏定义区 *************************/
// 1. 红外循迹参数
#define IR_CHANNEL_NUM        8       // 红外传感器数量（8路）
#define IR_THRESHOLD          3300    // 黑白阈值（ADC值，大于=黑，小于=白）(电机上电时)
#define TRACE_ERR_MAX          80      // 循迹偏差限幅

// 2. 循迹 PID 参数（核心调试！）
#define TRACE_KP    4.0f    // 比例系数
#define TRACE_KI    1.0f   // 积分系数
#define TRACE_KD    0.01f    // 微分系数

// 3. 电机控制参数
#define BASE_SPEED           300    // 循迹基础速度
#define PWM_MAX              1000    // PWM最大值
#define TURN_FACTOR          1.0f    // 转向系数

// 4. PID 限幅
#define TRACE_INTEGRAL_MAX   150     // 积分限幅
#define TRACE_OUTPUT_MAX     2500    // PID输出限幅（转向量）
/*******************************************************************/




// 循迹PID结构体
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float err;        // 当前偏差
    float last_err;   // 上一次偏差
    float integral;   // 积分值
    float output;     // PID输出（转向量）
} TracePID_TypeDef;

// 全局变量
extern TracePID_TypeDef trace_pid;
extern int16_t trace_error;  // 循迹中心偏差


void Trace_PID_Init(float Kp,float Ki,float Kd);
int16_t Get_Trace_Error(uint16_t ir_adc[IR_CHANNEL_NUM]);
float Trace_PID_Calc(float target, float now);
void Trace_Control_Loop(uint16_t ir_adc[IR_CHANNEL_NUM]);





/*=====================距离（位置）PID======================*/



/*=====================角度PID======================*/







#endif

