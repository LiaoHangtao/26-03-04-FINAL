/*
此文件负责：循迹PID
*/



#include "pid.h"
#include "motor.h"
#include "math.h"


// 速度PID计算函数
//每次调用只计算一次。需要循环调用
//版本1
//float SpeedPID_Calc(SpeedPID *pid)
//{
//    float new_out;

//    pid->err = pid->target - pid->feedback;

//    // 位置式 PID（速度环最稳）
//    float P = pid->Kp * pid->err;
//    float I = pid->Ki * pid->integral;
//    float D = pid->Kd * (pid->err - pid->last_err);

//    new_out = P + I + D;

//    // 1. 输出变化限制（治跳变神器）
//    if (new_out > pid->out + pid->max_step)
//        new_out = pid->out + pid->max_step;
//    if (new_out < pid->out - pid->max_step)
//        new_out = pid->out - pid->max_step;

//    // 2. 总输出限幅
//    if (new_out > pid->out_max) new_out = pid->out_max;
//    if (new_out < 0) new_out = 0;

//    // 3. 积分限幅 + 抗饱和
//    if (new_out > 0 && new_out < pid->out_max)
//        pid->integral += pid->err;

//    if (pid->integral > 200)  pid->integral = 200;
//    if (pid->integral < -200) pid->integral = -200;

//    pid->last_err = pid->err;
//    pid->out = new_out;

//    return new_out;
//}

//版本2
//float SpeedPID_Calc(SpeedPID *pid)
//{
//    float new_out;
//    pid->err = pid->target - pid->feedback;

//    // =================== 1. 比例项 ===================
//    float P = pid->Kp * pid->err;

//    // =================== 2. 积分分离 ===================
//    // 误差大 → 关闭积分，防止冲
//    // 误差小 → 开启积分，消静差
//    float I = 0.0f;
//    if(fabs(pid->err) < pid->sep_th)
//    {
//        I = pid->Ki * pid->integral;
//    }

//    // 临时计算输出
//    new_out = P + I;

//    // =================== 3. 输出斜率限制 ===================(?)
//    // 不让 PWM 突变，从物理上让电机平滑
//    if(new_out > pid->out + pid->max_step)
//        new_out = pid->out + pid->max_step;
//    if(new_out < pid->out - pid->max_step)
//        new_out = pid->out - pid->max_step;

//    // =================== 4. 总输出限幅 ===================
//    if(new_out > pid->out_max) new_out = pid->out_max;
//    if(new_out < 0) new_out = 0;

//    // =================== 5. 抗积分饱和（遇限削弱积分） ===================
//    // 只有输出没顶到边界时，才允许积分累加
//    // 从根源杜绝：积分爆了 → 超调 → 震荡
//    if(new_out > 0 && new_out < pid->out_max)
//    {
//        pid->integral += pid->err;
//    }

//    // 保存历史
//    pid->last_err = pid->err;
//    pid->out = new_out;

//    return new_out;
//}

//版本3
//float SpeedPID_Calc(SpeedPID *pid)
//{
//    float new_out;

//    pid->err = pid->target - pid->feedback;

//    // 1. 普通 PI（不动态改P，最抗噪）
//    float P = pid->Kp * pid->err;
//    float I = pid->Ki * pid->integral;

//    new_out = P + I;

//    // 2. 固定步长限制（平滑，不抖）
//    if(new_out > pid->out + pid->max_step)
//        new_out = pid->out + pid->max_step;
//    if(new_out < pid->out - pid->max_step)
//        new_out = pid->out - pid->max_step;

//    // 3. 输出限幅
//    if(new_out > pid->out_max) new_out = pid->out_max;
//    if(new_out < 0) new_out = 0;

//    // 4. 抗积分饱和 + 积分限幅
//    if(new_out > 0 && new_out < pid->out_max)
//    {
//        pid->integral += pid->err;
//    }
//    if(pid->integral >  pid->integral_max) pid->integral =  pid->integral_max;
//    if(pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;

//	// ======================
//     // 【新！】扰动恢复超调杀手：积分快速泄放
//     // 误差很小（快回到目标）时，主动削一点积分，防止冲过头
//     // ======================
//     if(fabs(pid->err) < 8.0f)  // 接近目标时
//     {
//         pid->integral *= 0.75f; // 积分轻轻衰减，不影响静差
//     }
//	
//    pid->out = new_out;
//    return new_out;
//}



///*************************************/

//float SpeedPID_Calc(SpeedPID *pid)
//{
//    float new_out;

//    pid->err = pid->target - pid->feedback;

//    // 1. 普通 PI（不动态改P，最抗噪）
//    float P = pid->Kp * pid->err;
//    float I = pid->Ki * pid->integral;
//	
//	
////pid->integral += pid->err;
//	
//    new_out = P + I;

//    // 2. 固定步长限制（平滑，不抖）
//    if(new_out > pid->out + pid->max_step)
//        new_out = pid->out + pid->max_step;
//    if(new_out < pid->out - pid->max_step)
//        new_out = pid->out - pid->max_step;

//    // 3. 输出限幅
//    if(new_out > pid->out_max) new_out = pid->out_max;
//    if(new_out < 0) new_out = 0;

//    // 4. 抗积分饱和 + 积分限幅
//    if(new_out > 0 && new_out < pid->out_max)
//    {
//        pid->integral += pid->err;
//    }
//    if(pid->integral >  pid->integral_max) pid->integral =  pid->integral_max;
//    if(pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;

//    pid->out = new_out;
//    return new_out;
//}



//void SpeedPID_Init(SpeedPID *pid, float Kp, float Ki, float out_max)
//{
//    pid->target = 0;
//    pid->feedback = 0;
//    pid->Kp = Kp;
//    pid->Ki = Ki;
//    pid->err = 0;
//    pid->integral = 0;
//    pid->out = 0;
//    pid->out_max = out_max;
//    pid->max_step = 15;      // 更小、更稳的固定步长
//    pid->integral_max = 150; // 积分硬限幅，绝不超调
//}

//左右电机速度PID结构体：
SpeedPID left_motor,right_motor;


/**************************速度PID*****************************/ 
//版本5

/**
 * @brief  PID 初始化
 * @param  min_pwm: 电机启动死区补偿(电机刚能动的PWM)
 */
void SpeedPID_Init(SpeedPID *pid, float Kp, float Ki, float Kd, 
                   float out_max, float min_pwm)
{
    pid->target = 0;
    pid->feedback = 0;
    pid->last_feedback = 0;

    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;

    pid->err = 0;
    pid->integral = 0;

    pid->out = 0;
    pid->out_max = out_max;
    pid->min_pwm = min_pwm;
    pid->max_step = 15;        // 输出平滑步长
    pid->integral_max = 100;   // 积分严格限幅
    pid->D_filter = 0;
}


/**
 * @brief  全功能最优速度PID计算
 * @note   融合：反馈微分 + 不完全微分 + 积分抗饱和 + 死区补偿 + 步长限幅
 */
float SpeedPID_Calc(SpeedPID *pid)
{
    float new_out;

    // 1. 计算误差
    pid->err = pid->target - pid->feedback;

    // 2. P 项
    float P = pid->Kp * pid->err;

    // 3. I 项 + 抗积分饱和（输出未限幅时才累加积分）
    float I = 0.0f;
    // 【修正】更严谨：仅当输出未到上下限，才累加积分
    if (pid->out > 0 && pid->out < pid->out_max)
    {
        pid->integral += pid->err;

        // 积分硬限幅，杜绝积分爆炸
        if (pid->integral >  pid->integral_max) pid->integral =  pid->integral_max;
        if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;
    }
    I = pid->Ki * pid->integral;

    // 4. D 项：不完全微分(三项D) + 反馈微分（工程标准，不抖、不冲）
    float diff = pid->feedback - pid->last_feedback;
    float D_raw = -pid->Kd * diff;    // 负号=阻尼作用
    pid->D_filter = 0.7f * pid->D_filter + 0.3f * D_raw; // 一阶低通滤波
    float D = pid->D_filter;

    // 5. 总输出
    new_out = P + I + D;

    // 6. 输出步长限制（防突变冲击）
    if (new_out > pid->out + pid->max_step)
        new_out = pid->out + pid->max_step;
    if (new_out < pid->out - pid->max_step)
        new_out = pid->out - pid->max_step;

    // 7. 输出限幅 + 死区补偿（解决低速不动、抖动）
    if (new_out > pid->out_max)
    {
        new_out = pid->out_max;
    }
    else if (new_out > 0 && new_out < pid->min_pwm)
    {
        new_out = pid->min_pwm; // 死区补偿
    }
    else if (new_out <= 0)
    {
        new_out = 0;
    }

    // 8. 保存历史值（必须在计算完成后）
    pid->last_feedback = pid->feedback;
    pid->out = new_out;

    return new_out;
}


//速度PID设置速度（pwm）
void Motor_Set_SpeedPID(int16_t left_target_speed,int16_t right_target_speed){
	//左电机数据：
	left_motor.target = left_target_speed;
	left_motor.feedback = Motor_getRPM_left();
	SpeedPID_Calc(&left_motor);
	
	//右电机数据：
	right_motor.target = right_target_speed;
	right_motor.feedback = Motor_getRPM_right();
	SpeedPID_Calc(&right_motor);
	
	Motor_Set((int16_t)left_motor.out, (int16_t)right_motor.out);	
}



/*===========================巡线PID============================*/

//PID结构体定义：
TracePID_TypeDef trace_pid;
//初始误差值：
int16_t trace_error = 0;


/**
  * @brief  循迹PID初始化
  * @param  无
  * @retval 无
  */
void Trace_PID_Init(float Kp,float Ki,float Kd)
{
	//在这里输入PID参数进行调试。（？）
    trace_pid.Kp = Kp;
    trace_pid.Ki = Ki;
    trace_pid.Kd = Kd;

    trace_pid.err = 0;
    trace_pid.last_err = 0;
    trace_pid.integral = 0;
    trace_pid.output = 0;
}



/**
  * @brief  计算循迹中心偏差（8路红外）
  * @param  ir_adc: 8路红外ADC值数组
  * @retval 中心偏差（0=正中，负=偏左，正=偏右）
  */
int16_t Get_Trace_Error(uint16_t ir_adc[IR_CHANNEL_NUM])
{
    int8_t i;
    int8_t valid_num = 0;    // 检测到黑线的传感器数量
    int32_t error_sum = 0;  // 偏差总和

    // 8路传感器权重：[-35,-25,-15,-5,5,15,25,35]（可改宏）
    int8_t weight[IR_CHANNEL_NUM] = {-35,-25,-15,-5,5,15,25,35};

    for(i=0; i<IR_CHANNEL_NUM; i++)
    {
        if(ir_adc[i] > IR_THRESHOLD)  // 检测到黑线
        {
            error_sum += weight[i];
            valid_num++;
        }
    }

    if(valid_num == 0)  // 无黑线，沿用上次偏差
    {
        return trace_error;
    }

    // 计算最终偏差并限幅
    trace_error = error_sum / valid_num;
    if(trace_error > TRACE_ERR_MAX) trace_error = TRACE_ERR_MAX;
    if(trace_error < -TRACE_ERR_MAX) trace_error = -TRACE_ERR_MAX;

    return trace_error;
}



/**
  * @brief  循迹PID计算
  * @param  target: 目标偏差(直走=0)
  * @param  now: 当前偏差
  * @retval PID输出（转向量）
  */
//以偏差量作为PID对象！！原来如此
float Trace_PID_Calc(float target, float now)
{
    trace_pid.err = target - now;

    // 积分计算+限幅
    trace_pid.integral += trace_pid.err;
    if(trace_pid.integral > TRACE_INTEGRAL_MAX) trace_pid.integral = TRACE_INTEGRAL_MAX;
    if(trace_pid.integral < -TRACE_INTEGRAL_MAX) trace_pid.integral = -TRACE_INTEGRAL_MAX;

    // PID公式
    trace_pid.output = trace_pid.Kp * trace_pid.err
                     + trace_pid.Ki * trace_pid.integral
                     + trace_pid.Kd * (trace_pid.err - trace_pid.last_err);

    trace_pid.last_err = trace_pid.err;

    // 输出限幅
    if(trace_pid.output > TRACE_OUTPUT_MAX) trace_pid.output = TRACE_OUTPUT_MAX;
    if(trace_pid.output < -TRACE_OUTPUT_MAX) trace_pid.output = -TRACE_OUTPUT_MAX;

    return trace_pid.output;
}


extern float Tracking_getCenterPos_bin(uint16_t* data);

/**
  * @brief  寻线主控制函数（直接调用）
  * @param  ir_adc: 8路红外ADC数组
  * @retval 无
  */
void Trace_Control_Loop(uint16_t ir_adc[IR_CHANNEL_NUM])
{
    int16_t turn;
    int16_t pwm_left, pwm_right;

    // 1. 获取循迹偏差
    trace_error = Get_Trace_Error(ir_adc);
	//trace_error = Tracking_getCenterPos_bin(ir_adc);

    // 2. 计算PID转向量
    turn = (int16_t)Trace_PID_Calc(0, trace_error);

    // 3. 差速控制：基础速度 ± 转向量
    pwm_left  = BASE_SPEED - turn;
    pwm_right = BASE_SPEED + turn;

    // 4. PWM限幅
    if(pwm_left > PWM_MAX) pwm_left = PWM_MAX;
    if(pwm_left < 0) pwm_left = 0;
    if(pwm_right > PWM_MAX) pwm_right = PWM_MAX;
    if(pwm_right < 0) pwm_right = 0;

    // 5. 输出到电机（调用你之前的电机函数）
    Motor_Set(pwm_left, pwm_right);
}










