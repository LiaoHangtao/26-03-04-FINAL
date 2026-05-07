/*

此文件仅负责管理8路ADC循迹模块的：
数据读取，分析与运算，输出循迹结果

*/




#include "tracking.h"
#include "alarm.h"
#include "bmi088.h"
#include "yawpid.h"

/*=====================数组/函数的定义与声明==========================*/

//adc数据处理数组：(原本定义在主函数里)
uint16_t adc_buf[8];
uint16_t recv[8];
uint16_t smooth[8];
uint16_t bin[8];
uint16_t gray[8];

uint16_t qwq[8];


//定义一个指针指向储存ADC原始数据的数组：
static uint16_t* adc_rawData;
static uint16_t* adc_filteredData;
static uint8_t* adc_binData;

static uint16_t data_raw[8]={0};
static uint16_t data_filter[8]={0};
static uint8_t data_bin[8]={0};

//全局变量，八路循迹读取完成一帧，与主函数共用：
int adc_cpltSign = 0;


//串口调试用，缓存数组：
extern uint16_t msg_8adc[];


//白底基准值：
uint16_t adc_white[8]={0};

//阈值：
uint16_t high_ave;
uint16_t high_threshold;

uint16_t low_ave;
uint16_t low_threshold;





extern void Message_Send_8ADC();




/*=====================原始数据处理==========================*/

//用户需要传入一个uint16_t数组来接受adc读取的原始数据值：
//接收原始数据
void Tracking_ReceiveADCData(){
	
	//数据校准：
	HAL_ADCEx_Calibration_Start(&ADC_HANDLE);
	
	
	
	//开始采样：
	HAL_ADC_Start_DMA(&ADC_HANDLE, (uint32_t *)adc_buf, 8);
	
}

//如果开启了DMA循环模式，则不会调用中断回调函数！
//中断回调函数：
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	
    if(hadc == &ADC_HANDLE)
    {
		adc_cpltSign = 1;
		
		//如果开启了DMA循环模式，则无需再次调用！
        // 【F103 关键】搬完一轮，立刻重新启动
		//HAL_ADC_Start_DMA(&ADC_HANDLE, (uint32_t *)adc_rawData, 8);
    }
}


//单独放在主循环，持续不间断地更新循迹数据！
void Track_Sensor_Update(void){
	if(adc_cpltSign == 1){
		//初步数据处理：
		 //把同一帧adc数据一起转移到接收数组中，避免数据断裂：
		 for(int i=0;i<8;i++){
			recv[i] = adc_buf[i];
		 }
		 
		 //一阶滤波：
		ADC_filter(recv,smooth);
	  
		 //二值化：
		ADC_Binary(smooth,bin);
		 
		 //如果需要串口调试波形：
		//Message_Send_8ADC(bin);
		
		 
		 //如果搭配了白底校准？->计算相对灰度：
		// ADC_getGray(smooth,gray);

	}
	adc_cpltSign = 0;
}



//白底校准：
//传入数据(滤波后?)：
uint16_t* Track_Calibrate_White(uint16_t *data){
	uint32_t sum[8]={0};
	
	/*采样50次取平均值*/
	for(int cnt=0;cnt<CALI_TIMES;cnt++){
		HAL_Delay(10);
		
		for(int i=0;i<8;i++){
			sum[i] += data[i];
		}
	}
	
	for(int i=0;i<8;i++){
		adc_white[i]=sum[i]/CALI_TIMES;
	}
	
	
	return adc_white;
}


//滤波：
//传入ADC原始数据，输出滤波后数据：
void ADC_filter(uint16_t* data,uint16_t* filter_result){
	
	const float alpha=0.1f;
	
	adc_filteredData = filter_result;
	
	for(int i=0;i<8;i++){
		//一阶滤波：
		filter_result[i] = (1-alpha) * filter_result[i] + alpha* data[i];
		
	}
}

//双阈值处理：
//单次执行。输入滤波后数据。
uint16_t ADC_getThreshold(uint16_t* data){
	float ave = (data[0] + data[1] + data[2] + data[3] + data[4] + data[5] + data[6] + data[7]) / 8.0;
	if(ave > 3500){
		high_ave = ave;
		high_threshold = ave + 120;
		
		return high_threshold;
	}else if(ave < 3500){
		low_ave = ave;
		low_threshold = ave + 120;
		
		return low_threshold;
	}
}



//计算相对灰度
//输入数据，传出相对灰度；只执行一次，需要循环调用。
//反射回来的红外线越少（黑线/无穷远），adc数值越大！！
uint16_t* ADC_getGray(uint16_t* data,uint16_t* data_gray){
	for(int i=0;i<8;i++){
		
		if(data[i] < adc_white[i] || data[i] == adc_white[i]){
			data_gray[i] = 0;
		}else{
			data_gray[i] = data[i]-adc_white[i];
		}
	}
	
	return data_gray;
}


//二值化：
//传入adc数据，输出二值化数据：
void ADC_Binary(uint16_t* data,uint16_t* bin_result){
	
	//adc_binData = bin_result;
	
    for(int i=0; i<8; i++)
    {
        // 大于阈值 = 黑色
        if(data[i] > TRACK_THRESHOLD)
        {
            bin_result[i] = 1;
        }
        // 小于阈值 = 白色
        else
        {
            bin_result[i] = 0;
        }
    }
	
}



/*===================循迹结果分析计算，用于循迹PID的输入====================*/
//二值方案：
//黑线中心计算
float Tracking_getCenterPos_bin(uint16_t* data){
	
	//在适当高度处，黑线为1，白底为0；
	
	/***********************方案一***********************/
	//位置权重：
	float pos_weight[8]={-8,-3,-1,-0.5,0.5,1,3,8};
	
	float pos=0.0;
	int i=0;
	float sum=0;
	int count=0;
	
	
	for(i=0;i<8;i++){
		if(data[i]==1){
			count++;
			sum+=pos_weight[i];
		//sum_weight+=fabs(pos_weight[i]);
		}
	}
	
	//
	pos=sum/count;
	
	
	/***********************方案二：加权平均算法，八路二值作为“权重”***********************/
	
//	float pos_weight[8]={1,2,3,4,5,6,7,8};
//	float pos=0.0;
//	int i=0;
//	float sum=0;
//	int count=0;
//	
//	
//	for(i=0;i<8;i++){
//		sum += data[i] * pos_weight[i];
//		count += data[i];
//	}
//	
//	if(count == 0){
//		return 0;
//	}else{
//		pos = sum / count - 4.5;
//	
//		return pos;
//	}
	
}


//adc连续分布的平均黑线位置求法？？



//将八路ADC二值转化为一个字节的“状态码”，如0x3c = 0011,1100
uint8_t Tracking_getStateCode (uint16_t* data){
	uint8_t adc_state_code = 0x00;
	
	for(int i=0;i<8;i++){
		adc_state_code |= bin[i] << (7-i);
	}
	
	return adc_state_code;
}









/*=========================总循迹任务==========================*/

////放在主循环中，循环执行：
//void Tracking_Task(){
//	
//	//主任务需要每间隔10ms执行一次
//	  if(TIMit10ms == TIM_OK){
//		  
//		 
////		  //读取当前yaw角：
////		  int16_t x,y,z;
////		float yaw = BMI088_Get_Yaw();
////		BMI088_ReadAcc(&x,&y,&z);
////		//发送陀螺仪数据到串口：
////		//printf("%.2f,%.2f,%.2f,\t%f\n",acc_x,acc_y,acc_z,yaw);
//		  
//		
//		 
//		  
//	/*========获取此时各个传感器数据！=========*/
//		//获取当前行驶距离
//		//获取陀螺仪数据
//		//获取电机转速
//		//黑线中心计算
//		//float pos = Tracking_getCenterPos_bin(bin);
//		
//	 
//		
//		 
//		 
//		
//		 
//		 
//		
//	/*==========计算好各个PID的输出量，以备输出控制！=========*/ 
//		
//		//循迹PID计算：
//		//（此处应该用一个函数封装）float adjust = ( Kp_track * pos + /*K_i * sum_error + */(0));
//	
//	
//	
//	
//	
//	
//	
//	/*=========行驶模式判断。这个10ms内，要不要切换模式？->取决于传感器数据的计算结果=========*/ 
//	
//	 // 默认从定距离直线模式开始!!
//	
//	//判断切换条件（核心！满足则更新current_mode）
//	//需要预先写好所有判断条件的函数！！
//	//需要预先写好各个独立模块的初始化、读取、计算接口！！
//    switch(current_mode)
//    {
//		case MODE_GO_STRAIGHT: // 当前是定距离直线模式
//            // 条件1：到达目标距离 → 切循线模式
//            if(/*Is_Straight_Reach_Dist(target_dist)*/0)
//            {
//                current_mode = MODE_TRACKING;
//            }
//            
//			
//			// 条件2：检测到中心黑线进入循迹：
//			if(/*!(Is_Track_AllWhite(bin))*/0){
//				//切循迹模式：
//				//current_mode = MODE_TRACKING;
//				//Alarm_Buzzer_LED_Trigger(1);
//			}
//			
//			break;
//			
//        case MODE_TRACKING: // 当前是循线模式
//			
//            // 条件1：检测到右直角弯→ 切右转90°
//            if(/*Is_Track_AllBlack()*/0)
//            {
//                //current_mode = MODE_TURN_90_RIGHT;
//                //IMU_Clear_Angle(); // 复位角度（关键！）
//                //PID_Clear(&pid_angle); // 复位角度PID
//            }
//			
//			// 检测到左直角弯->切左转90°模式
//			else if(0){
//				
//				
//			}
//			
//            // 条件2：检测到丢线（全白）→ 切定角转向
//            else if(/*Is_Track_AllWhite(bin)*/0)
//            {
//               // current_mode = MODE_TURN_ASSIGN;
//                //IMU_Clear_Angle();
//                //PID_Clear(&pid_angle);
//				
//				
//				//切直线模式
//				current_mode = MODE_GO_STRAIGHT;
//				//Alarm_Buzzer_LED_Trigger(2);
//            }
//			
//            // 条件3：丢线超时 → 切停止
//            else if(/*Is_Lose_Line_Timeout()*/0)
//            {
//                current_mode = MODE_STOP;
//            }
//            break;

//			
//        case MODE_TURN_90_RIGHT: // 当前是右转90°模式
//            // 条件：转够90° → 切回循线
//            if(/*Is_Angle_Reach_Target(90.0f)*/0)
//            {
//                current_mode = MODE_TRACKING;
//            }
//            break;

//			
//        case MODE_TURN_ASSIGN: // 当前是定角转向模式
//            // 条件1：转够目标角度 → 切循线
//            if(/*Is_Angle_Reach_Target(target_angle)*/0)
//			{
//                current_mode = MODE_TRACKING;
//            }
//            // 条件2：提前找回线 → 切循线
//            else if(/*!Is_Track_AllWhite()*/0)
//            {
//                current_mode = MODE_TRACKING;
//                //IMU_Clear_Angle();
//            }
//            break;

//			
//        default:
//            break;
//    }
//	

//	
//	
//    // 执行当前模式对应内容（只做当前模式该做的事）
//    switch(current_mode)
//    {
//        case MODE_IDLE:
//            Motor_Set(0, 0); // 电机停转
//            break;

//        case MODE_GO_STRAIGHT:
//			//Motor_Set(200,200);
//            //Go_Straight_PID(target_dist); // 直线定距PID
//            break;

//        case MODE_TRACKING:
//			//Trace_Control_Loop(smooth);
//            
//            break;

//        case MODE_TURN_90_RIGHT:
//        case MODE_TURN_90_LEFT:
//        case MODE_TURN_ASSIGN:
//            //Turn_Angle_PID(target_angle); // 角度PID转向
//            break;
//		
//		default:
//			break;
//    }

//	
//	
//	
//	
//    // 步骤4：延时控制循环频率（10ms/次）
//    //HAL_Delay(10);

//		 
//	
//		/*adc_cpltSign = 0; 清除时间间隔标志。由于以上代码执行总时间远远小于10ms，
//		故拥有充足时间等待继续下一次10ms中断更新！*/
//	}
//}






















////开启循迹任务：
////传入循迹模块二值数据
////循环执行
//void Tracking_task(uint16_t * sensor){
//	
//	static float sum_error=0.0;
//	int mode=0;
//	
////	if(fabs(pos)>2.0){
////		sum_error=0;
////	}else{
////		sum_error+=pos;
////	}
	
	
	
	
//}





// ====================== 主循环框架 ======================
// 主循环任务（放在while(1)里，10ms执行一次）
//void Car_Main_Task(void)
//{
//    // 步骤1：读取所有传感器/数值（只读一次，减少资源占用）
//    Read_Encoder();        // 读编码器（速度、距离）
//    Read_Track_Sensor();   // 读红外循迹
//    Read_IMU_Angle();      // 读陀螺仪角度
//    Key_Scan();            // 读按键

//    
//}






