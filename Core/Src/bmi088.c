/*
此函数用于读取陀螺仪、加速度计
模块暂用BMI088
如果后续测试有零漂，可能会考虑更换为另一个模块->GY-91（9轴，可读磁力计）
*/





#include "BMI088.h"
#include "math.h"

#define		BMI088_SPI_HANDLE	hspi2
#define Kp 2.0f
#define Ki 0.0f


// 在 bmi088.c 中添加全局变量定义
float acc_x, acc_y, acc_z;
float gyro_x, gyro_y, gyro_z;
float roll, pitch, yaw;

// 新增：陀螺仪零漂偏移量（初始为0）
float gyro_x_offset = 0.0f;
float gyro_y_offset = 0.0f;
float gyro_z_offset = 0.0f;


//陀螺仪句柄声明
extern 	SPI_HandleTypeDef 	hspi2;
 

/************************ SPI 读写函数 ************************/
//写一字节数据的同时必收回一字节数据
uint8_t SPI1_ReadWriteByte(uint8_t txData)
{
    uint8_t rxData;
    HAL_SPI_TransmitReceive(&BMI088_SPI_HANDLE, &txData, &rxData, 1, 100);//每次只收发1字节
    return rxData;
}






/************************ 加速度计寄存器操作 ************************/
//写：地址最高位必须为0  addr & 0x7F (0111 1111)
//读：地址最高位必为1	addr | 0x80 (1000 0000)

//根据数据手册，每次读取加速度计时，读得的第一个字节全部都是dummy字节，需舍弃！

//写命令
//参数：reg:寄存器地址，data:命令
void BMI088_WriteAcc(uint8_t reg, uint8_t data)
{
    CS1_LOW();
    SPI1_ReadWriteByte(reg & 0x7F);//地址最高位强制转0，表示写数据
    SPI1_ReadWriteByte(data);
    CS1_HIGH();
    HAL_Delay(1);
}


//加速度：读寄存器,只读一个字节，就结束通信
uint8_t BMI088_ReadAccReg(uint8_t reg)
{
  uint8_t data;
	
  CS1_LOW();                  // 拉低片选，选中传感器
  SPI1_ReadWriteByte(reg | 0x80); // 发送“读命令”：地址+0x80
	SPI1_ReadWriteByte(0xFF);	//发送dummy字节
  data = SPI1_ReadWriteByte(0xFF);  // 发送 dummy 字节，换回真正的返回值
  CS1_HIGH();                 // 拉高片选，结束通信
  HAL_Delay(1);
	
	return data;
}


// 读加速度计 ID（应返回 0x1E）
uint8_t BMI088_ReadAccID(void)
{
  return BMI088_ReadAccReg(0x00); // ID 寄存器地址是 0x00
}


//连续读取六位加速度计数据：
void BMI088_ReadAcc(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];//接收缓存区
	
    CS1_LOW();
    SPI1_ReadWriteByte(0x12 | 0x80);
	
	/********************！！！！关键命门！！！！*************************/
	SPI1_ReadWriteByte(0xFF);//舍弃加速度计传回来的第一个dummy字节！！！！！！否则数据必乱跳！
	
    for(uint8_t i=0; i<6; i++)
    {
        buf[i] = SPI1_ReadWriteByte(0xFF);//循环六次，每次执行都用0xFF（dummy byte 空字节，默认0xFF最安全）换回1字节的加速度计数据
    }
    CS1_HIGH();

	//高低字节拼接+直接操作内存地址来传值：
    *ax = (int16_t)(buf[1] << 8 | buf[0]);
    *ay = (int16_t)(buf[3] << 8 | buf[2]);
    *az = (int16_t)(buf[5] << 8 | buf[4]);
	
	//注意：调用此函数读取到的只是原始数据！还需要经过公式换算才能转换为实际物理量！！
}





/************************ 陀螺仪寄存器操作 ************************/

// 读陀螺仪ID：正常应该返回 0x0F
uint8_t BMI088_ReadGyrID(void)
{
	
  return BMI088_ReadGyrReg(0x00);
}


//写陀螺仪寄存器
void BMI088_WriteGyr(uint8_t reg, uint8_t data)
{
    CS2_LOW();
    SPI1_ReadWriteByte(reg & 0x7F);
    SPI1_ReadWriteByte(data);
    CS2_HIGH();
    HAL_Delay(1);
}

//读陀螺仪寄存器
uint8_t BMI088_ReadGyrReg(uint8_t reg)
{
    uint8_t res;
    CS2_LOW();
    SPI1_ReadWriteByte(reg | 0x80);
    res = SPI1_ReadWriteByte(0xff); //发dummy byte，收回数据
    CS2_HIGH();
    HAL_Delay(1);
    return res;
}




//连续读取六位陀螺仪数据：
void BMI088_ReadGyr(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6]; //接收缓存区
	
	
    CS2_LOW(); //拉低陀螺仪片选
    SPI1_ReadWriteByte(0x02 | 0x80); //发送读命令：
    for(uint8_t i=0; i<6; i++)
    {
        buf[i] = SPI1_ReadWriteByte(0xFF);
    }
    CS2_HIGH();

    *gx = (int16_t)(buf[1] << 8 | buf[0]);
    *gy = (int16_t)(buf[3] << 8 | buf[2]);
    *gz = (int16_t)(buf[5] << 8 | buf[4]);
	
	//原始数据。仍需经过公式换算才能转化为真实物理量
	
}





/************************ BMI088 初始化 ************************/
void BMI088_Init(void)
{
  HAL_Delay(100);  // 上电延时
	

	

  // 加速度计唤醒
	//CS1_LOW();
	//CS1_HIGH();//切换到spi模式
	
	
	BMI088_WriteAcc(0x7E,0xB6); //软复位
	HAL_Delay(50);  //软复位后延时 ?? 改成50ms，别太短
	
	BMI088_ReadAccID();//检验是否正常（？）
	
	BMI088_WriteAcc(0x7D, 0x04); //配置电源，电源改为0x04 正常模式
	HAL_Delay(10);
		
	
  // 加速度配置：±6g，200Hz。
  BMI088_WriteAcc(0x41, 0x01); //配置量程，0x01 量程+-6g
  BMI088_WriteAcc(0x40, 0xA9); //配置输出速率/滤波，0xA9 200Hz输出频+normal低通滤波

	
/*========================*/
	
  // 陀螺仪唤醒
	BMI088_WriteGyr(0x14,0xB6); //软复位
	HAL_Delay(50);  // ?? 改成50ms
  BMI088_WriteGyr(0x11, 0x00); //配置低功耗模式，0x00 正常工作不挂起
	

  // 陀螺仪配置：±2000°/s，100Hz。灵敏度为：16.384
  BMI088_WriteGyr(0x0F, 0x00); //配置量程，0x00 +-2000dps
  BMI088_WriteGyr(0x10, 0x03); //配置带宽，0x03 400Hz输出速率+47Hz低通滤波速率
  //输出速率似乎不宜过高。否则噪声严重！
  
}




/************************ 陀螺仪零漂校准 ************************/
// 校准要求：调用时小车完全静止、传感器水平放置
void BMI088_Calibrate_Gyro(void)
{
    int16_t gx_raw_sum = 0, gy_raw_sum = 0, gz_raw_sum = 0;
    const uint16_t calib_count = 500; // 读取500次，提高校准精度
    
    // 多次读取原始数据求和（静止时的零漂值）
    for(uint16_t i = 0; i < calib_count; i++)
    {
        int16_t gx_raw, gy_raw, gz_raw;
        BMI088_ReadGyr(&gx_raw, &gy_raw, &gz_raw);
        
        gx_raw_sum += gx_raw;
        gy_raw_sum += gy_raw;
        gz_raw_sum += gz_raw;
        
        HAL_Delay(2); // 2ms读取一次，避免数据抖动
    }
    
    // 计算平均偏移量（原始值）
    gyro_x_offset = (float)gx_raw_sum / calib_count;
    gyro_y_offset = (float)gy_raw_sum / calib_count;
    gyro_z_offset = (float)gz_raw_sum / calib_count;
}





/*===================================BMI088读取======================================*/

// 新增函数：读取并换算陀螺仪+加速度计物理量
void BMI088_Read_Calibrated(void)
{
    int16_t ax_raw, ay_raw, az_raw;
    int16_t gx_raw, gy_raw, gz_raw;
    
    // 读取原始数据
    BMI088_ReadAcc(&ax_raw, &ay_raw, &az_raw);
    BMI088_ReadGyr(&gx_raw, &gy_raw, &gz_raw);
    
    // 换算为物理量：（加速度计算，数据手册里面有单独计算公式。似乎不能简单乘/除以灵敏度？）
//    acc_x = ax_raw * BMI088_ACC_SCALE;
//    acc_y = ay_raw * BMI088_ACC_SCALE;
//    acc_z = az_raw * BMI088_ACC_SCALE;
	
	
	//加速度用公式计算(换算结果单位：mg，g为重力加速度)。最后乘1000换算为g
	acc_x = ax_raw / 32768.0 * 1000 * pow(2,0x01+1) * 1.5  *1000 ;
	acc_y = ay_raw / 32768.0 * 1000 * pow(2,0x01+1) * 1.5  *1000 ;
	acc_z = az_raw / 32768.0 * 1000 * pow(2,0x01+1) * 1.5  *1000 ;
	//其实加速度计也存在零漂
	
    
 // 核心修改：陀螺仪减去零漂偏移量后再换算
    gyro_x = (gx_raw - gyro_x_offset) / BMI088_GYRO_SCALE;
    gyro_y = (gy_raw - gyro_y_offset) / BMI088_GYRO_SCALE;
    gyro_z = (gz_raw - gyro_z_offset) / BMI088_GYRO_SCALE;
}




// 内部变量：积分误差、四元数（用于姿态解算）
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
// 计算时间间隔（关键！需和读取频率匹配，比如10ms读取一次，dt=0.01f）
static float dt = 0.01f; 

// Mahony 算法核心函数（输入：加速度(g)、陀螺仪(rad/s)，输出：更新四元数）
void MahonyAHRSupdate(float gx, float gy, float gz, float ax, float ay, float az)
{
    float norm;
    float vx, vy, vz;
    float ex, ey, ez;

    // 归一化加速度计数据
    norm = sqrt(ax*ax + ay*ay + az*az);
    if (norm == 0.0f) return; // 避免除零
    norm = 1.0f / norm;
    ax *= norm;
    ay *= norm;
    az *= norm;

    // 四元数计算重力方向
    vx = 2.0f * (q1*q3 - q0*q2);
    vy = 2.0f * (q0*q1 + q2*q3);
    vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

    // 计算误差（加速度计 vs 重力方向）
    ex = (ay*vz - az*vy);
    ey = (az*vx - ax*vz);
    ez = (ax*vy - ay*vx);

 // 核心优化1：积分项限幅（防止积分饱和导致Yaw漂移）
    if (Ki > 0.0f) 
			{
        integralFBx += ex * Ki * dt;
        integralFBy += ey * Ki * dt;
        integralFBz += ez * Ki * dt;
        // 限幅：Z轴（Yaw）积分项严格限制，减少漂移
        integralFBx = fminf(fmaxf(integralFBx, -0.5f), 0.5f);
        integralFBy = fminf(fmaxf(integralFBy, -0.5f), 0.5f);
        integralFBz = fminf(fmaxf(integralFBz, -0.1f), 0.1f); // Yaw轴更严格
        gx += integralFBx;
        gy += integralFBy;
        gz += integralFBz;
			}
			else 
			{
        integralFBx = 0.0f;
        integralFBy = 0.0f;
        integralFBz = 0.0f;
			}

    // 比例修正
    gx += Kp * ex;
    gy += Kp * ey;
    gz += Kp * ez;

    // 四元数更新（陀螺仪数据需转弧度：°/s → rad/s）
    gx *= 0.0174532925f;
    gy *= 0.0174532925f;
    gz *= 0.0174532925f;
    
    float q0_dot = 0.5f * (-q1*gx - q2*gy - q3*gz);
    float q1_dot = 0.5f * (q0*gx + q2*gz - q3*gy);
    float q2_dot = 0.5f * (q0*gy - q1*gz + q3*gx);
    float q3_dot = 0.5f * (q0*gz + q1*gy - q2*gx);

    // 积分更新四元数
    q0 += q0_dot * dt;
    q1 += q1_dot * dt;
    q2 += q2_dot * dt;
    q3 += q3_dot * dt;

    // 归一化四元数
    norm = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    norm = 1.0f / norm;
    q0 *= norm;
    q1 *= norm;
    q2 *= norm;
    q3 *= norm;

    // 四元数转欧拉角（单位：度）
    roll = atan2(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * 57.29578f;
    pitch = asin(2.0f*(q0*q2 - q3*q1)) * 57.29578f;
    yaw = atan2(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * 57.29578f;
		
		
    // 核心优化2：Yaw角漂移抑制（静止时锁定Yaw）
    // 计算陀螺仪Z轴角速度绝对值，判断是否静止
    float gyro_z_abs = fabs(gyro_z);
    if(gyro_z_abs < 0.5f) 
		{ // 角速度<0.5°/s，判定为静止
        static float static_yaw = 0.0f;
        // 首次静止时记录Yaw，之后保持不变
        if(static_yaw == 0.0f) 
				{
            static_yaw = yaw;
        }
				else 
				{
            yaw = static_yaw; // 静止时锁定Yaw，防止漂移
				}
    }
		else 
		{
        // 运动时重置锁定值（恢复正常解算）
        static float static_yaw = 0.0f;
    }
}



// 新增：读取Yaw角（偏航角）的封装函数
float BMI088_Get_Yaw(void)
{
    // 1. 读取并换算传感器物理量
    BMI088_Read_Calibrated();
    
    // 2. 运行Mahony算法更新姿态（注意：dt需和实际调用频率匹配）
    MahonyAHRSupdate(gyro_x, gyro_y, gyro_z, acc_x, acc_y, acc_z);
    
    // 3. 返回Yaw角（单位：度）
    return yaw;
}




////===========================知乎版本代码如下=====================

//#include "bmi088.h"

//void WriteDataToGyro(uint8_t addr,uint8_t data){
//	//片选陀螺仪
//	HAL_GPIO_WritePin(BMI088_GYRO_GPIOx,BMI088_GYRO_GPIOp,GPIO_PIN_RESET);
//	
//	uint8_t pTxData = (addr & BMI088_SPI_WRITE_CODE);
//    HAL_SPI_Transmit(&BMI088_SPI, &pTxData, 1, 1000);
//    while (HAL_SPI_GetState(&BMI088_SPI) == HAL_SPI_STATE_BUSY_TX);
//    pTxData = data;
//    HAL_SPI_Transmit(&BMI088_SPI, &pTxData, 1, 1000);
//    while (HAL_SPI_GetState(&BMI088_SPI) == HAL_SPI_STATE_BUSY_TX);
//    
//    HAL_Delay(1);
//    HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_SET);
//}


//void ReadSingleDataFromGyro(uint8_t addr, uint8_t *data) {
//    HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_RESET);
//    uint8_t pTxData = (addr | BMI088_SPI_READ_CODE);
//    HAL_SPI_Transmit(&BMI088_SPI, &pTxData, 1, 1000);
//    while (HAL_SPI_GetState(&BMI088_SPI) == HAL_SPI_STATE_BUSY_TX)
//        ;
//    HAL_SPI_Receive(&BMI088_SPI, data, 1, 1000);
//    while (HAL_SPI_GetState(&BMI088_SPI) == HAL_SPI_STATE_BUSY_RX)
//        ;
//    HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_SET);
//}

//void ReadMultiDataFromGyro(uint8_t addr, uint8_t len, uint8_t *data) {
//    HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_RESET);
//    uint8_t pTxData = (addr | BMI088_SPI_READ_CODE);
//    uint8_t pRxData;
//    HAL_SPI_Transmit(&BMI088_SPI, &pTxData, 1, 1000);
//    while (HAL_SPI_GetState(&BMI088_SPI) == HAL_SPI_STATE_BUSY_TX)
//        ;
//    for (int i = 0; i < len; i++) {
//        HAL_SPI_Receive(&BMI088_SPI, &pRxData, 1, 1000);
//        while (HAL_SPI_GetState(&BMI088_SPI) == HAL_SPI_STATE_BUSY_RX)
//            ;
//        data[i] = pRxData;
//    }
//    HAL_GPIO_WritePin(BMI088_GYRO_GPIOx, BMI088_GYRO_GPIOp, GPIO_PIN_SET);
//}








