#ifndef __BMI088_H
#define __BMI088_H

#include "main.h"

/************************ 引脚定义 ************************/
// 加速度 CSB1 -> PB12
#define CS1_LOW()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define CS1_HIGH()  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

// 陀螺仪 CSB2 -> PA8
#define CS2_LOW()   HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET)
#define CS2_HIGH()  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET)



/************************ 量程换算参数 ************************/
// 加速度±12g量程：1 LSB = 0.000366 g
#define BMI088_ACC_SCALE (0.000366f)
// 陀螺仪±2000°/s量程：1 LSB = 16.384 (°/s)/LSB
#define BMI088_GYRO_SCALE (16.384f)

// 新增：存储换算后的物理量（全局变量，供姿态解算使用）
extern float acc_x, acc_y, acc_z; // 单位：g
extern float gyro_x, gyro_y, gyro_z; // 单位：°/s
// 欧拉角（最终输出）：Roll(横滚)、Pitch(俯仰)、Yaw(偏航)
extern float roll, pitch, yaw;

// 陀螺仪零漂偏移量（Z轴为主，X/Y可选）
extern float gyro_x_offset, gyro_y_offset, gyro_z_offset;

// 新增函数声明：陀螺仪零漂校准
void BMI088_Calibrate_Gyro(void);






/************************ 函数声明 ************************/
// SPI1 读写一个字节
uint8_t SPI1_ReadWriteByte(uint8_t txData);


void BMI088_WriteAcc(uint8_t reg, uint8_t data);

uint8_t BMI088_ReadAccReg(uint8_t reg);

void BMI088_WriteGyr(uint8_t reg, uint8_t data);

uint8_t BMI088_ReadGyrReg(uint8_t reg);


// BMI088 初始化
void BMI088_Init(void);

// 读取加速度原始数据
void BMI088_ReadAcc(int16_t *ax, int16_t *ay, int16_t *az);

// 读取陀螺仪原始数据
void BMI088_ReadGyr(int16_t *gx, int16_t *gy, int16_t *gz);


uint8_t BMI088_ReadAccID(void);
uint8_t BMI088_ReadGyrID(void);


// 读取校准后的传感器物理量
void BMI088_Read_Calibrated(void);
// 获取Yaw角（偏航角，单位：度）
float BMI088_Get_Yaw(void);


#endif






////===========================知乎版本代码如下=====================

//#ifndef __BMI088_H
//#define __BMI088_H

//#include "main.h"

//extern SPI_HandleTypeDef hspi1;

////引脚宏定义：
//#define 	BMI088_SPI			hspi1
//#define 	BMI088_ACC_GPIOx 	GPIOA
//#define 	BMI088_ACC_GPIOp 	GPIO_PIN_4
//#define 	BMI088_GYRO_GPIOx 	GPIOB
//#define 	BMI088_GYRO_GPIOp 	GPIO_PIN_0


////结构体定义：
//typedef struct acc_raw_data_t {
//    float x;
//    float y;
//    float z;
//} acc_raw_data_t;

//typedef struct gyro_raw_data_t {
//    float roll;
//    float pitch;
//    float yaw;
//} gyro_raw_data_t;

//typedef struct acc_data_t {
//    acc_raw_data_t acc_raw_data;
//    float sensor_time;
//    float temperature;
//    //bool enable_self_test;
//} acc_data_t;

//typedef struct gyro_data_t {
//    gyro_raw_data_t gyro_raw_data;
//    //bool enable_self_test;
//} gyro_data_t;

//typedef enum bmi088_error_e {
//    NO_ERROR = 0,
//    ACC_CHIP_ID_ERR = 0x01,
//    ACC_DATA_ERR = 0x02,
//    GYRO_CHIP_ID_ERR = 0x04,
//    GYRO_DATA_ERR = 0x08,
//} bmi088_error_e;

//typedef struct bmi088_data_t {
//    acc_data_t acc_data;
//    bmi088_error_e bmi088_error;
//} bmi088_data_t;


////寄存器宏定义：
///*-----加速度计寄存器表-----*/
////片地址
//#define 	ACC_CHIP_ID_ADDR 	0x00
//#define ACC_CHIP_ID_VAL 		0x1E

//#define ACC_ERR_REG_ADDR 	0x02

//#define ACC_STATUS_ADDR 		0x03

////x，y，z轴高位/低位数据
//#define ACC_X_LSB_ADDR 		0x12
//#define ACC_X_MSB_ADDR 		0x13
//#define ACC_Y_LSB_ADDR 		0x14
//#define ACC_Y_MSB_ADDR 		0x15
//#define ACC_Z_LSB_ADDR 		0x16
//#define ACC_Z_MSB_ADDR 		0x17
//#define ACC_XYZ_LEN 			6						

//#define SENSORTIME_0_ADDR 	0x18
//#define SENSORTIME_0_UNIT 	(39.0625f / 1000000.0f)
//#define SENSORTIME_1_ADDR 	0x19
//#define SENSORTIME_1_UNIT 	(10.0 / 1000.0f)
//#define SENSORTIME_2_ADDR 	0x1A
//#define SENSORTIME_2_UNIT 	(2.56f)
//#define SENSORTIME_LEN 		3

//#define ACC_INT_STAT_1_ADDR 	0x1D

//#define TEMP_MSB_ADDR 		0x22
//#define TEMP_LSB_ADDR 		0x23
//#define TEMP_LEN 			2
//#define TEMP_UNIT 			0.125f
//#define TEMP_BIAS 			23.0f

//#define ACC_CONF_ADDR 			0x40
//#define ACC_CONF_RESERVED 		0x01
//#define ACC_CONF_BWP_OSR4 		0x00
//#define ACC_CONF_BWP_OSR2		0x01
//#define ACC_CONF_BWP_NORM 		0x02
//#define ACC_CONF_ODR_12_5_Hz 		0x05
//#define ACC_CONF_ODR_25_Hz 		0x06
//#define ACC_CONF_ODR_50_Hz 		0x07
//#define ACC_CONF_ODR_100_Hz		0x08
//#define ACC_CONF_ODR_200_Hz 		0x09
//#define ACC_CONF_ODR_400_Hz 		0x0A
//#define ACC_CONF_ODR_800_Hz 		0x0B
//#define ACC_CONF_ODR_1600_Hz		0x0C

//#define ACC_RANGE_ADDR		0x41
//#define ACC_RANGE_3G 		0x00
//#define ACC_RANGE_6G 		0x01
//#define ACC_RANGE_12G 		0x02
//#define ACC_RANGE_24G 		0x03

//#define INT1_IO_CTRL_ADDR 	0x53

//#define INT2_IO_CTRL_ADDR 	0x54

//#define INT_MAP_DATA_ADDR	 0x58

//#define ACC_SELF_TEST_ADDR 	0x6D
//#define ACC_SELF_TEST_OFF 	0x00
//#define ACC_SELF_TEST_POS 	0x0D
//#define ACC_SELF_TEST_NEG 	0x09

//#define ACC_PWR_CONF_ADDR 	0x7C
//#define ACC_PWR_CONF_SUS 	0x03
//#define ACC_PWR_CONF_ACT 	0x00

//#define ACC_PWR_CTRL_ADDR	0x7D
//#define ACC_PWR_CTRL_ON 		0x04
//#define ACC_PWR_CTRL_OFF 	0x00

//#define ACC_SOFTRESET_ADDR 	0x7E
//#define ACC_SOFTRESET_VAL 	0xB6


///*-----陀螺仪寄存器表-----*/
//#define GYRO_CHIP_ID_ADDR 	0x00
//#define GYRO_CHIP_ID_VAL 	0x0F

//#define GYRO_RATE_X_LSB_ADDR 0x02
//#define GYRO_RATE_X_MSB_ADDR 0x03
//#define GYRO_RATE_Y_LSB_ADDR 0x04
//#define GYRO_RATE_Y_MSB_ADDR 0x05
//#define GYRO_RATE_Z_LSB_ADDR 0x06
//#define GYRO_RATE_Z_MSB_ADDR 0x07
//#define GYRO_XYZ_LEN 6

//#define GYRO_INT_STAT_1_ADDR 0x0A

//#define GYRO_RANGE_ADDR 			0x0F
//#define GYRO_RANGE_2000_DEG_S 	0x00
//#define GYRO_RANGE_1000_DEG_S		0x01
//#define GYRO_RANGE_500_DEG_S 		0x02
//#define GYRO_RANGE_250_DEG_S 		0x03
//#define GYRO_RANGE_125_DEG_S 		0x04

//#define GYRO_BANDWIDTH_ADDR 				0x10
//#define GYRO_ODR_2000Hz_BANDWIDTH_532H	0x00
//#define GYRO_ODR_2000Hz_BANDWIDTH_230Hz	0x01
//#define GYRO_ODR_1000Hz_BANDWIDTH_116Hz	0x02
//#define GYRO_ODR_400Hz_BANDWIDTH_47Hz 	0x03
//#define GYRO_ODR_200Hz_BANDWIDTH_23Hz 	0x04
//#define GYRO_ODR_100Hz_BANDWIDTH_12Hz 	0x05
//#define GYRO_ODR_200Hz_BANDWIDTH_64Hz 	0x06
//#define GYRO_ODR_100Hz_BANDWIDTH_32Hz 	0x07

//#define GYRO_LPM1_ADDR 		0x11
//#define GYRO_LPM1_NOR 		0x00
//#define GYRO_LPM1_SUS 		0x80
//#define GYRO_LPM1_DEEP_SUS 	0x20

//#define GYRO_SOFTRESET_ADDR 	0x14
//#define GYRO_SOFTRESET_VAL 	0xB6

//#define GYRO_INT_CTRL_ADDR 	0x15

//#define GYRO_INT3_INT4_IO_CONF_ADDR 	0x16

//#define GYRO_INT3_INT4_IO_MAP_ADDR 	0x18

//#define GYRO_SELF_TEST_ADDR 			0x3C
//#define GYRO_SELF_TEST_ON 			0x01


//#endif
