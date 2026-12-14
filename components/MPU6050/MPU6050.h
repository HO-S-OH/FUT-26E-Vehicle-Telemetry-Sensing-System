#ifndef _MPU6050_H_
#define _MPU6050_H_

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

esp_err_t MPU6050_Init(void);                             // 把MPU6050挂到IIC总线上(IIC_Init需先调用)
esp_err_t MPU6050_Writer_word(uint8_t reg, uint8_t data); // IIC写1字节到寄存器
esp_err_t MPU6050_Read_word(uint8_t reg, uint8_t *data);  // IIC从寄存器读1字节
esp_err_t MPU6050_config(void);                           // 量程/采样率/滤波配置(失败限次重试，不无限阻塞)
void MPU6050_Read_Ifo(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ); // 读原始数据(兼容旧接口)

// ============ 姿态解算与数据获取(MPU6050_Task/TyreSpeed_Task使用) ============
// 姿态解算方式：陀螺仪积分 + 加速度计卡尔曼滤波 + 静止零偏自学习(ZUPT)。
// 陀螺仪负责快速姿态变化，加速度计以较强权重(R=400)修正漂移，0.3°/s以内的
// 残余零偏约2~3s拉回；加速度模长相对上电静止基准偏差>2%(约0.2g以上)时跳过修正，
// 瞬时偏差>10%(约0.45g)的机动也立即跳过，推车/加减速/过弯不会把姿态长时间带偏。
// 三轴角速度连续2s<3°/s时自动重估陀螺仪零偏(容忍发动机振动尖峰)，因此静止不会越漂越大。
// 只解算横滚/俯仰(无磁力计，不输出偏航角)。
// 量程：加速度计±4g(8192LSB/g)、陀螺仪±2000°/s(16.4LSB/(°/s))，与TWAI协议一致。
// 内部上电前5s自动标零：陀螺仪零偏 + 加速度零偏 + 姿态0点(见MPU6050_ATT_ZERO_CALIB)。
// 标零要求上电时车辆静止且水平(赛车发车前上电即满足)，期间不输出角速度/姿态/纵向加速度
void MPU6050_Update(void);                                // 每10ms调用一次：读传感器->轴变换(车身坐标系)->物理量换算->姿态更新->更新缓存
bool MPU6050_Is_Ready(void);                              // 标零完成、数据有效
void MPU6050_Get_Accel_G(float *ax, float *ay, float *az);      // 加速度(g)
void MPU6050_Get_Gyro_DPS(float *gx, float *gy, float *gz);     // 角速度(°/s，已去零偏)
void MPU6050_Get_Attitude(float *roll_deg, float *pitch_deg);   // 横滚/俯仰角(度)
bool MPU6050_Get_Ax_MS2(float *ax_ms2); // 纵向加速度(m/s²，已用俯仰角补偿重力分量)，未就绪返回false

// ============ 安装方向配置(芯片坐标系 -> 车身坐标系) ============
// 芯片安装方向不同时只改这里，不用改动任何下游代码。变换在MPU6050_Update
// 读原始寄存器之后、物理量换算之前完成，姿态解算/纵向加速度/陀螺仪与姿态
// 标零/TWAI发送/HC-12发送/SD存储/TJC显示/轮速滤波等所有输出自动使用车身坐标系。
// 车身坐标系(右手系)：X=前进(车头)，Y=左，Z=上。水平静止：X≈0、Y≈0、Z≈+1g；
// 向前加速：X>0；左转/向左加速：Y>0；车头抬起(仰视)：俯仰角>0；右滚：横滚>0。
// 变换分两级：
//   1. 粗轴映射(本节的XY_SWAP/SIGN)：处理芯片绕Z轴的90°整倍数安装方向。
//      当前安装：芯片Z正朝下(朝地)、X正朝左、Y正朝前 -> 车身X=芯片Y、
//      车身Y=芯片X、车身Z=-芯片Z，即XY_SWAP=1、X_SIGN=1、Y_SIGN=1、Z_SIGN=-1。
//      变换顺序：先交换X/Y，再按SIGN取各轴方向(加速度计与陀螺仪同变换)。
//   2. 安装倾角补偿(MPU6050_MOUNT_TILT_AUTO_CALIB)：板子没放平(如沿Y轴前倾)
//      时，粗轴映射后仍有俯仰/横滚角，前进加速度会漏到另一个轴上。上电静止
//      标零时用平均重力方向自动算出剩余倾角并旋转补偿，不需要现场量角度。
// 标定方法：车辆水平静止时X应≈0、Y≈0、Z应≈+1g(只测重力反作用力在Z)；
// 向前加速时X应为正(车头方向)。若向前加速时X读出的是左右方向的值，
// 置MPU6050_XY_SWAP=1；若数值符号相反，把对应轴的SIGN改成-1。
// 注意：MPU6050_Read_Ifo是芯片原始寄存器值(兼容旧接口)，不受此配置影响。
#define MPU6050_XY_SWAP 1 // 1=交换X/Y轴(芯片绕Z轴转了90°安装)
#define MPU6050_X_SIGN 1  // X轴方向：1=不反，-1=反向
#define MPU6050_Y_SIGN 1  // Y轴方向：1=不反，-1=反向
#define MPU6050_Z_SIGN -1 // Z轴方向：1=不反，-1=反向(当前安装芯片Z正朝下，故反向)

// 安装倾角自动标定(粗轴映射之后剩余的俯仰/横滚倾角)：
// 1=上电静止5s标零时，用平均重力矢量构造"把重力旋到车身+Z"的旋转矩阵，
//   之后加速度/角速度/姿态/纵向加速度/SD/TJC/HC-12/TWAI全部输出车身坐标系。
//   板子沿任意水平轴倾斜都能补偿，不需要测量角度；要求上电时车辆静止且
//   停在水平地面(与姿态0点标定的前提相同，停在坡道上会把坡面当成水平)。
// 0=不补偿，按粗轴映射直接输出(要求板子安装水平)。
#define MPU6050_MOUNT_TILT_AUTO_CALIB 1

// 姿态0点标定：安装倾角已由MPU6050_MOUNT_TILT_AUTO_CALIB几何补偿，
// 这里只消除剩余微小安装误差/传感器零位。
// 1=上电标零的5s内取静止平均姿态角为0°基准，之后横滚/俯仰/纵向加速度
//   都相对车身输出(标定偏移量会在开机日志打印)；
// 0=不标定姿态0点，姿态角相对水平面(要求芯片本身安装水平)。
// 注意：标定要求上电时车辆静止且水平，上电位置不水平(如停在坡道)时置0
#define MPU6050_ATT_ZERO_CALIB 1

// ============ 上电自标定数据记录(供SD卡保存前10组标定样本) ============
#define MPU6050_CALIB_LOG_SAMPLES 10

typedef struct
{
    int64_t time_us;      // 采样时刻(us)
    int16_t acc_x_lsb;    // 加速度原始值(粗轴映射后，未含倾角补偿，LSB)
    int16_t acc_y_lsb;
    int16_t acc_z_lsb;
    int16_t gyro_x_lsb;   // 陀螺仪原始值(粗轴映射后，未含倾角补偿，LSB)
    int16_t gyro_y_lsb;
    int16_t gyro_z_lsb;
    float ax_g;           // 加速度换算值(g)
    float ay_g;
    float az_g;
    float gx_dps;         // 陀螺仪换算值(°/s，未去零偏)
    float gy_dps;
    float gz_dps;
} MPU6050_CalibSample_t;

// 拷贝上电标定期间已采集的前N组样本，返回实际拷贝数量(最多max_samples组)
uint8_t MPU6050_Get_Calib_Log(MPU6050_CalibSample_t *out, uint8_t max_samples);

#define MPU6050_SMPLRT_DIV 0x19   // 采样率分频寄存器，用于设置数据采样率
#define MPU6050_CONFIG 0x1A       // 配置寄存器，用于设置数字低通滤波器（DLPF）
#define MPU6050_GYRO_CONFIG 0x1B  // 陀螺仪配置寄存器，用于设置陀螺仪的量程范围。
#define MPU6050_ACCEL_CONFIG 0x1C // 加速度计配置寄存器，用于设置加速度计的量程范围。
#define MPU6050_ACCEL_XOUT_H 0x3B // 加速度计数据寄存器
#define MPU6050_ACCEL_XOUT_L 0x3C // 加速度计数据寄存器
#define MPU6050_ACCEL_YOUT_H 0x3D // 加速度计数据寄存器
#define MPU6050_ACCEL_YOUT_L 0x3E // 加速度计数据寄存器
#define MPU6050_ACCEL_ZOUT_H 0x3F // 加速度计数据寄存器
#define MPU6050_ACCEL_ZOUT_L 0x40 // 加速度计数据寄存器
#define MPU6050_TEMP_OUT_H 0x41   // 温度数据寄存器
#define MPU6050_TEMP_OUT_L 0x42   // 温度数据寄存器
#define MPU6050_GYRO_XOUT_H 0x43  // 陀螺仪数据寄存器
#define MPU6050_GYRO_XOUT_L 0x44  // 陀螺仪数据寄存器
#define MPU6050_GYRO_YOUT_H 0x45  // 陀螺仪数据寄存器
#define MPU6050_GYRO_YOUT_L 0x46  // 陀螺仪数据寄存器
#define MPU6050_GYRO_ZOUT_H 0x47  // 陀螺仪数据寄存器
#define MPU6050_GYRO_ZOUT_L 0x48  // 陀螺仪数据寄存器
#define MPU6050_PWR_MGMT_1 0x6B   // 电源管理寄存器，用于设备复位和时钟源设置
#define MPU6050_PWR_MGMT_2 0x6C   // 电源管理寄存器，用于设备睡眠模式控制
#define MPU6050_WHO_AM_I 0x75     // 设备标识寄存器

#endif
