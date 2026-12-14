#ifndef _TWAI_H_
#define _TWAI_H_

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "driver/twai.h"

// 协议依据：电机控制器通信协议-K2-20190723（CAN2.0B / J1939，250kbps，29位扩展帧）
// 多字节数据低字节先发（小端）

// 报文 ID
#define TWAI_ID_MOTOR_CMD     0x08C1EF21 // 电机控制命令（VCU -> MCU）
#define TWAI_ID_MOTOR_STATUS_1 0x0CFFC6EF // 电机状态信息1（MCU -> VCU/Meter）
#define TWAI_ID_MOTOR_STATUS_2 0x0CFFC7EF // 电机状态信息2（MCU -> VCU/Meter）

// 以下依据：BMS-仪表单元-数据协议表 sheet2
#define TWAI_ID_BMS_STATUS_1 0x18E31721 // BMS总状态（BMS -> 仪表单元）：总电压/总电流/SOC
#define TWAI_ID_BMS_STATUS_2 0x18E41721 // 电芯信息（BMS -> 仪表单元）：电芯温度/电芯电压
#define TWAI_ID_ACCEL        0x18E02117 // 加速度信息（仪表单元 -> VCU）：X/Y/Z 轴加速度
#define TWAI_ID_GYRO         0x18E12117 // 陀螺仪信息（仪表单元 -> VCU）：X/Y/Z 轴角速度
#define TWAI_ID_WHEEL_INFO   0x18E22117 // 轮速/转向/用电量信息（仪表单元 -> VCU）

// 报文类型枚举：用于区分收到的报文 ID 并分派到对应解析函数
typedef enum
{
    TWAI_MSG_MOTOR_CMD = 0,   // 0x08C1EF21 电机控制命令
    TWAI_MSG_MOTOR_STATUS_1,  // 0x0CFFC6EF 电机状态信息1
    TWAI_MSG_MOTOR_STATUS_2,  // 0x0CFFC7EF 电机状态信息2
    TWAI_MSG_BMS_STATUS_1,    // 0x18E31721 BMS总状态
    TWAI_MSG_BMS_STATUS_2,    // 0x18E41721 电芯信息
    TWAI_MSG_COUNT,
    TWAI_MSG_UNKNOWN = 0xFF
} TWAI_MsgType_t;

// 原始接收报文（TWAI_Receive_Message 的输出）
typedef struct
{
    uint32_t id;      // 报文 ID
    uint8_t data[8];  // 数据内容（最多 8 字节）
    uint8_t data_len; // 数据长度（DLC，0~8）
    bool extd;        // true = 扩展帧，false = 标准帧
    bool rtr;         // true = 远程帧，false = 数据帧
} TWAI_RxMessage_t;

// 0x08C1EF21 电机控制命令解析结果
typedef struct
{
    float speed_rpm;        // 转速值 rpm（0.5rpm/bit，偏移 -10000rpm）
    uint16_t torque_permil; // 转矩值 ‰（最大扭矩的千分之一，0~1000）
    bool free_mode;         // 控制模式 bit0：1 = 自由模式
    bool torque_mode;       // 控制模式 bit1：1 = 力矩模式
    bool speed_mode;        // 控制模式 bit2：1 = 速度模式
    bool brake_mode;        // 控制模式 bit3：1 = 制动模式
    bool zero_speed_lock;   // 控制模式 bit4：1 = 零速锁定
    bool fault_stop;        // 控制模式 bit7：1 = 系统故障，要求停机
    uint8_t gear;           // 档位：0 = 空挡，1 = 倒车挡，2 = 前进挡
    bool main_contactor;    // 主正接触器：0 = 断开，1 = 闭合
    float bus_voltage_v;    // 直流母线电压 V（0.1v/bit）
} TWAI_MotorCmd_t;

// 0x0CFFC6EF 电机状态信息1解析结果
typedef struct
{
    float speed_rpm;        // 转速值 rpm
    uint16_t torque_permil; // 转矩值 ‰
    bool free_mode;         // 控制模式 bit0：自由模式
    bool torque_mode;       // 控制模式 bit1：力矩模式
    bool speed_mode;        // 控制模式 bit2：速度模式
    bool brake_mode;        // 控制模式 bit3：制动模式
    bool zero_speed_lock;   // 控制模式 bit4：零速锁定
    bool fault_stop;        // 控制模式 bit7：系统故障，要求停机
    bool controller_ready;  // data[5] bit0：1 = 控制器就绪
    bool precharge_done;    // data[5] bit1：1 = 预充完成
    bool resolver_alarm;    // data[5] bit2：1 = 旋变报警
    bool overcurrent_alarm; // data[5] bit3：1 = 过流报警
    bool bus_overvolt;      // data[5] bit4：1 = 母线过压
    bool ctrl_power_alarm;  // data[5] bit5：1 = 控制电异常
    bool bus_undervolt;     // data[5] bit6：1 = 母线欠压
    bool power_limit_alarm; // data[5] bit7：1 = 功率限幅报警
    bool ctrl_temp_alarm;   // data[6] bit0：1 = 控制器温度报警
    bool motor_temp_alarm;  // data[6] bit1：1 = 电机温度报警
    bool selfcheck_ok;      // data[6] bit7：1 = 自检完成并正常
    uint8_t alarm_level;    // data[7] bit0-1 综合报警：0正常 1三级 2二级 3一级
} TWAI_MotorStatus1_t;

// 0x0CFFC7EF 电机状态信息2解析结果
typedef struct
{
    int16_t ctrl_temp_c;  // 控制器温度 ℃（1℃/bit，偏移 -50℃，范围 -50~200）
    int16_t motor_temp_c; // 电机温度 ℃
    float bus_voltage_v;  // 直流母线电压 V（0.1v/bit）
    float bus_current_a;  // 直流母线电流 A（0.1A/bit，偏移 -1600A）
    float ac_current_a;   // 交流电流有效值 A（0.1A/bit，偏移 -1600A）
} TWAI_MotorStatus2_t;

// 0x18E31721 BMS总状态解析结果（BMS -> 仪表单元）
typedef struct
{
    float total_voltage_v; // TS总电压 V（0.1V/bit，0~600V）
    float total_current_a; // TS总电流 A（0.1A/bit，偏移 -1000A，范围 -1000~1000A）
    float soc;             // SOC（0.01/bit，0~1.0，1.0 为满）
} TWAI_BmsStatus1_t;

// 0x18E41721 电芯信息解析结果（BMS -> 仪表单元）
typedef struct
{
    int8_t max_cell_temp_c;      // 最高电芯温度 ℃（1℃/bit，偏移 -40℃，范围 -40~100℃）
    int8_t min_cell_temp_c;      // 最低电芯温度 ℃
    uint16_t max_cell_voltage_mv; // 最大电芯电压 mV（1mV/bit，0~5000mV）
    uint16_t min_cell_voltage_mv; // 最小电芯电压 mV
} TWAI_BmsStatus2_t;

// 0x18E02117 加速度信息发送参数（仪表单元 -> VCU，量程 ±4g，8192LSB/g，偏移 -32768）
typedef struct
{
    float x_g; // X轴加速度 g
    float y_g; // Y轴加速度 g
    float z_g; // Z轴加速度 g
} TWAI_Accel_t;

// 0x18E12117 陀螺仪信息发送参数（仪表单元 -> VCU，量程 ±2000°/s，16.4LSB/(°/s)，偏移 -32768）
typedef struct
{
    float x_dps; // X轴角速度 °/s
    float y_dps; // Y轴角速度 °/s
    float z_dps; // Z轴角速度 °/s
} TWAI_Gyro_t;

// 0x18E22117 轮速/转向/用电量信息发送参数（仪表单元 -> VCU）
typedef struct
{
    uint8_t wheel_rf_kmh;  // 右前轮轮速 km/h（1km/h/bit，0~255）
    uint8_t wheel_lf_kmh;  // 左前轮轮速 km/h（1km/h/bit，0~255）
    float steer_angle_deg; // 转向角度 °（1°/bit，偏移 -180°，范围 -180~180°）
    float power_wh;        // 用电量 Wh（1Wh/bit，0~10000）
} TWAI_WheelInfo_t;

// 解析后的报文：按 type 选择 data 联合体中的对应结构体
typedef struct
{
    TWAI_MsgType_t type;
    union
    {
        TWAI_MotorCmd_t motor_cmd;         // TWAI_MSG_MOTOR_CMD
        TWAI_MotorStatus1_t status1;       // TWAI_MSG_MOTOR_STATUS_1
        TWAI_MotorStatus2_t status2;       // TWAI_MSG_MOTOR_STATUS_2
        TWAI_BmsStatus1_t bms_status1;     // TWAI_MSG_BMS_STATUS_1
        TWAI_BmsStatus2_t bms_status2;     // TWAI_MSG_BMS_STATUS_2
    } data;
} TWAI_Msg_t;

esp_err_t TWAI_Init(void);
void TWAI_Send_Message(uint32_t id, uint8_t *data, uint8_t data_len);
void TWAI_Send_Multi_Message(const TWAI_Accel_t *accel, const TWAI_Gyro_t *gyro, const TWAI_WheelInfo_t *wheel); // 一次性发送加速度/陀螺仪/轮速三条报文（仪表单元 -> VCU），指针为 NULL 时跳过该条
esp_err_t TWAI_Receive_Message(TWAI_Msg_t *out_msg, TickType_t timeout_ms); // 接收并解析(解析在函数内部完成，只收五个目标ID)；timeout_ms=0时排空整个队列(非目标ID丢弃、目标ID解析返回)，队列空返回ESP_ERR_TIMEOUT；timeout_ms>0时在窗口内等待一条目标ID
esp_err_t TWAI_Parse_Message(const TWAI_RxMessage_t *rx_msg, TWAI_Msg_t *out_msg); // 按 ID 分派解析（原始报文 -> 解析结果）

#endif
