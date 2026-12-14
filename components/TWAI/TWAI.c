#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "TWAI.h"

// TWAI驱动句柄：driver_install_v2返回，告警/恢复类接口需要
static twai_handle_t s_twai_handle = NULL;

// 告警/发送失败日志限频时间戳：总线异常时最多1s打印一次，避免刷屏UART0
static TickType_t s_last_twai_warn_tick = 0;

esp_err_t TWAI_Init(void)
{
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_20, GPIO_NUM_19, TWAI_MODE_NORMAL);
    g_config.rx_queue_len = 32; // 加大接收队列，任务繁忙时也能缓存更多报文（默认只有5条）
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_250KBITS();
    // 硬件滤波器保持全接收，五个目标 ID 在软件层精确过滤
    // (5个目标ID无共同位段，单/双硬件滤波器匹配不了任意5个ID，只能软件过滤)
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t ret = twai_driver_install_v2(&g_config, &t_config, &f_config, &s_twai_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE("TWAI", "driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // 使能总线告警：bus-off自动恢复 + 接收队列满/发送失败限频日志(见TWAI_Handle_Alerts)
    twai_reconfigure_alerts_v2(s_twai_handle,
                               TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
                                   TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_TX_FAILED,
                               NULL);

    ret = twai_start_v2(s_twai_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE("TWAI", "start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI("TWAI", "initialized 250kbps (TX=GPIO20, RX=GPIO19)");
    return ESP_OK;
}

void TWAI_Send_Message(uint32_t id, uint8_t *data, uint8_t data_len)
{
    if (s_twai_handle == NULL)
    {
        return; // 驱动未初始化成功，直接放弃(避免空句柄崩溃)
    }

    twai_message_t message = {
        .extd = 1,                   // 扩展帧格式
        .rtr = 0,                    // 数据帧
        .identifier = id,            // 传入的报文ID
        .data_length_code = data_len // 传入的数据长度
    };

    // 拷贝发送数据(限长8字节，防调用方传错长度越界)
    if (data != NULL && data_len > 0 && data_len <= 8)
    {
        memcpy(message.data, data, data_len);
    }

    // 发送超时10ms：总线无应答/bus-off时立即失败返回，不阻塞10ms发送节拍；
    // 失败限频打印(1s一次)，总线恢复后自动继续
    esp_err_t ret = twai_transmit_v2(s_twai_handle, &message, pdMS_TO_TICKS(10));
    if (ret != ESP_OK &&
        (xTaskGetTickCount() - s_last_twai_warn_tick) >= pdMS_TO_TICKS(1000))
    {
        s_last_twai_warn_tick = xTaskGetTickCount();
        ESP_LOGW("TWAI", "transmit 0x%lX failed: %s", (unsigned long)id, esp_err_to_name(ret));
    }
}

// 小端编码：有符号 16 位物理量 -> 两个总线字节
static inline void TWAI_Put_S16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

// 小端编码：无符号 16 位物理量 -> 两个总线字节
static inline void TWAI_Put_U16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

// 把浮点编码值截断到 int16 范围内，防止量程外数据溢出
static inline int16_t TWAI_Clamp_S16(float v)
{
    if (v > 32767.0f)
        return 32767;
    if (v < -32768.0f)
        return -32768;
    return (int16_t)v;
}

// 一次性发送三条"仪表单元 -> VCU"报文：加速度、陀螺仪、轮速/转向/用电量。
// 不修改原 TWAI_Send_Message，本函数负责按协议表 sheet2 编码后依次调用它发送；
// 某个参数为 NULL 时跳过对应报文。
void TWAI_Send_Multi_Message(const TWAI_Accel_t *accel, const TWAI_Gyro_t *gyro, const TWAI_WheelInfo_t *wheel)
{
    uint8_t data[8];

    // 0x18E02117 加速度：X/Y/Z 各 2B，int16，8192LSB/g，偏移 -32768（±4g）
    if (accel != NULL)
    {
        memset(data, 0, sizeof(data));
        TWAI_Put_S16(data + 0, TWAI_Clamp_S16(accel->x_g * 8192.0f));
        TWAI_Put_S16(data + 2, TWAI_Clamp_S16(accel->y_g * 8192.0f));
        TWAI_Put_S16(data + 4, TWAI_Clamp_S16(accel->z_g * 8192.0f));
        TWAI_Send_Message(TWAI_ID_ACCEL, data, 8);
    }

    // 0x18E12117 陀螺仪：X/Y/Z 各 2B，int16，16.4LSB/(°/s)，偏移 -32768（±2000°/s）
    if (gyro != NULL)
    {
        memset(data, 0, sizeof(data));
        TWAI_Put_S16(data + 0, TWAI_Clamp_S16(gyro->x_dps * 16.4f));
        TWAI_Put_S16(data + 2, TWAI_Clamp_S16(gyro->y_dps * 16.4f));
        TWAI_Put_S16(data + 4, TWAI_Clamp_S16(gyro->z_dps * 16.4f));
        TWAI_Send_Message(TWAI_ID_GYRO, data, 8);
    }

    // 0x18E22117 轮速/转向/用电量
    if (wheel != NULL)
    {
        memset(data, 0, sizeof(data));
        data[0] = wheel->wheel_rf_kmh; // 右前轮轮速：1km/h/bit，0~255
        data[1] = wheel->wheel_lf_kmh; // 左前轮轮速：1km/h/bit，0~255

        // 转向角度：1°/bit，偏移 -180°（先限幅到协议范围再编码，编码值 = 角度 + 180）
        float steer = wheel->steer_angle_deg;
        if (steer > 180.0f)
        {
            steer = 180.0f;
        }
        else if (steer < -180.0f)
        {
            steer = -180.0f;
        }
        TWAI_Put_U16(data + 2, (uint16_t)(steer + 180.0f));

        // 用电量：1Wh/bit，0~10000
        float power = wheel->power_wh;
        if (power > 10000.0f)
        {
            power = 10000.0f;
        }
        else if (power < 0.0f)
        {
            power = 0.0f;
        }
        TWAI_Put_U16(data + 4, (uint16_t)power);

        TWAI_Send_Message(TWAI_ID_WHEEL_INFO, data, 8);
    }
}

// 总线告警处理：每个收发周期调用一次
// bus-off后发起恢复，恢复完成后重新start回到运行态；
// 接收队列满/发送失败只限频打印(1s一次)，避免异常期间刷屏UART0
static void TWAI_Handle_Alerts(void)
{
    if (s_twai_handle == NULL)
    {
        return;
    }
    uint32_t alerts = 0;
    if (twai_read_alerts_v2(s_twai_handle, &alerts, 0) != ESP_OK)
    {
        return; // 无告警
    }

    if (alerts & TWAI_ALERT_BUS_OFF)
    {
        ESP_LOGW("TWAI", "bus-off detected, initiating recovery");
        twai_initiate_recovery_v2(s_twai_handle);
    }
    if (alerts & TWAI_ALERT_BUS_RECOVERED)
    {
        ESP_LOGI("TWAI", "bus recovered, restarting");
        twai_start_v2(s_twai_handle); // 恢复完成后需重新start才回到运行态
    }

    if ((alerts & (TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_TX_FAILED)) &&
        (xTaskGetTickCount() - s_last_twai_warn_tick) >= pdMS_TO_TICKS(1000))
    {
        s_last_twai_warn_tick = xTaskGetTickCount();
        ESP_LOGW("TWAI", "rx queue full=%d, tx failed=%d",
                 (alerts & TWAI_ALERT_RX_QUEUE_FULL) ? 1 : 0,
                 (alerts & TWAI_ALERT_TX_FAILED) ? 1 : 0);
    }
}

esp_err_t TWAI_Receive_Message(TWAI_Msg_t *out_msg, TickType_t timeout_ms)
{
    twai_message_t message;
    if (out_msg == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_twai_handle == NULL)
    {
        return ESP_ERR_INVALID_STATE; // 驱动未初始化成功
    }

    // 先处理总线告警(bus-off恢复等)，保证接收路径每个周期都会执行
    TWAI_Handle_Alerts();

    // timeout_ms=0(非阻塞排空模式)：把当前队列全部排空——目标ID解析返回ESP_OK，
    // 非目标ID直接丢弃并继续，直到队列空返回ESP_ERR_TIMEOUT；
    // 这样即使队列头被总线上其他报文占据，排在后面的目标报文也不会被堵住
    // (旧实现每调用一次最多丢弃1条非目标报文，队列会被其他ECU的报文填满)
    // timeout_ms>0(等待模式)：在窗口内等待一条目标ID报文，非目标ID丢弃后继续等
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    for (;;)
    {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = (now < deadline) ? (deadline - now) : 0;
        esp_err_t ret = twai_receive_v2(s_twai_handle, &message, wait);
        if (ret != ESP_OK)
        {
            return ret; // 队列空(超时)或接收失败
        }

        if (message.identifier == TWAI_ID_MOTOR_CMD ||
            message.identifier == TWAI_ID_MOTOR_STATUS_1 ||
            message.identifier == TWAI_ID_MOTOR_STATUS_2 ||
            message.identifier == TWAI_ID_BMS_STATUS_1 ||
            message.identifier == TWAI_ID_BMS_STATUS_2)
        {
            break; // 命中目标 ID，跳出循环
        }

        // 非目标ID：排空模式下丢弃并继续(不返回)，等待模式下继续等剩余时间
        if (wait == 0 && timeout_ms == 0)
        {
            continue; // 纯排空：直到队列空，由twai_receive返回超时结束
        }
        if (wait == 0)
        {
            // 等待模式：时间预算已用完且本帧不是目标ID
            return ESP_ERR_TIMEOUT;
        }
    }

    // 把收到的报文组装成原始结构
    TWAI_RxMessage_t rx_msg = {
        .id = message.identifier,
        .data_len = message.data_length_code,
        .extd = message.extd,
        .rtr = message.rtr,
    };
    memcpy(rx_msg.data, message.data, message.data_length_code);

    // 解析在函数内部完成，直接返回解析结果
    return TWAI_Parse_Message(&rx_msg, out_msg);
}

// 小端解析：协议规定多字节数据"低字节先发，高字节后发"，
// 即 value = data[i] | (data[i+1] << 8)
// 例：转速 21000 = 0x5208，总线字节为 [0x08, 0x52]
static inline uint16_t TWAI_LE16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

// 根据报文 ID 得到类型枚举
static TWAI_MsgType_t TWAI_Get_Msg_Type(uint32_t id)
{
    switch (id)
    {
    case TWAI_ID_MOTOR_CMD:
        return TWAI_MSG_MOTOR_CMD;
    case TWAI_ID_MOTOR_STATUS_1:
        return TWAI_MSG_MOTOR_STATUS_1;
    case TWAI_ID_MOTOR_STATUS_2:
        return TWAI_MSG_MOTOR_STATUS_2;
    case TWAI_ID_BMS_STATUS_1:
        return TWAI_MSG_BMS_STATUS_1;
    case TWAI_ID_BMS_STATUS_2:
        return TWAI_MSG_BMS_STATUS_2;
    default:
        return TWAI_MSG_UNKNOWN;
    }
}

// 0x08C1EF21 电机控制命令（8 字节）
static void TWAI_Parse_MotorCmd(const uint8_t *d, TWAI_MotorCmd_t *cmd)
{
    cmd->speed_rpm = TWAI_LE16(d + 0) * 0.5f - 10000.0f; // 转速：0.5rpm/bit，偏移 -10000rpm
    cmd->torque_permil = TWAI_LE16(d + 2);               // 转矩：1‰/bit，无偏移
    cmd->free_mode = d[4] & 0x01;                        // bit0 自由模式
    cmd->torque_mode = d[4] & 0x02;                      // bit1 力矩模式
    cmd->speed_mode = d[4] & 0x04;                       // bit2 速度模式
    cmd->brake_mode = d[4] & 0x08;                       // bit3 制动模式
    cmd->zero_speed_lock = d[4] & 0x10;                  // bit4 零速锁定
    cmd->fault_stop = d[4] & 0x80;                       // bit7 系统故障，要求停机（bit5/6 预留）
    cmd->gear = d[5] & 0x03;                             // bit0-1 档位：0空挡 1倒车 2前进
    cmd->main_contactor = d[5] & 0x08;                   // bit3 主正接触器：1闭合
    cmd->bus_voltage_v = TWAI_LE16(d + 6) * 0.1f;        // 直流母线电压：0.1v/bit
}

// 0x0CFFC6EF 电机状态信息1（8 字节）
static void TWAI_Parse_Status1(const uint8_t *d, TWAI_MotorStatus1_t *st)
{
    st->speed_rpm = TWAI_LE16(d + 0) * 0.5f - 10000.0f;
    st->torque_permil = TWAI_LE16(d + 2);
    st->free_mode = d[4] & 0x01;
    st->torque_mode = d[4] & 0x02;
    st->speed_mode = d[4] & 0x04;
    st->brake_mode = d[4] & 0x08;
    st->zero_speed_lock = d[4] & 0x10;
    st->fault_stop = d[4] & 0x80;
    st->controller_ready = d[5] & 0x01;  // bit0 控制器就绪
    st->precharge_done = d[5] & 0x02;    // bit1 预充完成
    st->resolver_alarm = d[5] & 0x04;    // bit2 旋变报警
    st->overcurrent_alarm = d[5] & 0x08; // bit3 过流报警
    st->bus_overvolt = d[5] & 0x10;      // bit4 母线过压
    st->ctrl_power_alarm = d[5] & 0x20;  // bit5 控制电异常
    st->bus_undervolt = d[5] & 0x40;     // bit6 母线欠压
    st->power_limit_alarm = d[5] & 0x80; // bit7 功率限幅报警
    st->ctrl_temp_alarm = d[6] & 0x01;   // bit0 控制器温度报警
    st->motor_temp_alarm = d[6] & 0x02;  // bit1 电机温度报警（bit2-6 预留）
    st->selfcheck_ok = d[6] & 0x80;      // bit7 自检完成并正常
    st->alarm_level = d[7] & 0x03;       // bit0-1 综合报警：0正常 1三级 2二级 3一级
}

// 0x0CFFC7EF 电机状态信息2（8 字节）
static void TWAI_Parse_Status2(const uint8_t *d, TWAI_MotorStatus2_t *st)
{
    st->ctrl_temp_c = (int16_t)d[0] - 50;                  // 控制器温度：1℃/bit，偏移 -50℃
    st->motor_temp_c = (int16_t)d[1] - 50;                 // 电机温度
    st->bus_voltage_v = TWAI_LE16(d + 2) * 0.1f;           // 直流母线电压：0.1v/bit
    st->bus_current_a = TWAI_LE16(d + 4) * 0.1f - 1600.0f; // 直流母线电流：0.1A/bit，偏移 -1600A
    st->ac_current_a = TWAI_LE16(d + 6) * 0.1f - 1600.0f;  // 交流电流有效值：0.1A/bit，偏移 -1600A
}

// 0x18E31721 BMS总状态（8 字节）
static void TWAI_Parse_BmsStatus1(const uint8_t *d, TWAI_BmsStatus1_t *st)
{
    st->total_voltage_v = TWAI_LE16(d + 0) * 0.1f;           // TS总电压：0.1V/bit，0~600V
    st->total_current_a = TWAI_LE16(d + 2) * 0.1f - 1000.0f; // TS总电流：0.1A/bit，偏移 -1000A
    st->soc = d[4] * 0.01f;                                  // SOC：0.01/bit，0~1.0
}

// 0x18E41721 电芯信息（8 字节）
static void TWAI_Parse_BmsStatus2(const uint8_t *d, TWAI_BmsStatus2_t *st)
{
    st->max_cell_temp_c = (int8_t)d[0] - 40;    // 最高电芯温度：1℃/bit，偏移 -40℃
    st->min_cell_temp_c = (int8_t)d[1] - 40;    // 最低电芯温度：1℃/bit，偏移 -40℃
    st->max_cell_voltage_mv = TWAI_LE16(d + 2); // 最大电芯电压：1mV/bit，0~5000mV
    st->min_cell_voltage_mv = TWAI_LE16(d + 4); // 最小电芯电压：1mV/bit，0~5000mV
}

// 按报文 ID 分派到对应的解析函数，结果存入结构体
esp_err_t TWAI_Parse_Message(const TWAI_RxMessage_t *rx_msg, TWAI_Msg_t *out_msg)
{
    if (rx_msg == NULL || out_msg == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (rx_msg->data_len < 8)
    {
        return ESP_ERR_INVALID_SIZE; // 协议规定数据长度固定为 8 字节
    }

    memset(out_msg, 0, sizeof(*out_msg));
    out_msg->type = TWAI_Get_Msg_Type(rx_msg->id);

    switch (out_msg->type)
    {
    case TWAI_MSG_MOTOR_CMD:
        TWAI_Parse_MotorCmd(rx_msg->data, &out_msg->data.motor_cmd);
        break;
    case TWAI_MSG_MOTOR_STATUS_1:
        TWAI_Parse_Status1(rx_msg->data, &out_msg->data.status1);
        break;
    case TWAI_MSG_MOTOR_STATUS_2:
        TWAI_Parse_Status2(rx_msg->data, &out_msg->data.status2);
        break;
    case TWAI_MSG_BMS_STATUS_1:
        TWAI_Parse_BmsStatus1(rx_msg->data, &out_msg->data.bms_status1);
        break;
    case TWAI_MSG_BMS_STATUS_2:
        TWAI_Parse_BmsStatus2(rx_msg->data, &out_msg->data.bms_status2);
        break;
    default:
        out_msg->type = TWAI_MSG_UNKNOWN;
        return ESP_ERR_NOT_FOUND; // 未知 ID
    }

    return ESP_OK;
}
