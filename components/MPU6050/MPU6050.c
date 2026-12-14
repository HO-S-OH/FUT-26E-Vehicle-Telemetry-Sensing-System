#include <math.h>
#include <string.h>
#include "MPU6050.h"
#include "esp_log.h"
#include "esp_timer.h"

#define MPU6050_ADDR 0x68

// 物理量换算系数(由MPU6050_config设置的量程决定，与TWAI协议量程一致)：
// ACCEL_CONFIG=0x08 -> ±4g量程，8192 LSB/g
// GYRO_CONFIG=0x18  -> ±2000°/s量程，16.4 LSB/(°/s)
#define MPU6050_ACCEL_LSB_PER_G 8192.0f
#define MPU6050_GYRO_LSB_PER_DPS 16.4f

#define ATT_BIAS_SAMPLES 500 // 上电静止标零采样数(500次×10ms=5s)：采样越长零偏平均越准，残余漂移越小

// ---------- 姿态卡尔曼参数：陀螺仪为主，加速度计修正 ----------
// R_ACCEL 是加速度角度测量的方差(deg²)，越大越不信加速度计。原来2500修正太慢：
// 0.3°/s的残余零偏要十几秒才拉回，在±2°的姿态表上看着就是持续漂移("太飘")。
// 现改为400(加速度权重提高6.25倍)：同样的0.3°/s零偏约2~3s拉回，静止残余
// 误差从约1°降到0.1~0.2°。Q_BIAS同步从0.003提到0.02，让零偏估计跟得更快。
// 代价是持续加减速/过弯时，车加速度会污染加速度计测到的"重力方向"，靠下面
// 两道门限屏蔽：ACCEL_GATE 用"当前模长/上电静止模长"的相对偏差判断，低通后
// >2%(约0.2g以上)的急加速、急刹、大侧向G跳过修正；ACCEL_HARD_GATE 是瞬时
// 硬门限，偏差>10%(约0.45g)时立刻跳过——不等0.5s低通反应过来，防止刚打方向/
// 刚踩刹车的瞬间把假角度吃进去。用静止模长做基准还能消掉加速度计量程的尺度误差。
// 该偏差先做0.5s低通再比较：发动机/路面振动是高频零均值，低通后接近0，不会把
// 加速度修正整段屏蔽；持续的加减速/侧向G低通后仍然超门限，照常跳过。
// BIAS_CLAMP 是卡尔曼残余零偏估计的限幅：温漂后残余零偏可能超过0.2°/s，限幅太小
// 会让滤波器"想跟却跟不上"，放到0.5°/s；真正的零偏主要由ZUPT在静止时直接重估。
#define ATT_KF_Q_ANGLE 0.001f   // 角度过程噪声(deg²/s)
#define ATT_KF_Q_BIAS 0.02f     // 零偏过程噪声((deg/s)²/s)：越大零偏跟随越快(原0.003)
#define ATT_KF_R_ACCEL 400.0f   // 加速度角度测量噪声(deg²)：越小加速度修正越强(原2500)
#define ATT_KF_BIAS_CLAMP 0.5f  // 零偏估计限幅(°/s)：防止长时间加速/过弯把假角度学成零偏
#define ATT_KF_ACCEL_GATE 0.02f // 低通后的模长相对偏差超过2%(≈0.2g)时跳过加速度修正
#define ATT_KF_ACCEL_HARD_GATE 0.10f // 瞬时模长偏差超过10%(≈0.45g)立即跳过(机动瞬间)
#define ATT_KF_ACCEL_GATE_TAU_S 0.5f // 模长偏差低通时间常数(s)：滤振动、保留持续加速度

// ---------- 静止零偏自学习(ZUPT) ----------
// 三轴角速度连续2s都小于3°/s，就认为车没有转动，把这段原始角速度均值当作新零偏。
// 单次门限放到3°/s是为了容忍发动机/路面振动尖峰，不再因为偶尔一个尖峰就重新计时；
// 窗口内再用标准差判断是否真的静止。车辆匀速/直线加减速时横滚、俯仰角速度同样
// 接近0，且车辆加速度不会影响陀螺仪读数，所以学到的仍是真实零偏。偏航轴(gz)
// 另外要求均值<1°/s，避免把稳态转弯的偏航角速度学成零偏(横滚/俯仰不会稳态转动)。
// 更新零偏后同时把卡尔曼残余零偏清零(总零偏已包含它)，避免重复扣除。
#define ATT_ZUPT_GYRO_DPS 3.0f  // 三轴角速度都小于该值才计入静止样本(°/s)
#define ATT_ZUPT_SAMPLES 200    // 连续200次(×10ms=2s)静止才更新零偏
#define ATT_ZUPT_STD_DPS 0.5f   // 样本标准差超过该值认为期间有转动，丢弃该轴本次学习
#define ATT_ZUPT_GZ_MEAN_DPS 1.0f // gz均值超过该值视为稳态转弯，不更新偏航零偏

#define RAD_TO_DEG (180.0f / 3.14159265f)
#define DEG_TO_RAD (3.14159265f / 180.0f)

extern i2c_master_bus_handle_t i2c_bus_handle;
static i2c_master_dev_handle_t MPU6050_dev_handle = NULL;

// ---------- I2C读取调试输出 ----------
// 总开关：0=关闭，1=打开读写日志(10Hz打印一次原始数据)
// 当前关闭：调试串口让给AS5600角度输出
#define IIC_DEBUG_PRINT_ENABLE 0
// 打印节流：每N次读取打印1条，1表示每次读都打印。
// MPU6050_Task按100Hz读取，115200波特率下单条日志约130字节、
// 100Hz全打印约13KB/s，会挤满串口并拖慢10ms任务周期(连带影响TWAI/SD)，
// 所以默认每10次打印1条(≈10Hz)。需要逐次观察时把下面改成1。
#define IIC_DEBUG_PRINT_EVERY_N 10

static uint32_t s_dbg_read_cnt = 0;

static bool MPU6050_Dbg_Should_Print(void)
{
    if (!IIC_DEBUG_PRINT_ENABLE)
    {
        return false;
    }
    if (IIC_DEBUG_PRINT_EVERY_N <= 1)
    {
        return true;
    }
    return (++s_dbg_read_cnt % IIC_DEBUG_PRINT_EVERY_N) == 0;
}

// 组件内部数据缓存：MPU6050_Update每10ms更新，供MPU6050_Task/TyreSpeed_Task读取
static float s_ax_g = 0.0f, s_ay_g = 0.0f, s_az_g = 0.0f; // 加速度(g)
static float s_gx_dps = 0.0f, s_gy_dps = 0.0f, s_gz_dps = 0.0f; // 角速度(°/s，已去零偏)
static float s_roll_deg = 0.0f, s_pitch_deg = 0.0f; // 姿态角(卡尔曼滤波输出，相对上电标定0点)
static float s_ax_ms2 = 0.0f;   // 纵向加速度(m/s²，已用俯仰角补偿重力分量)
static bool s_ready = false;    // 标零完成、数据有效

// 姿态卡尔曼状态(横滚/俯仰各一套)：残余零偏(°/s) + 2x2协方差
// 角度状态直接复用 s_roll_deg / s_pitch_deg，标零结束后从0°开始
static float s_kf_roll_bias = 0.0f, s_kf_pitch_bias = 0.0f;
static float s_kf_roll_P[2][2] = {{1.0f, 0.0f}, {0.0f, 1.0f}};
static float s_kf_pitch_P[2][2] = {{1.0f, 0.0f}, {0.0f, 1.0f}};

// 陀螺仪零偏(上电静止标零)：静止时陀螺仪输出应为0，实际有几十LSB的温漂零偏，
// 不去掉的话姿态角会以 °/s 量级持续漂移
static float s_bias_gx = 0.0f, s_bias_gy = 0.0f, s_bias_gz = 0.0f;
static int64_t s_bias_sum_x = 0, s_bias_sum_y = 0, s_bias_sum_z = 0;
static int s_bias_samples = 0;
// 姿态0点偏移(上电静止标零)：芯片安装角度差(安装倾斜)，标零结束以静止姿态为0°基准，
// 之后横滚/俯仰都输出相对车身的角；纵向加速度扣重力时用"相对角+偏移"还原绝对俯仰
static float s_att_off_roll = 0.0f, s_att_off_pitch = 0.0f;
static float s_att_sum_roll = 0.0f, s_att_sum_pitch = 0.0f;
// 加速度计零偏(上电静止标零)：芯片/安装带来的固定偏置。标零后水平静止时
// 输出 ax≈0、ay≈0、az≈+1g(保留重力)，TJC/HC-12不再看到固定偏置。
// s_ax_ms2(纵向加速度)仍用原始ax+俯仰角扣重力，不受此偏移影响。
static float s_acc_off_x = 0.0f, s_acc_off_y = 0.0f, s_acc_off_z = 0.0f;
static float s_acc_sum_x = 0.0f, s_acc_sum_y = 0.0f, s_acc_sum_z = 0.0f;
// 上电静止时的加速度模长基准(≈1g)：卡尔曼门限用它做归一化，消掉量程尺度误差
static float s_acc_norm_sum = 0.0f;
static float s_acc_norm_rest = 1.0f;
static float s_acc_norm_dev_lp = 0.0f; // 模长相对偏差的低通值(滤掉振动)

// 安装倾角补偿矩阵(粗轴映射后的机械坐标系 -> 车身坐标系)：
// 上电静止标零时由平均重力方向算出，把重力方向旋转到车身+Z。
// 解决板子没放平(如沿Y轴前倾)时前进加速度漏到另一个轴的问题。
// 水平面内的安装角度仍由MPU6050.h的XY_SWAP/SIGN处理，本矩阵只修正剩余倾角
// (绕水平轴旋转，不引入绕竖直轴的转动)。未标定前为单位矩阵，输出即粗轴映射结果。
static float s_mount_R[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
static bool s_mount_R_valid = false;

// ZUPT静止零偏自学习：连续静止样本的原始角速度累加(均值/方差)
static int s_zupt_count = 0;
static int64_t s_zupt_sum_x = 0, s_zupt_sum_y = 0, s_zupt_sum_z = 0;
static int64_t s_zupt_sq_x = 0, s_zupt_sq_y = 0, s_zupt_sq_z = 0;
static uint32_t s_zupt_log_cnt = 0;

// 上电标定前10组原始样本(供MPU6050_Task写入SD卡，便于检查上电时是否静止)
static MPU6050_CalibSample_t s_calib_log[MPU6050_CALIB_LOG_SAMPLES];
static uint8_t s_calib_log_count = 0;
static portMUX_TYPE s_calib_log_lock = portMUX_INITIALIZER_UNLOCKED;

static int64_t s_last_time_us = 0;
static bool s_read_fail_logged = false;

// 初始化I2C和MPU6050
esp_err_t MPU6050_Init(void) // 定义SDA与SCL的GPIO口
{
    i2c_device_config_t dev_config =
        {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MPU6050_ADDR,
            .scl_speed_hz = 100000, // 时钟频率100KHz
        };

    return i2c_master_bus_add_device(i2c_bus_handle, &dev_config, &MPU6050_dev_handle);
}

esp_err_t MPU6050_Writer_word(uint8_t reg, uint8_t data) // reg是读取相应寄存器的地址
{
    uint8_t write_buf[2];
    write_buf[0] = reg;
    write_buf[1] = data;
    esp_err_t err = i2c_master_transmit(MPU6050_dev_handle, write_buf, 2, 500); // 输出1字节
    if (err != ESP_OK)
    {
        ESP_LOGE("MPU6050", "write reg=0x%02X data=0x%02X failed: %s", reg, data, esp_err_to_name(err));
    }
    else
    {
#if IIC_DEBUG_PRINT_ENABLE
        ESP_LOGI("MPU6050", "write reg=0x%02X data=0x%02X", reg, data);
#endif
    }
    return err;
}

esp_err_t MPU6050_Read_word(uint8_t reg, uint8_t *data) // reg是读取相应寄存器的地址，data是得到的数据，给个地址即可
{
    uint8_t addr[1];
    addr[0] = reg;
    esp_err_t err = i2c_master_transmit_receive(MPU6050_dev_handle, addr, 1, (uint8_t *)data, 1, 500); // 读取2字节
    if (err != ESP_OK)
    {
        ESP_LOGE("MPU6050", "read reg=0x%02X failed: %s", reg, esp_err_to_name(err));
    }
    else
    {
#if IIC_DEBUG_PRINT_ENABLE
        ESP_LOGI("MPU6050", "read reg=0x%02X -> 0x%02X", reg, *data);
#endif
    }
    return err;
}

// 从reg开始连续读len个字节：一次I2C事务读完(替代逐寄存器读，100kHz下12次单读约5ms，突发读约0.7ms)
static esp_err_t MPU6050_Read_Burst(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return i2c_master_transmit_receive(MPU6050_dev_handle, &reg, 1, buf, len, 500);
}

esp_err_t MPU6050_config(void)
{
    // 寄存器配置表{寄存器, 值}：
    // PWR_MGMT_1=0x01: 退出睡眠，时钟源选PLL X轴陀螺仪
    // PWR_MGMT_2=0x00: 三轴加速度计/陀螺仪全部工作
    // SMPLRT_DIV=0x09: 采样率 = 1kHz/(1+9) = 100Hz
    // CONFIG=0x03: DLPF=3，加速度计/陀螺仪带宽约44Hz(原0x06带宽仅5Hz，对赛车动态太慢)
    // GYRO_CONFIG=0x18: 陀螺仪量程±2000°/s(FS_SEL=3，与TWAI协议量程一致)
    // ACCEL_CONFIG=0x08: 加速度计量程±4g(AFS_SEL=1，与TWAI协议量程一致)
    static const uint8_t regs[] = {MPU6050_PWR_MGMT_1, MPU6050_PWR_MGMT_2, MPU6050_SMPLRT_DIV,
                                   MPU6050_CONFIG, MPU6050_GYRO_CONFIG, MPU6050_ACCEL_CONFIG};
    static const uint8_t vals[] = {0x01, 0x00, 0x09, 0x03, 0x18, 0x08};
    esp_err_t ret = ESP_OK;

    for (size_t i = 0; i < sizeof(regs); i++)
    {
        // 限次重试：芯片未接/焊接不良时不再像旧代码那样无限阻塞app_main
        int tries = 0;
        do
        {
            ret = MPU6050_Writer_word(regs[i], vals[i]);
            if (ret != ESP_OK)
            {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        } while (ret != ESP_OK && ++tries < 10);
        if (ret != ESP_OK)
        {
            ESP_LOGE("MPU6050", "config reg 0x%02X failed, chip not connected?", regs[i]);
            return ret;
        }
    }
    return ret;
}

void MPU6050_Read_Ifo(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                      int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
    uint8_t buf[14];
    if (MPU6050_Read_Burst(MPU6050_ACCEL_XOUT_H, buf, 14) != ESP_OK)
    {
        return; // 读失败保持输出不变(兼容旧接口)
    }
    *AccX = (int16_t)((buf[0] << 8) | buf[1]);
    *AccY = (int16_t)((buf[2] << 8) | buf[3]);
    *AccZ = (int16_t)((buf[4] << 8) | buf[5]);
    // buf[6]/buf[7]是温度寄存器，跳过
    *GyroX = (int16_t)((buf[8] << 8) | buf[9]);
    *GyroY = (int16_t)((buf[10] << 8) | buf[11]);
    *GyroZ = (int16_t)((buf[12] << 8) | buf[13]);
}

// 应用安装倾角补偿矩阵：机械坐标系(x,y,z) -> 车身坐标系(out_*)。
// 加速度和角速度共用同一个矩阵(正交旋转，不改变模长)。
static void Mount_Apply(float x, float y, float z,
                        float *out_x, float *out_y, float *out_z)
{
    *out_x = s_mount_R[0][0] * x + s_mount_R[0][1] * y + s_mount_R[0][2] * z;
    *out_y = s_mount_R[1][0] * x + s_mount_R[1][1] * y + s_mount_R[1][2] * z;
    *out_z = s_mount_R[2][0] * x + s_mount_R[2][1] * y + s_mount_R[2][2] * z;
}

// 由静止平均重力矢量构造安装倾角补偿矩阵：
// 求把单位向量 u=(ax,ay,az)/|a| 旋转到车身+Z的最短弧旋转(轴 = u×ẑ，
// 角 = acos(u·ẑ))。这样只绕水平轴旋转，水平面内已有的方向(由XY_SWAP/SIGN
// 保证的车头方向)不会被转走；板子沿任意水平轴倾斜都能一次补偿。
// 模长明显不是1g(传感器没接好/上电时车在剧烈晃动)时保持单位矩阵，不学错误倾角。
static void Mount_Tilt_Calc(float ax, float ay, float az)
{
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm < 0.5f || norm > 2.0f)
    {
        ESP_LOGW("MPU6050", "mount tilt skipped: accel norm %.3f g abnormal", norm);
        s_mount_R[0][0] = 1.0f; s_mount_R[0][1] = 0.0f; s_mount_R[0][2] = 0.0f;
        s_mount_R[1][0] = 0.0f; s_mount_R[1][1] = 1.0f; s_mount_R[1][2] = 0.0f;
        s_mount_R[2][0] = 0.0f; s_mount_R[2][1] = 0.0f; s_mount_R[2][2] = 1.0f;
        s_mount_R_valid = false;
        return;
    }

    float ux = ax / norm, uy = ay / norm, uz = az / norm;

    // 重力本来就在车身+Z方向：无需补偿(避免acos(1)附近数值抖动)
    if (uz > 0.99995f)
    {
        s_mount_R[0][0] = 1.0f; s_mount_R[0][1] = 0.0f; s_mount_R[0][2] = 0.0f;
        s_mount_R[1][0] = 0.0f; s_mount_R[1][1] = 1.0f; s_mount_R[1][2] = 0.0f;
        s_mount_R[2][0] = 0.0f; s_mount_R[2][1] = 0.0f; s_mount_R[2][2] = 1.0f;
        s_mount_R_valid = true;
        ESP_LOGI("MPU6050", "mount tilt auto-calibrated: roll 0.00 deg, pitch 0.00 deg (level)");
        return;
    }

    // 重力朝下(板子倒装且粗轴映射没对上)：退化情况，绕X轴转180°保证Z朝上，
    // 水平方向无法从重力判断，需要检查XY_SWAP/SIGN
    if (uz < -0.99995f)
    {
        s_mount_R[0][0] = 1.0f; s_mount_R[0][1] = 0.0f; s_mount_R[0][2] = 0.0f;
        s_mount_R[1][0] = 0.0f; s_mount_R[1][1] = -1.0f; s_mount_R[1][2] = 0.0f;
        s_mount_R[2][0] = 0.0f; s_mount_R[2][1] = 0.0f; s_mount_R[2][2] = -1.0f;
        s_mount_R_valid = true;
        ESP_LOGW("MPU6050", "mount tilt: gravity points -Z, check XY_SWAP/SIGN");
        return;
    }

    // 旋转轴 k = u × ẑ = (uy, -ux, 0)，单位化后 kz=0；
    // 罗德里格斯公式 R = I + sinα[k]× + (1-cosα)[k]×²
    float k_len = sqrtf(ux * ux + uy * uy); // sinα (α为u与+Z的夹角)
    float kx = uy / k_len;
    float ky = -ux / k_len;
    float c = uz;         // cosα
    float s = k_len;      // sinα
    float one_c = 1.0f - c;

    s_mount_R[0][0] = c + kx * kx * one_c;
    s_mount_R[0][1] = kx * ky * one_c;
    s_mount_R[0][2] = ky * s;
    s_mount_R[1][0] = ky * kx * one_c;
    s_mount_R[1][1] = c + ky * ky * one_c;
    s_mount_R[1][2] = -kx * s;
    s_mount_R[2][0] = -ky * s;
    s_mount_R[2][1] = kx * s;
    s_mount_R[2][2] = c;
    s_mount_R_valid = true;

    // 打日志用的安装倾角(相对机械坐标系，正负号与姿态角定义一致)
    ESP_LOGI("MPU6050", "mount tilt auto-calibrated: roll %.2f deg, pitch %.2f deg",
             atan2f(ay, az) * RAD_TO_DEG,
             atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG);
}

// 单轴姿态卡尔曼：陀螺仪积分做预测，加速度角度做低权重测量。
// 状态[角度(deg), 残余零偏(deg/s)]；R_ACCEL很大 => 加速度只缓慢拉回漂移，
// 推车/加减速的短时假角度不会被迅速跟随。
static void Attitude_KF_Update(float gyro_dps, float accel_deg, bool accel_ok,
                               float dt, float *angle_deg, float *bias_dps, float P[2][2])
{
    // 预测步：用陀螺仪(减去滤波估计的残余零偏)推进角度
    *angle_deg += (gyro_dps - *bias_dps) * dt;
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + ATT_KF_Q_ANGLE);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += ATT_KF_Q_BIAS * dt;

    // 急加减速/大侧向G时加速度方向被车辆加速度污染，直接跳过测量步
    if (!accel_ok)
    {
        return;
    }

    // 测量步：加速度角度(已扣上电0点)
    float S = P[0][0] + ATT_KF_R_ACCEL;
    if (S <= 0.0f)
    {
        return;
    }
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;
    float y = accel_deg - *angle_deg;
    *angle_deg += K0 * y;
    *bias_dps += K1 * y;

    // 零偏限幅：真实残余零偏在标零后很小，超过限幅的值多半是假加速度，不能学进去
    if (*bias_dps > ATT_KF_BIAS_CLAMP)
    {
        *bias_dps = ATT_KF_BIAS_CLAMP;
    }
    else if (*bias_dps < -ATT_KF_BIAS_CLAMP)
    {
        *bias_dps = -ATT_KF_BIAS_CLAMP;
    }

    float P00 = P[0][0];
    float P01 = P[0][1];
    P[0][0] -= K0 * P00;
    P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00;
    P[1][1] -= K1 * P01;
}

// 姿态解算主函数：读原始数据 -> 物理量换算 -> 卡尔曼滤波 -> 更新缓存
void MPU6050_Update(void)
{
    uint8_t buf[14];
    if (MPU6050_Read_Burst(MPU6050_ACCEL_XOUT_H, buf, 14) != ESP_OK)
    {
        if (!s_read_fail_logged)
        {
            ESP_LOGW("MPU6050", "read failed, chip not connected? (log once)");
            s_read_fail_logged = true;
        }
        return;
    }

    int16_t ax_raw = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay_raw = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az_raw = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t gx_raw = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gy_raw = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gz_raw = (int16_t)((buf[12] << 8) | buf[13]);

    // ---------- 安装方向变换：芯片坐标 -> 车身坐标(配置见MPU6050.h) ----------
    // 必须放在陀螺仪标零累加之前：标零和后续换算都用同一套(已变换)坐标系，
    // 姿态角/纵向加速度/TWAI/SD/轮速滤波等下游输出自动全部跟随
#if MPU6050_XY_SWAP
    {
        int16_t tmp = ax_raw;
        ax_raw = ay_raw;
        ay_raw = tmp;
        tmp = gx_raw;
        gx_raw = gy_raw;
        gy_raw = tmp;
    }
#endif
    ax_raw = (int16_t)(ax_raw * MPU6050_X_SIGN);
    ay_raw = (int16_t)(ay_raw * MPU6050_Y_SIGN);
    az_raw = (int16_t)(az_raw * MPU6050_Z_SIGN);
    gx_raw = (int16_t)(gx_raw * MPU6050_X_SIGN);
    gy_raw = (int16_t)(gy_raw * MPU6050_Y_SIGN);
    gz_raw = (int16_t)(gz_raw * MPU6050_Z_SIGN);

    // 计算时间步长dt(用于陀螺仪积分)
    int64_t now = esp_timer_get_time();
    float dt = (float)(now - s_last_time_us) / 1000000.0f;
    s_last_time_us = now;
    if (dt <= 0.0f || dt > 0.1f)
    {
        dt = 0.01f; // 首帧或时间跳变时按10ms处理
    }

    // 物理量换算(原始LSB -> g)：此时还是粗轴映射后的"机械坐标系"，
    // 再乘安装倾角补偿矩阵才得到车身坐标系
    float ax_g = (float)ax_raw / MPU6050_ACCEL_LSB_PER_G;
    float ay_g = (float)ay_raw / MPU6050_ACCEL_LSB_PER_G;
    float az_g = (float)az_raw / MPU6050_ACCEL_LSB_PER_G;

    // 安装倾角补偿：机械坐标系 -> 车身坐标系(矩阵在上电标零结束时由重力方向算出)
    float ax_body, ay_body, az_body;
    Mount_Apply(ax_g, ay_g, az_g, &ax_body, &ay_body, &az_body);

    // 加速度计解算的横滚/俯仰(重力方向投影，rad，车身坐标系)
    float roll_acc = atan2f(ay_body, az_body);
    float pitch_acc = atan2f(-ax_body, sqrtf(ay_body * ay_body + az_body * az_body));

    // 串口调试：输出本次I2C突发读的原始LSB与换算值(含上电标零期间)
    if (MPU6050_Dbg_Should_Print())
    {
        ESP_LOGI("MPU6050", "read 0x%02X x14: ax=%d ay=%d az=%d gx=%d gy=%d gz=%d | "
                            "body %.3f %.3f %.3f g, %.1f %.1f %.1f dps",
                 MPU6050_ACCEL_XOUT_H, ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw,
                 ax_body, ay_body, az_body,
                 (float)gx_raw / MPU6050_GYRO_LSB_PER_DPS,
                 (float)gy_raw / MPU6050_GYRO_LSB_PER_DPS,
                 (float)gz_raw / MPU6050_GYRO_LSB_PER_DPS);
    }

    // ---------- 上电静止标零：前5s累加陀螺仪零偏 + 姿态0点偏移 ----------
    // 姿态0点：芯片安装有角度差时，静止时加速度计解算角≠0，取标零期间平均角
    // 作为0°基准，标零结束后从测量中扣除(要求上电时车辆静止且水平)
    if (s_bias_samples < ATT_BIAS_SAMPLES)
    {
        // 记录上电标定的前10组样本(轴变换后的原始LSB+换算值)，由MPU6050_Task写入SD卡
        portENTER_CRITICAL(&s_calib_log_lock);
        if (s_calib_log_count < MPU6050_CALIB_LOG_SAMPLES)
        {
            MPU6050_CalibSample_t *s = &s_calib_log[s_calib_log_count];
            s->time_us = now;
            s->acc_x_lsb = ax_raw;
            s->acc_y_lsb = ay_raw;
            s->acc_z_lsb = az_raw;
            s->gyro_x_lsb = gx_raw;
            s->gyro_y_lsb = gy_raw;
            s->gyro_z_lsb = gz_raw;
            s->ax_g = ax_g;
            s->ay_g = ay_g;
            s->az_g = az_g;
            s->gx_dps = (float)gx_raw / MPU6050_GYRO_LSB_PER_DPS;
            s->gy_dps = (float)gy_raw / MPU6050_GYRO_LSB_PER_DPS;
            s->gz_dps = (float)gz_raw / MPU6050_GYRO_LSB_PER_DPS;
            s_calib_log_count++;
        }
        portEXIT_CRITICAL(&s_calib_log_lock);

        s_bias_sum_x += gx_raw;
        s_bias_sum_y += gy_raw;
        s_bias_sum_z += gz_raw;
        s_att_sum_roll += roll_acc;
        s_att_sum_pitch += pitch_acc;
        s_acc_sum_x += ax_g;
        s_acc_sum_y += ay_g;
        s_acc_sum_z += az_g;
        s_acc_norm_sum += sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
        s_bias_samples++;
        if (s_bias_samples == ATT_BIAS_SAMPLES)
        {
            s_bias_gx = (float)s_bias_sum_x / ATT_BIAS_SAMPLES;
            s_bias_gy = (float)s_bias_sum_y / ATT_BIAS_SAMPLES;
            s_bias_gz = (float)s_bias_sum_z / ATT_BIAS_SAMPLES;

            // ---------- 安装倾角自动标定 ----------
            // 用5s静止平均重力矢量算出补偿矩阵：板子沿水平轴前倾/侧倾时，
            // 平均重力在机械坐标系里不在+Z，旋转把重力对到车身+Z。
#if MPU6050_MOUNT_TILT_AUTO_CALIB
            Mount_Tilt_Calc(s_acc_sum_x / ATT_BIAS_SAMPLES,
                            s_acc_sum_y / ATT_BIAS_SAMPLES,
                            s_acc_sum_z / ATT_BIAS_SAMPLES);
#else
            s_mount_R_valid = false;
#endif
            // 零偏/姿态0点都用旋转到车身坐标系后的平均值来算：
            // 加速度计零偏：X/Y取静止平均值(水平放置时应为0)，Z再减去1g，
            // 输出仍保留重力(az≈+1g)，而不是把三轴都压成0
            float avg_bx, avg_by, avg_bz;
            Mount_Apply(s_acc_sum_x / ATT_BIAS_SAMPLES,
                        s_acc_sum_y / ATT_BIAS_SAMPLES,
                        s_acc_sum_z / ATT_BIAS_SAMPLES,
                        &avg_bx, &avg_by, &avg_bz);
            s_acc_off_x = avg_bx;
            s_acc_off_y = avg_by;
            s_acc_off_z = avg_bz - 1.0f;
            // 静止模长基准：正常应在1g附近；异常(传感器没接好等)时退回1g
            s_acc_norm_rest = s_acc_norm_sum / ATT_BIAS_SAMPLES;
            if (s_acc_norm_rest < 0.5f || s_acc_norm_rest > 2.0f)
            {
                s_acc_norm_rest = 1.0f;
            }
#if MPU6050_ATT_ZERO_CALIB
#if MPU6050_MOUNT_TILT_AUTO_CALIB
            // 倾斜已由旋转矩阵消除，静止姿态角相对平均重力为0(保留微小残差补偿)
            s_att_off_roll = atan2f(avg_by, avg_bz);
            s_att_off_pitch = atan2f(-avg_bx, sqrtf(avg_by * avg_by + avg_bz * avg_bz));
#else
            s_att_off_roll = s_att_sum_roll / ATT_BIAS_SAMPLES;
            s_att_off_pitch = s_att_sum_pitch / ATT_BIAS_SAMPLES;
#endif
            ESP_LOGI("MPU6050", "att zero calibrated: roll off %.2f deg, pitch off %.2f deg",
                     s_att_off_roll * RAD_TO_DEG, s_att_off_pitch * RAD_TO_DEG);
#endif
            ESP_LOGI("MPU6050", "accel zero calibrated: off %.3f/%.3f/%.3f g, rest norm %.3f g",
                     s_acc_off_x, s_acc_off_y, s_acc_off_z, s_acc_norm_rest);
            // 标零结束后姿态从0°(标定基准)开始积分
        }
        // 标零期间也缓存加速度计值(零偏算出来后立即扣除，已用车身坐标系)
        s_ax_g = ax_body - s_acc_off_x;
        s_ay_g = ay_body - s_acc_off_y;
        s_az_g = az_body - s_acc_off_z;
        return; // 标零完成前不输出角速度/姿态/纵向加速度
    }

    // 去零偏后的角速度(°/s)
    float gx_dps = (float)(gx_raw - s_bias_gx) / MPU6050_GYRO_LSB_PER_DPS;
    float gy_dps = (float)(gy_raw - s_bias_gy) / MPU6050_GYRO_LSB_PER_DPS;
    float gz_dps = (float)(gz_raw - s_bias_gz) / MPU6050_GYRO_LSB_PER_DPS;

    // ---------- 静止零偏自学习(ZUPT) ----------
    // 三轴角速度都小于阈值并持续2s：认为车没有转动，原始角速度均值就是零偏。
    // 用原始值(不是去零偏后的值)求均值，学到的直接是总零偏；再用标准差排除
    // 期间有缓慢转动的情况。车辆直线加速/匀速时横滚、俯仰角速度同样接近0，
    // 而车辆加速度不影响陀螺仪，所以学习到的仍是真实零偏。
    if (fabsf(gx_dps) < ATT_ZUPT_GYRO_DPS &&
        fabsf(gy_dps) < ATT_ZUPT_GYRO_DPS &&
        fabsf(gz_dps) < ATT_ZUPT_GYRO_DPS)
    {
        s_zupt_sum_x += gx_raw;
        s_zupt_sum_y += gy_raw;
        s_zupt_sum_z += gz_raw;
        s_zupt_sq_x += (int64_t)gx_raw * gx_raw;
        s_zupt_sq_y += (int64_t)gy_raw * gy_raw;
        s_zupt_sq_z += (int64_t)gz_raw * gz_raw;
        s_zupt_count++;

        if (s_zupt_count >= ATT_ZUPT_SAMPLES)
        {
            float inv_n = 1.0f / (float)ATT_ZUPT_SAMPLES;
            float mx = (float)s_zupt_sum_x * inv_n; // 原始LSB均值
            float my = (float)s_zupt_sum_y * inv_n;
            float mz = (float)s_zupt_sum_z * inv_n;
            float vx = (float)s_zupt_sq_x * inv_n - mx * mx; // 原始LSB²方差
            float vy = (float)s_zupt_sq_y * inv_n - my * my;
            float vz = (float)s_zupt_sq_z * inv_n - mz * mz;
            float std_lsb = ATT_ZUPT_STD_DPS * MPU6050_GYRO_LSB_PER_DPS;
            float std2 = std_lsb * std_lsb;

            // 逐轴判断：横滚/俯仰轴只要窗口内波动小就更新(车辆不会稳态滚转/俯仰)；
            // 偏航轴额外要求均值小，避免把稳态转弯的偏航角速度当成零偏
            bool upd_x = (vx <= std2);
            bool upd_y = (vy <= std2);
            bool upd_z = (vz <= std2) &&
                         (fabsf(mz) <= ATT_ZUPT_GZ_MEAN_DPS * MPU6050_GYRO_LSB_PER_DPS);

            if (upd_x)
            {
                s_bias_gx = mx;
                // 新零偏已包含卡尔曼估计的残余零偏，状态清零避免重复扣除；
                // 角度和角度方差保留，只重置零偏维度和交叉项
                s_kf_roll_bias = 0.0f;
                s_kf_roll_P[0][1] = s_kf_roll_P[1][0] = 0.0f;
                s_kf_roll_P[1][1] = 0.001f; // 零偏新估计的不确定度(≈0.03°/s)
            }
            if (upd_y)
            {
                s_bias_gy = my;
                s_kf_pitch_bias = 0.0f;
                s_kf_pitch_P[0][1] = s_kf_pitch_P[1][0] = 0.0f;
                s_kf_pitch_P[1][1] = 0.001f;
            }
            if (upd_z)
            {
                s_bias_gz = mz;
            }

            // 每5次(约10s)打印一次，避免刷屏
            if ((upd_x || upd_y || upd_z) && (s_zupt_log_cnt++ % 5) == 0)
            {
                ESP_LOGI("MPU6050", "ZUPT bias %.3f/%.3f/%.3f dps (updated %s%s%s)",
                         mx / MPU6050_GYRO_LSB_PER_DPS,
                         my / MPU6050_GYRO_LSB_PER_DPS,
                         mz / MPU6050_GYRO_LSB_PER_DPS,
                         upd_x ? "x" : "", upd_y ? "y" : "", upd_z ? "z" : "");
            }
            s_zupt_count = 0;
            s_zupt_sum_x = s_zupt_sum_y = s_zupt_sum_z = 0;
            s_zupt_sq_x = s_zupt_sq_y = s_zupt_sq_z = 0;
        }
    }
    else
    {
        // 车在转动，静止窗口重新开始
        s_zupt_count = 0;
        s_zupt_sum_x = s_zupt_sum_y = s_zupt_sum_z = 0;
        s_zupt_sq_x = s_zupt_sq_y = s_zupt_sq_z = 0;
    }

    // ZUPT可能刚更新了零偏，本周期角速度按新零偏重算，避免多输出一帧旧零偏
    gx_dps = (float)(gx_raw - s_bias_gx) / MPU6050_GYRO_LSB_PER_DPS;
    gy_dps = (float)(gy_raw - s_bias_gy) / MPU6050_GYRO_LSB_PER_DPS;
    gz_dps = (float)(gz_raw - s_bias_gz) / MPU6050_GYRO_LSB_PER_DPS;

    // 安装倾角补偿：角速度也从机械坐标系旋到车身坐标系。
    // 零偏是在机械坐标系里学的(ZUPT用原始值)，先减零偏再旋转，
    // 与"旋转后减旋转零偏"完全等价。
    float gx_body, gy_body, gz_body;
    Mount_Apply(gx_dps, gy_dps, gz_dps, &gx_body, &gy_body, &gz_body);

    // 姿态卡尔曼：陀螺仪积分预测 + 加速度修正(详见Attitude_KF_Update)。
    // 模长偏差先低通：振动的高频分量被滤掉，不会把加速度修正整段屏蔽；持续
    // 0.5s以上的加减速/大侧向G仍然超过2%门限，此时跳过本次修正防止姿态被带偏。
    float accel_norm = sqrtf(ax_body * ax_body + ay_body * ay_body + az_body * az_body);
    float norm_dev = accel_norm / s_acc_norm_rest - 1.0f;
    float norm_lp_alpha = dt / (ATT_KF_ACCEL_GATE_TAU_S + dt);
    s_acc_norm_dev_lp += norm_lp_alpha * (norm_dev - s_acc_norm_dev_lp);
    // 两道门限：低通值判断持续机动(0.5s尺度)，瞬时值判断刚打方向/刚踩刹车的大加速度尖峰
    bool accel_ok = (fabsf(s_acc_norm_dev_lp) <= ATT_KF_ACCEL_GATE) &&
                    (fabsf(norm_dev) <= ATT_KF_ACCEL_HARD_GATE);
    float roll_meas_deg = (roll_acc - s_att_off_roll) * RAD_TO_DEG;
    float pitch_meas_deg = (pitch_acc - s_att_off_pitch) * RAD_TO_DEG;
    Attitude_KF_Update(gx_body, roll_meas_deg, accel_ok, dt,
                       &s_roll_deg, &s_kf_roll_bias, s_kf_roll_P);
    Attitude_KF_Update(gy_body, pitch_meas_deg, accel_ok, dt,
                       &s_pitch_deg, &s_kf_pitch_bias, s_kf_pitch_P);

    // 纵向加速度：加速度计X轴扣掉重力在X轴的分量
    // pitch_acc=atan2(-ax,√(ay²+az²))，静止时 sin(pitch)=-ax_g，即重力分量=-sin(pitch)，
    // 所以真实纵向加速度 = (ax_g + sin(pitch_abs))·g(之前写成减号会让静止时的
    // 安装倾角变成2倍重力分量的假加速度，姿态角漂移后误差还会继续变大)
    // 姿态角已按0点标定为相对车身，扣重力要用绝对俯仰角(相对角+0点偏移)，
    // 否则安装角度差会在静止时残留假纵向加速度
    float pitch_abs_rad = s_pitch_deg * DEG_TO_RAD + s_att_off_pitch;
    s_ax_ms2 = (ax_body + sinf(pitch_abs_rad)) * 9.80665f;

    // 更新缓存：对外输出扣掉上电零偏后的加速度(静止水平时 ax≈0、ay≈0、az≈+1g)，
    // 陀螺仪已在此前去掉零偏，二者都不会再带固定偏置/漂移
    s_ax_g = ax_body - s_acc_off_x;
    s_ay_g = ay_body - s_acc_off_y;
    s_az_g = az_body - s_acc_off_z;
    s_gx_dps = gx_body;
    s_gy_dps = gy_body;
    s_gz_dps = gz_body;
    s_ready = true;
}

bool MPU6050_Is_Ready(void)
{
    return s_ready;
}

uint8_t MPU6050_Get_Calib_Log(MPU6050_CalibSample_t *out, uint8_t max_samples)
{
    if (out == NULL || max_samples == 0)
    {
        return 0;
    }
    portENTER_CRITICAL(&s_calib_log_lock);
    uint8_t n = s_calib_log_count;
    if (n > max_samples)
    {
        n = max_samples;
    }
    memcpy(out, s_calib_log, n * sizeof(MPU6050_CalibSample_t));
    portEXIT_CRITICAL(&s_calib_log_lock);
    return n;
}

void MPU6050_Get_Accel_G(float *ax, float *ay, float *az)
{
    *ax = s_ax_g;
    *ay = s_ay_g;
    *az = s_az_g;
}

void MPU6050_Get_Gyro_DPS(float *gx, float *gy, float *gz)
{
    *gx = s_gx_dps;
    *gy = s_gy_dps;
    *gz = s_gz_dps;
}

void MPU6050_Get_Attitude(float *roll_deg, float *pitch_deg)
{
    *roll_deg = s_roll_deg;
    *pitch_deg = s_pitch_deg;
}

bool MPU6050_Get_Ax_MS2(float *ax_ms2)
{
    if (!s_ready)
    {
        return false; // 标零未完成或芯片未接
    }
    *ax_ms2 = s_ax_ms2;
    return true;
}
