#include <stdio.h>

#include <sys/stat.h> // stat()：判断SD日志文件是否已存在/为空(决定要不要写表头)

#include <unistd.h> // fsync()：FATFS文件长度/目录项落盘(fflush只写数据，不更新目录项)

#include <esp_log.h>

#include "freertos/FreeRTOS.h"

#include "freertos/task.h"

#include "esp_err.h"

#include "driver/gpio.h"

#include <ctype.h>

#include "rom/ets_sys.h"

#include "TWAI.h"

#include "sdspi.h"

#include "poweron_counter.h"

#include "AK09911C.h"

#include "AS5600.h"

#include "ADCNTC.h"

#include "serial.h"

#include "driver/uart.h"

// IIC头文件

#include "iic.h"

#include "MPU6050.h"

#include "HX711.h"

#include "string.h"

#include "CD74HC4067PWR.h"

#include "TJC.h"

#include "esp_timer.h" // esp_timer_get_time()：Wishbone_Task获取ESP32时间戳

#include "esp_cpu.h" // esp_cpu_get_cycle_count()：TyreSpeed_Task中断去抖计时

#include <math.h> // sqrtf()/sinf()/cosf()：TJC总G值、姿态指针、模拟数据波形

#include "esp_rom_sys.h" // esp_rom_delay_us()：复用器切换后的建立延时

// SD卡挂载结果：app_main统一初始化(挂载)一次后保存，供其它代码判断SD卡是否可用

esp_err_t g_sd_ret = ESP_ERR_INVALID_STATE;

// 本次上电序号(poweron_counter_increment返回)：SD日志每次上电写一行分段标记用

static uint32_t s_poweron_count = 0;

// ============================================================================

// ADCTask：模拟量采集任务(SW1复用器 I0~I4)

// 通道(以原理图为准)：I0=PowerIO(TS电流传感器) I1=TSDIANYAIO(TS电压) I2=BRAKEIO(制动)

//                     I3=WATER_NTC1(水温) I4=WATER_NTC2(水温)

// 20ms轮询全部通道，原始12位值(0~4095)先存入结构体adc_data_t供后续处理

// (全局变量g_adc_data保存最新一轮)

// 不做滤波：原始值直接存储，滤波/换算(如NTC温度查表)在后续数据处理层做

// ============================================================================

#define ADC_SENSOR_NUM 5 // SW1的I0~I4共5路

// ADC采集数据结构体：一轮轮询的全部通道原始值

typedef struct

{

    int64_t timestamp_us; // ESP32时间戳(上电以来的微秒数)

    uint16_t adc[ADC_SENSOR_NUM]; // 5路ADC原始值(12位，0~4095)

} adc_data_t;

// 最新一轮ADC数据：供后续处理任务读取(单写多读，处理端需注意一致性)

volatile adc_data_t g_adc_data;

// ADC数据发布/读取自旋锁：发布端整块拷贝，读取端用adc_snapshot()快照

static portMUX_TYPE s_adc_data_lock = portMUX_INITIALIZER_UNLOCKED;

// ADC单通道快照：读取端调用，避免读到发布到一半的结构体

static uint16_t adc_snapshot(int ch)

{

    uint16_t v;

    portENTER_CRITICAL(&s_adc_data_lock);

    v = g_adc_data.adc[ch];

    portEXIT_CRITICAL(&s_adc_data_lock);

    return v;
}

// ---------- ADC调试输出 ----------
// 把SW1 I0~I4五路读数(原始值+换算物理量)打印到调试串口
#define ADC_DEBUG_PRINT_ENABLE 0  // 0=关闭(当前只保留TJC调试信息)，1=打开
#define ADC_DEBUG_PRINT_EVERY_N 5 // 每N轮打印1次(20ms/轮 → 默认10Hz)；1=每轮都打印

#if ADC_DEBUG_PRINT_ENABLE
static void ADC_Debug_Print(const adc_data_t *adc); // 实现在NTC换算函数之后(那里能用全部换算常量)
#endif

void ADCTask(void *param)
{

#if ADC_DEBUG_PRINT_ENABLE
    uint32_t dbg_cnt = 0; // 调试打印节流计数
#endif
    while (1)
    {
        adc_data_t adc = {0}; // 结构体：先缓存一轮数据，供后续处理
                              // 清零初始化：锁超时跳过的通道写入0，不写垃圾值

        // 轮询SW1的I0~I4：切换通道+读取必须整体加互斥锁
        // (SW1同时被SUSADC_Task使用，不加锁读取期间通道可能被切换)
        for (int i = 0; i < ADC_SENSOR_NUM; i++)
        {
            if (CD74HC4067PWR_Lock(1000) != ESP_OK)
            {
                ESP_LOGE("ADC", "mux lock timeout at channel %d, skip", i);
                continue; // 该通道保持0(adc已清零)
            }
            CD74HC4067PWR_Channel_Select(1, i); // SW1：ADC通道i
            adc.adc[i] = adc_read_stable();     // 切换后稳定采样(内部延时+丢弃第一拍)
            CD74HC4067PWR_Unlock();
        }

        // 更新全局结构体(自旋锁内整块发布)，供后续处理任务用adc_snapshot()读取
        portENTER_CRITICAL(&s_adc_data_lock);
        g_adc_data = adc;
        portEXIT_CRITICAL(&s_adc_data_lock);

        // 串口调试输出：五路原始值 + 换算后的TS电压/电流、刹车压力、两路水温
#if ADC_DEBUG_PRINT_ENABLE
        if ((++dbg_cnt % ADC_DEBUG_PRINT_EVERY_N) == 0)
        {
            ADC_Debug_Print(&adc);
        }
#endif

        vTaskDelay(pdMS_TO_TICKS(20)); // 20ms轮询周期(50Hz)
    }
}

// ============================================================================
// SUSADC_Task：悬架弹簧行程采集任务(SW1复用器 I5~I8)
// 原理：悬架行程传感器(位移)输出模拟量，经SW1进ESP32的ADC1(GPIO4=ADC1_CH3)
// 20ms轮询4路，原始12位值(0~4095)先存入结构体sus_data_t供后续处理
// (全局变量g_sus_data保存最新一轮)
// 不做滤波：悬架行程是快速变化的位移量，滤波会引入相位滞后/抹平冲击细节，
//   原始值直接存储最保真(后续如需平滑在数据处理层做)
// 注意：后续传感器数量改成2~3个时，改SUS_SENSOR_NUM即可(结构体自动跟随)
// ============================================================================

#define SUS_SENSOR_NUM 4   // SW1的I5~I8共4路(后续可能改成2~3路)
#define SUS_CHANNEL_BASE 5 // SW1起始通道号I5

// 悬架行程采集数据结构体：一轮轮询的全部通道原始值
typedef struct
{
    int64_t timestamp_us;         // ESP32时间戳(上电以来的微秒数)
    uint16_t sus[SUS_SENSOR_NUM]; // 4路悬架行程原始值(12位，0~4095)
} sus_data_t;

// 最新一轮悬架数据：供后续处理任务读取
volatile sus_data_t g_sus_data;

// 悬架数据发布/读取自旋锁：读取端用sus_snapshot()快照，避免读到发布到一半的结构体
static portMUX_TYPE s_sus_data_lock = portMUX_INITIALIZER_UNLOCKED;

// 悬架单通道快照：读取端调用
// (悬架任务未使能时暂无调用者，保留供恢复SUSADC后使用)
static uint16_t __attribute__((unused)) sus_snapshot(int ch)

{

    uint16_t v;

    portENTER_CRITICAL(&s_sus_data_lock);

    v = g_sus_data.sus[ch];

    portEXIT_CRITICAL(&s_sus_data_lock);

    return v;
}

// 磁力计三轴原始值(LSB，0.15µT/LSB)：AK09911C_Task每周期更新，HC12_Task发无线用
volatile int16_t g_mag_raw_x = 0;
volatile int16_t g_mag_raw_y = 0;
volatile int16_t g_mag_raw_z = 0;

void SUSADC_Task(void *param)
{

    while (1)
    {
        sus_data_t sus = {0}; // 结构体：先缓存一轮数据，供后续处理
                              // 清零初始化：锁超时跳过的通道写入0，不写垃圾值

        // 轮询SW1的I5~I8：切换通道+读取必须整体加互斥锁
        // (SW1同时被ADCTask使用，不加锁读取期间通道可能被切换)
        for (int i = 0; i < SUS_SENSOR_NUM; i++)
        {
            if (CD74HC4067PWR_Lock(1000) != ESP_OK)
            {
                ESP_LOGE("SUSADC", "mux lock timeout at channel %d, skip", i);
                continue; // 该通道保持0(sus已清零)
            }
            CD74HC4067PWR_Channel_Select(1, SUS_CHANNEL_BASE + i); // SW1：I5~I8
            sus.sus[i] = adc_read_stable();                        // 切换后稳定采样(内部延时+丢弃第一拍)
            CD74HC4067PWR_Unlock();
        }

        // 更新全局结构体(自旋锁内整块发布)，供后续处理任务用sus_snapshot()读取
        portENTER_CRITICAL(&s_sus_data_lock);
        g_sus_data = sus;
        portEXIT_CRITICAL(&s_sus_data_lock);

        vTaskDelay(pdMS_TO_TICKS(20)); // 20ms轮询周期(50Hz)
    }
}

// ============================================================================

// AK09911C_Task：磁力计(罗盘)数据采集任务

// 原理：AK09911C是3轴霍尔磁力计(I2C地址0x0C)，连续测量模式3(100Hz)

// 数据流程：9字节突发读(ST1~ST2) -> 拆出X/Y/Z三轴原始值(LSB，0.15µT/LSB) ->

//   存全局变量g_mag_raw_x/y/z

// 不发TWAI；存原始值即可，后续需要罗盘航向可再换算

// ============================================================================

void AK09911C_Task(void *param)

{

    while (1)

    {

        // 读三轴磁数据(传感器100Hz连续测量模式，罗盘用20Hz采样足够)

        int16_t MagX = 0, MagY = 0, MagZ = 0;

        (void)AK09911C_Read_Ifo(&MagX, &MagY, &MagZ); // 返回的ST2状态字节不需要保存

        // 发布到全局变量，供HC12_Task发无线
        g_mag_raw_x = MagX;
        g_mag_raw_y = MagY;
        g_mag_raw_z = MagZ;

        vTaskDelay(pdMS_TO_TICKS(50)); // 20Hz采样
    }
}

// ============================================================================

// AS5600_Task：转向角传感器采集任务

// 原理：AS5600是12位磁编码器(I2C地址0x36)，原始角度0~4095对应机械整圈0~360°

// 数据流程：读补偿后角度寄存器 -> 12位转角度(°) -> 减零位偏移(预留标定) ->

//   角度存全局变量g_steer_angle_deg由TWAI_Task放进轮速报文(0x18E22117)发送

// 零位标定预留：AS5600的0°由磁铁安装方向决定，不一定对应机械零位(如转向中位

//   或南北对分)，标定后调用AS5600_Set_Zero_Offset_deg(标定值)即可(建议后续把

//   标定值存NVS，上电时读取后写入)，当前偏移默认0表示未标定

// ============================================================================

// 转向角全局变量(度，[0,360)，已减零位偏移)：AS5600_Task每周期更新，

// TWAI_Task读取后换算到协议要求的[-180,180)放入轮速报文

volatile float g_steer_angle_deg = 0.0f;

void AS5600_Task(void *param)

{

    while (1)

    {

        // 读角度：换算成度(已减零位偏移并回绕到[0,360))

        float angle_deg = AS5600_Read_Angle_Degree();

        g_steer_angle_deg = angle_deg; // 供TWAI_Task发送

        vTaskDelay(pdMS_TO_TICKS(10)); // 100Hz读角度
    }
}

void MPU6050_Task(void *param)

{

    while (1)

    {

        // 传感器100Hz更新：读原始数据+陀螺仪为主/低权重加速度的姿态卡尔曼(内部含上电5s零偏+姿态0点标定)

        MPU6050_Update();

        vTaskDelay(pdMS_TO_TICKS(10)); // 100Hz：与SMPLRT_DIV=0x09配置的采样率一致
    }
}

// ============================================================================

// TyreSpeed_Task：轮速采集任务（轮芯齿轮 + 接近传感器 + GPIO中断计数）

// 原理：轮芯处有20齿的齿轮随车轮转动，接近传感器每经过一个齿输出一个脉冲，

//       ESP32用GPIO中断对脉冲计数，每20ms(50Hz)把计数值换算成车速(km/h)。

// 统计方式：200ms滑动窗口(最近10个20ms周期的脉冲总数)，刷新率50Hz。

//       单周期20ms窗口下1个脉冲=12.9km/h无法使用；200ms窗口下

//       1个脉冲≈1.29km/h，平均延迟约100ms，兼顾TC所需的实时性和低速精度。

// 硬件：INT1=GPIO15接左前轮传感器，INT2=GPIO16接右前轮传感器

// 换算：轮胎外径18寸=0.4572m(轮毂10寸)，周长C=π*0.4572=1.43632m，20齿/圈：

//       v(km/h) = N(脉冲数) / 20(齿/圈) * C(m/圈) / T(周期s) * 3.6

//               = N * (3600*C/20) / T(ms) = N * 258.54 / T(ms)

// 输出：直接取两轮脉冲计数的平均值，不再做IMU积分/卡尔曼融合。

// 轮速是"有脉冲才计数"的绝对测量，静止时恒为0，不会积分漂移，也不可能出现负速度。

// 输出给TWAI：左/右轮速度存全局变量g_wheel_speed_lf/rf，由TWAI_Task取用发送

// ============================================================================

#define TYRESPEED_PERIOD_MS 20 // 速度刷新周期：20ms(50Hz)，供电机TC等快速控制使用
// 滑动统计窗口：每20ms刷新一次，但车速用最近200ms的脉冲总数计算。
// 窗口越短响应越快、脉冲量化越粗(1个脉冲对应258.54/窗口ms km/h)：
//   200ms窗口：1脉冲≈1.29km/h，平均延迟约100ms(默认，兼顾TC响应和精度)
//   100ms窗口：1脉冲≈2.59km/h，平均延迟约50ms(TC需要更快响应时改这里)
//   500ms窗口：1脉冲≈0.52km/h，平均延迟约250ms(只适合仪表显示)
#define TYRESPEED_WINDOW_MS 200
#define TYRESPEED_WINDOW_N (TYRESPEED_WINDOW_MS / TYRESPEED_PERIOD_MS) // 10个20ms周期

// 轮速调试输出开关：1=每5个周期(100ms)打印一次两个轮速中断的脉冲数与换算车速，
// 可直观判断是GPIO15(INT1左前)还是GPIO16(INT2右前)的中断在出数、计数是否正常
#define TYRESPEED_DEBUG_PRINT_ENABLE 0 // 0=关闭(当前只看TJC)，1=打开

#define TYRE_TEETH_NUM 20 // 轮芯齿轮齿数(齿/圈)

#define TYRE_DIAMETER_M 0.4572f // 轮胎外径：18寸 = 0.4572m(轮毂10寸，外径按轮胎计)

#define TYRE_CIRCUM_M (3.14159265f * TYRE_DIAMETER_M) // 轮胎周长 ≈ 1.43632m

#define TYRE_SPEED_FACTOR (3600.0f * TYRE_CIRCUM_M / TYRE_TEETH_NUM) // ≈258.54：1个脉冲对应的km/h换算系数

// 左右前轮速度全局变量(km/h)：TyreSpeed_Task每周期更新，TWAI_Task读取发送

volatile float g_wheel_speed_lf = 0.0f;

volatile float g_wheel_speed_rf = 0.0f;

volatile float g_fused_speed_kmh = 0.0f; // 轮速(km/h)：两轮脉冲计数平均值，TJC_Task/HC12_Task显示用

// 轮速数据结构体：先缓存一轮数据，再更新全局变量

typedef struct

{

    float lf_kmh; // 左前轮速度

    float rf_kmh; // 右前轮速度

    float avg_kmh; // 两轮平均速度(最终输出值)

} tyrespeed_data_t;

// 中断计数变量：ISR内自增，任务每周期读取后清零

static volatile uint32_t NUM1 = 0; // 左前轮脉冲计数(GPIO15)

static volatile uint32_t NUM2 = 0; // 右前轮脉冲计数(GPIO16)

static volatile uint32_t last_tick1 = 0;

static volatile uint32_t last_tick2 = 0;

// 任务"读清零计数值"与ISR"自增"互斥用的spinlock

static portMUX_TYPE s_tyre_spinlock = portMUX_INITIALIZER_UNLOCKED;

// 中断函数1：INT1=左前轮

static void IRAM_ATTR gpio_isr_handler1(void *arg)

{

    uint32_t now = esp_cpu_get_cycle_count();

    // 最小间隔：根据最大转速设置，低于该时间的脉冲认为是干扰

    // (120000个周期@240MHz≈0.5ms，对应齿频上限2kHz≈517km/h，赛车足够)

    if ((now - last_tick1) < 120000)

        return;

    last_tick1 = now;

    portENTER_CRITICAL_ISR(&s_tyre_spinlock);

    NUM1++;

    portEXIT_CRITICAL_ISR(&s_tyre_spinlock);
}

// 中断函数2：INT2=右前轮

static void IRAM_ATTR gpio_isr_handler2(void *arg)

{

    uint32_t now = esp_cpu_get_cycle_count();

    if ((now - last_tick2) < 120000)

        return;

    last_tick2 = now;

    portENTER_CRITICAL_ISR(&s_tyre_spinlock);

    NUM2++;

    portEXIT_CRITICAL_ISR(&s_tyre_spinlock);
}

void TyreSpeed_Task(void *param)

{

    // 中断引脚配置：INT1=GPIO15(左前)，INT2=GPIO16(右前)

    gpio_config_t int_config = {

        .intr_type = GPIO_INTR_NEGEDGE, // 接近传感器输出下降沿触发

        .mode = GPIO_MODE_INPUT,

        .pin_bit_mask = (1ULL << GPIO_NUM_15) | (1ULL << GPIO_NUM_16),

        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        .pull_up_en = GPIO_PULLUP_ENABLE,

    };

    gpio_config(&int_config);

    gpio_install_isr_service(0); // 若其他任务已安装ISR服务，这里会返回错误但不影响运行

    gpio_isr_handler_add(GPIO_NUM_15, gpio_isr_handler1, NULL); // INT1=左前

    gpio_isr_handler_add(GPIO_NUM_16, gpio_isr_handler2, NULL); // INT2=右前

    // 滑动窗口历史：每20ms刷新一次，车速用最近200ms(10个周期)的脉冲总数计算，
    // 满足TC所需的50Hz快速刷新，同时避免20ms单窗口下"1个脉冲=12.9km/h"的量化跳变
    static uint32_t lf_hist[TYRESPEED_WINDOW_N] = {0};
    static uint32_t rf_hist[TYRESPEED_WINDOW_N] = {0};
    static uint32_t lf_sum = 0, rf_sum = 0;
    static int hist_idx = 0;
    static int hist_count = 0; // 已填入的周期数(上电前几个周期窗口未填满)

    while (1)

    {

        static tyrespeed_data_t ts;

        uint32_t count_lf, count_rf;

        // 读取并清零脉冲计数(与ISR通过spinlock互斥，避免读到一半被中断改值)

        portENTER_CRITICAL(&s_tyre_spinlock);

        count_lf = NUM1;

        count_rf = NUM2;

        NUM1 = 0;

        NUM2 = 0;

        portEXIT_CRITICAL(&s_tyre_spinlock);

        // 滚动窗口：减去即将被覆盖的最老周期，加入本周期的新计数

        lf_sum -= lf_hist[hist_idx];

        rf_sum -= rf_hist[hist_idx];

        lf_hist[hist_idx] = count_lf;

        rf_hist[hist_idx] = count_rf;

        lf_sum += count_lf;

        rf_sum += count_rf;

        hist_idx = (hist_idx + 1) % TYRESPEED_WINDOW_N;

        if (hist_count < TYRESPEED_WINDOW_N)
        {
            hist_count++;
        }

        // 计数值 -> 速度(km/h)：v = N * 258.54 / 窗口(ms)
        // 上电前几个周期窗口还没填满，按实际已计入的周期数归一化

        uint32_t window_ms = (uint32_t)hist_count * TYRESPEED_PERIOD_MS;

        ts.lf_kmh = (float)lf_sum * TYRE_SPEED_FACTOR / (float)window_ms;

        ts.rf_kmh = (float)rf_sum * TYRE_SPEED_FACTOR / (float)window_ms;

        ts.avg_kmh = (ts.lf_kmh + ts.rf_kmh) / 2.0f;

        // 车速直接取两轮平均，不再用IMU加速度做预测/卡尔曼融合：
        // 轮速脉冲计数静止时恒为0，是绝对测量；而IMU加速度积分会随姿态角漂移
        // 越积越偏，之前甚至把表显推到-300km/h以下，故速度链路完全不使用IMU。

        // 更新全局变量，供TWAI_Task取用(协议1km/h/bit，0~255)

        g_wheel_speed_lf = ts.lf_kmh;

        g_wheel_speed_rf = ts.rf_kmh;

        g_fused_speed_kmh = ts.avg_kmh; // 轮速平均值：串口屏TJC_Task/HC-12显示

#if TYRESPEED_DEBUG_PRINT_ENABLE
        // 轮速中断调试：本周期(20ms)内两个中断各自的脉冲数(GPIO15=INT1左前，
        // GPIO16=INT2右前)及换算车速，脉冲数为0说明该轮这一周期没有中断触发。
        // 50Hz直进串口会刷屏，每5个周期(100ms)打印一次
        static uint32_t dbg_cnt = 0;
        if ((++dbg_cnt % 5) == 0)
        {
            ESP_LOGI("TyreSpeed",
                     "INT1(GPIO15/lf)=%lu pulses -> %.1fkm/h | INT2(GPIO16/rf)=%lu pulses -> %.1fkm/h | "
                     "avg=%.1f",
                     (unsigned long)count_lf, ts.lf_kmh,
                     (unsigned long)count_rf, ts.rf_kmh,
                     ts.avg_kmh);
        }
#endif

        // 周期尾部延时：每20ms刷新一次(50Hz)

        vTaskDelay(pdMS_TO_TICKS(TYRESPEED_PERIOD_MS));
    }
}

// ============================================================================

// Wishbone_Task：20路Wishbone传感器(应变片)轮询采集任务

// 硬件框图：应变片 -> HX711 -> CD74HC4067PWR端口复用 -> ESP32

//   (HX711SCK=GPIO14、数据口经SW2/SW3复用器公共端到GPIO5，

//    见 components/HX711/HX711.c 中的 HX711_SCK_GPIO / HX711_DT_GPIO 宏)

// 通道分配(详见功能框图)：

//   SW2: I0~I15 共16路，全部为Wishbone传感器

//   SW3: I0~I3  共4路， 为Wishbone传感器(I4~I15为Tyretemp_Task使用)

// IO驱动方式与CD74HC4067PWR组件一致：

//   CD74HC4067PWR_Channel_Select(复用器号, 通道号)内部用gpio_set_level驱动

//   GPIO7/GPIO6(片选使能) + GPIO38/37/36/35(S0~S3)完成通道切换

// 数据流程：轮询结果先存入大结构体wishbone_data_t(为后续HX711串口发送预留)

// 多任务并发：复用器IO与HX711被多个任务共享，"切换通道+读取"之间用

//   CD74HC4067PWR_Lock/Unlock互斥锁保护，可与其他任务同时启用；

//   硬件初始化(复用器/HX711)已统一放在app_main中，本任务不再重复初始化

// 启用方式：在app_main中取消注释

//   xTaskCreatePinnedToCore(Wishbone_Task, "Wishbone_Task", 4096, NULL, 3, NULL, 1);

// ============================================================================

// HX711轮询间隔：延时放在任务尾部(总任务最后)，通道之间不加延时——

// 每个传感器都有独立的HX711(10Hz连续转换)，切换复用器通道只是把对应HX711的

// 数据线接到ESP32，HX711_Read_Timeout内部阻塞等待DT就绪本身就是节拍

// 延时值 = 一个HX711转换周期：默认输出速率10Hz(100ms完成一次转换)，故取100ms；

// 若HX711的RATE引脚接高电平(80Hz，12.5ms/次)，可把此值改小到15~20ms

#define HX711_POLL_INTERVAL_MS 100

#define WISHBONE_SENSOR_NUM 20 // Wishbone传感器总数：SW2的16路 + SW3的4路

// Wishbone传感器通道映射表：{复用器编号, 通道号}

// 排列顺序即结构体中的存储顺序(wishbone_00~wishbone_19)

static const uint8_t Wishbone_channel_map[WISHBONE_SENSOR_NUM][2] = {

    {2, 0},

    {2, 1},

    {2, 2},

    {2, 3},

    {2, 4},

    {2, 5},

    {2, 6},

    {2, 7},

    {2, 8},

    {2, 9},

    {2, 10},

    {2, 11},

    {2, 12},

    {2, 13},

    {2, 14},

    {2, 15}, // SW2: I0~I15

    {3, 0},

    {3, 1},

    {3, 2},

    {3, 3}, // SW3: I0~I3

};

// Wishbone采集数据结构体：一轮轮询的20路数据先全部缓存到这里

// (后续增加HX711串口发送时，直接发送整个结构体即可)

typedef struct

{

    int64_t timestamp_us; // ESP32时间戳(上电以来的微秒数)

    long wishbone[WISHBONE_SENSOR_NUM]; // 20路Wishbone传感器原始值

} wishbone_data_t;

// 最新一轮Wishbone原始值：Wishbone_Task每轮轮询后发布，HC12_Task发无线用
volatile long g_wishbone_raw[WISHBONE_SENSOR_NUM] = {0};

void Wishbone_Task(void *param)

{

    while (1)

    {

        static wishbone_data_t wb; // 大结构体：先缓存一轮轮询数据

        // 轮询20路Wishbone传感器：先切换复用器通道，再读HX711

        // 每路传感器有独立HX711，切通道后阻塞等待该HX711的DT就绪即完成节拍，

        // 通道之间不需要再加延时

        for (int i = 0; i < WISHBONE_SENSOR_NUM; i++)

        {

            // 复用器IO为多任务共享："切换通道+读取"必须整体加互斥锁，

            // 否则读取期间通道可能被其他任务切换，导致读到错误传感器的数据

            if (CD74HC4067PWR_Lock(1000) != ESP_OK)

            {

                ESP_LOGE("Wishbone", "mux lock timeout at channel %d, skip", i);

                wb.wishbone[i] = 0; // 超时跳过：填0，不写残留旧值

                continue;
            }

            CD74HC4067PWR_Channel_Select(Wishbone_channel_map[i][0], Wishbone_channel_map[i][1]);

            esp_rom_delay_us(50); // 复用器切换建立时间：避免切换毛刺被当作DT就绪

            wb.wishbone[i] = HX711_Read_Timeout(200); // 带超时读取，超时返回0(该通道未接传感器)

            CD74HC4067PWR_Unlock();
        }

        // 发布到全局变量，供HC12_Task发无线(wishbone_00~19)
        for (int i = 0; i < WISHBONE_SENSOR_NUM; i++)
        {
            g_wishbone_raw[i] = wb.wishbone[i];
        }

        // 总任务尾部的固定延时：等一个HX711转换周期(10Hz=100ms)再开始下一轮，

        // 让本轮被读走数据的HX711完成新转换

        vTaskDelay(pdMS_TO_TICKS(HX711_POLL_INTERVAL_MS));
    }
}

// ============================================================================

// Tyretemp_Task：12路轮胎温度传感器轮询采集任务

// 通道分配(详见功能框图)：SW3: I4~I15 共12路为Tyretemp_Task的传感器

//   (SW3的I0~I3为Wishbone_Task使用)

// IO驱动方式与CD74HC4067PWR组件一致：

//   CD74HC4067PWR_Channel_Select(3, 通道号)内部用gpio_set_level驱动

//   GPIO7/GPIO6(片选使能) + GPIO38/37/36/35(S0~S3)完成通道切换

// 数据流程：轮询结果先存入结构体tyretemp_data_t(为后续串口发送预留)

// 启用方式：在app_main中取消注释

//   xTaskCreatePinnedToCore(Tyretemp_Task, "Tyretemp_Task", 4096, NULL, 3, NULL, 1);

// 多任务并发：本任务与Wishbone_Task共用同一组复用器IO(GPIO7/6/38/37/36/35)，

//   "切换通道+读取"之间用CD74HC4067PWR_Lock/Unlock互斥锁保护，可同时启用；

//   硬件初始化(复用器/HX711)已统一放在app_main中，本任务不再重复初始化

// ============================================================================

#define TYRETEMP_SENSOR_NUM 12 // 轮胎温度传感器总数：SW3的I4~I15共12路

// 轮胎温度通道映射表：{复用器编号, 通道号, 传感器名称}

// 名称与顺序参照UART数据协议中的字段名：

//   tire_temp_fl_left/center/right -> fr_... -> rl_... -> rr_...

// (I4~I15与各轮胎位置的具体对应关系以原理图为准，此处按协议字符串顺序排列)

typedef struct

{

    uint8_t mux; // 复用器编号(固定为3，即SW3)

    uint8_t channel; // 通道号(I4~I15)

    const char *name; // 传感器名称(对应UART协议字段名)

} tyretemp_channel_t;

static const tyretemp_channel_t Tyretemp_channel_map[TYRETEMP_SENSOR_NUM] = {

    {3, 4, "tire_temp_fl_left"},

    {3, 5, "tire_temp_fl_center"},

    {3, 6, "tire_temp_fl_right"},

    {3, 7, "tire_temp_fr_left"},

    {3, 8, "tire_temp_fr_center"},

    {3, 9, "tire_temp_fr_right"},

    {3, 10, "tire_temp_rl_left"},

    {3, 11, "tire_temp_rl_center"},

    {3, 12, "tire_temp_rl_right"},

    {3, 13, "tire_temp_rr_left"},

    {3, 14, "tire_temp_rr_center"},

    {3, 15, "tire_temp_rr_right"},

};

// 轮胎温度采集数据结构体：一轮轮询的12路数据先全部缓存到这里

// (后续增加串口发送时，直接发送整个结构体即可)

typedef struct

{

    int64_t timestamp_us; // ESP32时间戳(上电以来的微秒数)

    long tyretemp[TYRETEMP_SENSOR_NUM]; // 12路轮胎温度传感器原始值

} tyretemp_data_t;

// 最新一轮轮胎温度原始值：Tyretemp_Task每轮轮询后发布，HC12_Task发无线用
volatile long g_tire_temp_raw[TYRETEMP_SENSOR_NUM] = {0};

void Tyretemp_Task(void *param)

{

    // 注意：若温度传感器实际是NTC走ADC(GPIO4)，请改用

    //   adc_basic_init() + adc_get_data_raw() 读取

    while (1)

    {

        static tyretemp_data_t tt; // 结构体：先缓存一轮数据

        // 轮询12路轮胎温度传感器：先切换SW3复用器通道，再读HX711

        // 每路传感器有独立HX711，切通道后阻塞等待该HX711的DT就绪即完成节拍，

        // 通道之间不需要再加延时

        for (int i = 0; i < TYRETEMP_SENSOR_NUM; i++)

        {

            // 复用器IO为多任务共享："切换通道+读取"必须整体加互斥锁，

            // 否则读取期间通道可能被其他任务切换，导致读到错误传感器的数据

            if (CD74HC4067PWR_Lock(1000) != ESP_OK)

            {

                ESP_LOGE("Tyretemp", "mux lock timeout at channel %d, skip", i);

                tt.tyretemp[i] = 0; // 超时跳过：填0，不写残留旧值

                continue;
            }

            CD74HC4067PWR_Channel_Select(Tyretemp_channel_map[i].mux, Tyretemp_channel_map[i].channel);

            esp_rom_delay_us(50); // 复用器切换建立时间：避免切换毛刺被当作DT就绪

            tt.tyretemp[i] = HX711_Read_Timeout(200); // 带超时读取，超时返回0(该通道未接传感器)

            CD74HC4067PWR_Unlock();
        }

        // 发布到全局变量，供HC12_Task发无线(12路胎温)
        for (int i = 0; i < TYRETEMP_SENSOR_NUM; i++)
        {
            g_tire_temp_raw[i] = tt.tyretemp[i];
        }

        // 总任务尾部的固定延时：等一个HX711转换周期(10Hz=100ms)再开始下一轮，

        // 让本轮被读走数据的HX711完成新转换

        vTaskDelay(pdMS_TO_TICKS(HX711_POLL_INTERVAL_MS));
    }
}

// ============================================================================
// Energy_Task：用电量计算任务(安时积分法)
// 原理：Q(Ah)=∫I dt，E(Wh)=∫V·I dt，以10ms为周期累加(dt用esp_timer实测，
//   调度抖动不影响积分精度)；每周期对I0/I1各平均采样ENERGY_ADC_AVG_N次，
//   用平均值积分(同时抑制ADC噪声，仪表不再在“电流数字/0”之间反复跳)
// 电流：SW1的I0(PowerIO)接TS电流传感器(0~200A -> 0.5~4.5V映射电压)，
//   映射电压经3/5分压后进ESP32-S3 ADC(12位/12dB，满量程约3.1V)：
//     V_pin = raw/4095 * 3.1V，V_map = V_pin * 5/3，
//     I(A) = (V_map - 0.5V) / 4V * 200A
// 电压：SW1的I1(TSDIANYAIO)接TS电压传感器，与电流在同一次复用器加锁内采样，
//   传感器输出0~5V对应TS 0~1000V：V_TS = V_pin / 5V * 1000V
//   (ADC 12dB衰减满量程约3.1V，可测到约620V，覆盖FSAE 600V上限)
//   采样失败时沿用最近一次有效值，超过5s未更新视为无效，只积安时不积Wh
// 积分与显示分离：死区/负值钳位只用于仪表显示(迟滞防抖)，积分用平均电流本体，
//   避免把小电流(400V下1A≈400W)长期漏计
// 采样失败(复用器锁超时)：本周期不积分、仪表保持上一有效值，不再强制显示0
// 输出：g_power_wh由TWAI_Task放进轮速/用电量报文(0x18E22117)发送；
//   g_current_a/g_power_w/g_energy_ah等全局变量供仪表发送等任务取用
// 约定：负电流(回充/再生)按0计，不扣减累计用电量；如需双向计量，
//   把current_integral的负值钳位删掉即可
// ============================================================================

#define ENERGY_DEBUG_PRINT_ENABLE 0       // 调试串口输出开关：0=关闭，1=打开
#define ENERGY_DEBUG_PRINT_EVERY_N 50     // 调试打印节流：每N个周期打印1次(10ms×50=500ms)
#define ENERGY_PERIOD_MS 10               // 积分周期：10ms(100Hz)
#define ENERGY_ADC_AVG_N 8                // 每周期每通道平均采样次数(12位ADC，8次噪声约降到1/√8)
#define ENERGY_MAX_DT_US 100000           // 单次积分最大时间差：超过100ms说明任务被长时间阻塞，
                                          // 这段电流未知，丢弃不计(防止用旧值积出错误电量)
#define TS_CURRENT_CHANNEL 0              // SW1的I0=PowerIO：TS电流传感器
#define TS_VOLTAGE_CHANNEL 1              // SW1的I1=TSDIANYAIO：TS电压传感器
#define TS_VOLTAGE_SENSOR_V_MAX 5.0f      // TS电压传感器输出满量程(V)
#define TS_VOLTAGE_SENSOR_RANGE_V 1000.0f // 传感器满量程对应的TS电压(V)
#define TS_VOLTAGE_ZERO_V 0.0121f         // TS电压零点实测值(V)：理论0V，实测0.0121V，换算前先减掉
// ADC满量程标定：实测输入490V时显示503.3V(偏高约2.7%)，按490/503.3修正：
// 3616.7×490/503.3≈3521.1mV。电压/电流/刹车共用这一标尺，各自零点单独扣除
#define ADC_FULLSCALE_MV 3521.1f        // 有效满量程电压(mV)：标称3100mV，按实测490V点标定为3521.1mV
#define TS_SENSOR_RANGE_A 200.0f        // TS电流传感器量程：0~200A
#define TS_SENSOR_V_MIN 1.0f            // 0A对应的映射电压标称值(V)
#define TS_SENSOR_V_MAX 4.5f            // 200A对应的映射电压(V)
#define TS_SENSOR_V_ZERO 1.0365f        // 0A零点实测值(V)：传感器输出(分压反推后)实测，替代理论1.0V
#define TJC_BRAKE_SENSOR_V_ZERO 0.4913f // 刹车0MPa零点实测值(V)：理论0.5V，实测0.4913V
#define TS_DIVIDER_INV (5.0f / 3.0f)    // 3/5分压的倒数：V_map = V_pin * 5/3
// 显示零区迟滞：进零区用低门限、退出门限用高门限，电流在门限附近抖动时不会反复跳0。
// 注意：死区只用于仪表显示，不参与积分(积分用平均电流本体，见Energy_Task第4步)
#define TS_CURRENT_ZERO_ENTER_A 0.5f        // 进入零区的门限：|I|<0.5A且当前已显示0→保持0
#define TS_CURRENT_ZERO_EXIT_A 1.5f         // 退出零区的门限：|I|>1.5A才显示实际电流
#define TS_CURRENT_INTEGRAL_DEADBAND_A 0.2f // 积分用的小死区(≈零点噪声)：只滤掉零点附近的噪声，
                                            // 防止噪声被负值钳位半波整流后积成虚假电量；
                                            // 不要用显示死区(0.5/1.5A)做积分，会漏计真实小电流
#define TS_VOLTAGE_MAX_AGE_US 5000000       // 电压有效期：超过5s未更新视为无效，暂停Wh积分

// 用电量全局变量：Energy_Task更新，TWAI_Task/仪表发送等任务读取(单写多读)
volatile float g_ts_voltage_v = 0.0f; // TS总电压(V)：Energy_Task经SW1 I1的ADC采样后更新
volatile int64_t g_ts_voltage_us = 0; // TS总电压最后有效采样时间戳(微秒)
volatile float g_current_a = 0.0f;    // 瞬时TS电流(A)
volatile float g_power_w = 0.0f;      // 瞬时功率(W) = V*I
volatile float g_energy_ah = 0.0f;    // 累计用电量(Ah，安时积分)
volatile float g_power_wh = 0.0f;     // 累计用电量(Wh)：TWAI_Task放进0x18E22117发送

// 读TS电流/电压的平均原始值：一次复用器加锁内切换SW1 I0/I1，
// 每通道先adc_read_stable()(50us建立+丢弃第一拍)，再连续读ENERGY_ADC_AVG_N-1次求平均。
// 平均既压ADC随机噪声(单次读数±1~2A，平均8次后约±0.3A)，又让10ms周期内的
// 电流采样更接近窗口平均值，安时积分更准。
// 采样失败(锁超时)返回false：调用方保持上一显示值并跳过本周期积分，
// 绝不把raw=0换算成0A(那会让仪表跳0、电量少计)。
static bool Energy_Read_Avg(uint16_t *raw_current, uint16_t *raw_voltage)
{
    if (CD74HC4067PWR_Lock(1000) != ESP_OK)
    {
        return false;
    }

    uint32_t sum = 0;

    CD74HC4067PWR_Channel_Select(1, TS_CURRENT_CHANNEL); // SW1：I0=PowerIO(TS电流)
    sum = adc_read_stable();                             // 切换建立+丢弃第一拍
    for (int i = 1; i < ENERGY_ADC_AVG_N; i++)
    {
        sum += adc_get_data_raw(); // 同一通道连续采样，无需再等建立
    }
    *raw_current = (uint16_t)(sum / ENERGY_ADC_AVG_N);

    sum = 0;
    CD74HC4067PWR_Channel_Select(1, TS_VOLTAGE_CHANNEL); // SW1：I1=TSDIANYAIO(TS电压)
    sum = adc_read_stable();
    for (int i = 1; i < ENERGY_ADC_AVG_N; i++)
    {
        sum += adc_get_data_raw();
    }
    *raw_voltage = (uint16_t)(sum / ENERGY_ADC_AVG_N);

    CD74HC4067PWR_Unlock();
    return true;
}

void Energy_Task(void *param)
{

    // 积分累加器用double：float只有约7位有效数字，累计值变大后加小增量会丢精度
    double ah_acc = 0.0; // 累计安时(Ah)
    double wh_acc = 0.0; // 累计瓦时(Wh)

    int64_t last_us = esp_timer_get_time();

    bool current_in_zero = true; // 显示迟滞状态：当前是否处于显示零区
    float disp_current_a = 0.0f; // 仪表显示用电流(A，经迟滞死区/负值钳位)

#if ENERGY_DEBUG_PRINT_ENABLE
    uint32_t dbg_cnt = 0; // 调试打印节流计数
#endif

    while (1)
    {
        // ---------- 1. 平均采样TS电流/电压 ----------
        uint16_t raw_current = 0;
        uint16_t raw_voltage = 0;
        bool sample_ok = Energy_Read_Avg(&raw_current, &raw_voltage);
        if (!sample_ok)
        {
            ESP_LOGW("Energy", "mux lock timeout, hold last value and skip integration");
        }

        int64_t now = esp_timer_get_time();
        int64_t dt_us = now - last_us;
        last_us = now;
        bool dt_ok = (dt_us > 0) && (dt_us <= ENERGY_MAX_DT_US); // dt异常(任务被长时间阻塞)则本段不积
        float dt_h = (dt_us > 0) ? (float)dt_us / 3600.0e6f : 0.0f;

        // ---------- 2. 原始值 -> 电流(A) ----------
        // ① ADC管脚电压：12位0~4095对应0~3.1V
        // ② 映射电压：管脚电压反推3/5分压，V_map = V_pin * 5/3
        // ③ 电流：0A标称1.0V(实测零点1.0365V)、200A->4.5V线性映射，
        //    I = (V_map - 实测零点) / (4.5V-1.0V) * 200A
        float v_pin = (float)raw_current * ADC_FULLSCALE_MV / 4095.0f; // 管脚电压(mV)
        float v_map = v_pin * TS_DIVIDER_INV;                          // 传感器映射电压(mV)
        float current_a = (v_map - TS_SENSOR_V_ZERO * 1000.0f) /
                          ((TS_SENSOR_V_MAX - TS_SENSOR_V_MIN) * 1000.0f) * TS_SENSOR_RANGE_A;

        // ---------- 3. 原始值 -> TS电压(V) ----------
        // 传感器输出0~5V对应TS 0~1000V(传感器口无分压直读，以原理图为准)：
        //   V_TS = (V_pin - 实测零点) / 5V * 1000V
        // ADC 12dB满量程约3.1V，对应TS约620V，FSAE TS上限600V足够覆盖
        if (sample_ok)
        {
            float v_pin_v = (float)raw_voltage * ADC_FULLSCALE_MV / 4095.0f / 1000.0f; // 管脚电压(V)
            g_ts_voltage_v = (v_pin_v - TS_VOLTAGE_ZERO_V) *
                             (TS_VOLTAGE_SENSOR_RANGE_V / TS_VOLTAGE_SENSOR_V_MAX);
            if (g_ts_voltage_v < 0.0f)
            {
                g_ts_voltage_v = 0.0f; // 零点以下的负值钳到0
            }
            g_ts_voltage_us = now; // 最后有效采样时间戳
        }

        // ---------- 4. 安时积分：Q += I * dt(h) ----------
        // 积分只用0.2A小死区(≈零点噪声)，不用显示的0.5/1.5A迟滞：
        // 显示死区会把真实小电流整段漏计(TS 400V时1A≈400W)。
        // 负电流(回充/再生)按0计，不扣减累计用电量。
        float current_integral = (current_a > TS_CURRENT_INTEGRAL_DEADBAND_A) ? current_a : 0.0f;
        if (sample_ok && dt_ok)
        {
            ah_acc += (double)current_integral * dt_h; // Q(Ah) += I(A) * dt(h)
        }

        // ---------- 5. 瓦时积分：E += V * I * dt(h)，电压无效时只积安时 ----------
        bool voltage_valid = (g_ts_voltage_v > 0.0f) &&
                             ((now - g_ts_voltage_us) < TS_VOLTAGE_MAX_AGE_US);
        float voltage_v = voltage_valid ? g_ts_voltage_v : 0.0f;
        float power_w = voltage_v * current_integral;
        if (sample_ok && dt_ok && voltage_valid)
        {
            wh_acc += (double)power_w * dt_h; // E(Wh) += V(V) * I(A) * dt(h)
        }

        // ---------- 6. 仪表显示值：迟滞死区 ----------
        // 进零区门限0.5A、退出门限1.5A：电流在门限附近抖动时显示不会反复跳0。
        // 采样无效时保持上一有效值(不再强制显示0)，避免仪表闪0。
        if (sample_ok)
        {
            float mag = fabsf(current_a);
            if (current_in_zero)
            {
                if (mag > TS_CURRENT_ZERO_EXIT_A)
                {
                    current_in_zero = false;
                }
            }
            else if (mag < TS_CURRENT_ZERO_ENTER_A)
            {
                current_in_zero = true;
            }

            disp_current_a = current_in_zero ? 0.0f : current_a;
            if (disp_current_a < 0.0f)
            {
                disp_current_a = 0.0f; // 回充按0显示(与“用电量只计消耗”的约定一致)
            }
            g_current_a = disp_current_a;
            g_power_w = power_w;
        }

        // ---------- 7. 更新累计量全局变量，供TWAI_Task/仪表发送等任务取用 ----------
        g_energy_ah = (float)ah_acc;
        g_power_wh = (float)wh_acc;

#if ENERGY_DEBUG_PRINT_ENABLE
        if ((++dbg_cnt % ENERGY_DEBUG_PRINT_EVERY_N) == 0)
        {
            ESP_LOGI("Energy", "raw i=%u v=%u | I=%.2fA disp=%.1fA U=%.1fV P=%.0fW | Ah=%.4f Wh=%.1f",
                     raw_current, raw_voltage, current_a, disp_current_a,
                     (double)g_ts_voltage_v, (double)power_w, ah_acc, wh_acc);
        }
#endif

        vTaskDelay(pdMS_TO_TICKS(ENERGY_PERIOD_MS)); // 10ms积分周期(100Hz)
    }
}

// 仪表显示全局变量：TWAI_Task收报后更新，TJC_Task(串口屏)等读取(单写多读)
volatile float g_motor_speed_rpm = 0.0f;     // 电机转速(rpm)：0x0CFFC6EF
volatile bool g_motor_speed_valid = false;   // 是否收到过电机转速报文(TWAI断线/未收到时恒为false)
volatile uint32_t g_motor_speed_ms = 0;      // 最近一次收到电机转速的时刻(ms)，供TJC判新鲜度
volatile float g_ctrl_temp_c = 0.0f;         // 控制器温度(℃)：0x0CFFC7EF
volatile float g_motor_temp_c = 0.0f;        // 电机温度(℃)
volatile float g_bus_voltage_v = 0.0f;       // 直流母线电压(V)
volatile float g_bus_current_a = 0.0f;       // 直流母线电流(A)
volatile float g_bms_soc = 0.0f;             // SOC(0~1)：0x18E31721
volatile uint16_t g_motor_torque_permil = 0; // 电机转矩反馈(‰)：0x0CFFC6EF状态1，TJC_Task转矩条用
volatile uint16_t g_motor_cmd_torque_permil = 0; // 电机控制命令转矩(‰)：0x08C1EF21(VCU->MCU)，SD日志用
volatile uint8_t g_motor_alarm_level = 0;    // 电机综合报警等级：0正常 1三级 2二级 3一级(0x0CFFC6EF)，TJC n16用
volatile uint16_t g_cell_max_voltage_mv = 0; // 最高电芯电压(mV)：0x18E41721
volatile uint16_t g_cell_min_voltage_mv = 0; // 最低电芯电压(mV)
volatile int16_t g_cell_max_temp_c = 0;      // 最高电芯温度(℃)
volatile int16_t g_cell_min_temp_c = 0;      // 最低电芯温度(℃)

// BMS CAN 当前硬件有故障：0=暂不处理BMS报文(0x18E31721/0x18E41721)，
// 恢复后改成1即可重新启用SOC/电芯信息更新(TJC的SOC/电芯显示此时保持0)
#define TWAI_BMS_ENABLE 0

// ---------- TWAI收发调试输出 ----------
// 1=打印发送与接收报文的解析值(逐类限频，防止刷屏调试串口)；0=关闭
// TWAI_Task已在app_main中创建，调试打印随任务自动生效
#define TWAI_DEBUG_PRINT_ENABLE 1
// 发送打印节流：10ms发送周期，每10个周期(100ms)打印一次发送内容
#define TWAI_DEBUG_TX_EVERY_N 10
// 接收打印节流：同一类报文至少间隔200ms再打印下一条
#define TWAI_DEBUG_RX_MIN_MS 200

#if TWAI_DEBUG_PRINT_ENABLE
// 每类接收报文打印限频：返回true表示该类距上次打印已超过TWAI_DEBUG_RX_MIN_MS
static bool twai_rx_dbg_due(int type)
{
    static uint32_t last_ms[TWAI_MSG_COUNT] = {0};
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if ((uint32_t)(now - last_ms[type]) < TWAI_DEBUG_RX_MIN_MS)
    {
        return false;
    }
    last_ms[type] = now;
    return true;
}
#endif

void TWAI_Task(void *param)

{

    TWAI_Init();

    while (1)

    {

        // ---------- 发送(10ms周期)：加速度+陀螺仪+轮速/转向 三条报文 ----------

        // 加速度/陀螺仪取MPU6050组件最新缓存(MPU6050_Task 100Hz更新，

        // 量程±4g/±2000°/s与协议编码8192LSB/g、16.4LSB/(°/s)一致)

        float ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps;

        MPU6050_Get_Accel_G(&ax_g, &ay_g, &az_g);

        MPU6050_Get_Gyro_DPS(&gx_dps, &gy_dps, &gz_dps);

        TWAI_Accel_t accel = {.x_g = ax_g, .y_g = ay_g, .z_g = az_g};

        TWAI_Gyro_t gyro = {.x_dps = gx_dps, .y_dps = gy_dps, .z_dps = gz_dps};

        // 轮速取TyreSpeed_Task每周期更新的全局变量(协议1km/h/bit，0~255)

        // 转向角取AS5600_Task更新的全局变量(协议1°/bit，偏移-180°，范围-180~180)

        float steer = g_steer_angle_deg;

        if (steer > 180.0f)

        {

            steer -= 360.0f; // AS5600输出[0,360)，协议要求[-180,180)
        }

        TWAI_WheelInfo_t wheel = {

            .wheel_rf_kmh = (uint8_t)g_wheel_speed_rf,

            .wheel_lf_kmh = (uint8_t)g_wheel_speed_lf,

            .steer_angle_deg = steer,

            .power_wh = g_power_wh, // 用电量(Wh)：Energy_Task安时积分结果

        };

        TWAI_Send_Multi_Message(&accel, &gyro, &wheel);

#if TWAI_DEBUG_PRINT_ENABLE
        // 发送调试：每100ms打印一次三条报文的实际内容(10Hz会刷屏，故限频)
        static uint32_t tx_dbg_cnt = 0;
        if ((++tx_dbg_cnt % TWAI_DEBUG_TX_EVERY_N) == 0)
        {
            ESP_LOGI("TWAI", "TX: accel %.2f/%.2f/%.2f g | gyro %.1f/%.1f/%.1f dps | "
                             "wheel rf=%u lf=%u km/h steer=%.1f deg power=%.1f Wh",
                     ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps,
                     (unsigned)wheel.wheel_rf_kmh, (unsigned)wheel.wheel_lf_kmh,
                     (double)wheel.steer_angle_deg, (double)wheel.power_wh);
        }
#endif

        // 10ms发送周期(三条扩展帧@250kbps约1.6ms，占带宽约16%)

        vTaskDelay(pdMS_TO_TICKS(10));

        // ---------- 接收：非阻塞排空队列，不影响10ms发送节拍 ----------

        TWAI_Msg_t msg;

        while (TWAI_Receive_Message(&msg, 0) == ESP_OK)

        {

            switch (msg.type)

            {

            case TWAI_MSG_MOTOR_CMD:

                // 控制命令转矩(‰)：VCU发给电机控制器的目标转矩，SD日志记录
                // (屏幕/仪表仍用状态1的反馈转矩，两者用途不同)
                g_motor_cmd_torque_permil = msg.data.motor_cmd.torque_permil;

#if TWAI_DEBUG_PRINT_ENABLE
                if (twai_rx_dbg_due(TWAI_MSG_MOTOR_CMD))
                {
                    ESP_LOGI("TWAI", "RX CMD: speed %.1f rpm, torque %u permil, gear %d, V %.1f",
                             msg.data.motor_cmd.speed_rpm,
                             msg.data.motor_cmd.torque_permil,
                             msg.data.motor_cmd.gear,
                             msg.data.motor_cmd.bus_voltage_v);
                }
#endif
                break;

            case TWAI_MSG_MOTOR_STATUS_1:

                g_motor_speed_rpm = msg.data.status1.speed_rpm;             // 供TJC_Task串口屏显示
                g_motor_speed_ms = (uint32_t)(esp_timer_get_time() / 1000); // 收报时刻：TJC判新鲜度
                g_motor_speed_valid = true;                                 // 已收到转速，TJC可改用换算车速

                g_motor_torque_permil = msg.data.status1.torque_permil; // 转矩‰：TJC_Task转矩条j1用
                g_motor_alarm_level = msg.data.status1.alarm_level;     // 综合报警：TJC_Task n16显示

#if TWAI_DEBUG_PRINT_ENABLE
                if (twai_rx_dbg_due(TWAI_MSG_MOTOR_STATUS_1))
                {
                    ESP_LOGI("TWAI", "RX ST1: speed %.1f rpm, torque %u permil, ready %d, alarm %d",
                             msg.data.status1.speed_rpm,
                             msg.data.status1.torque_permil,
                             msg.data.status1.controller_ready,
                             msg.data.status1.alarm_level);
                }
#endif
                break;

            case TWAI_MSG_MOTOR_STATUS_2:

                // 控制器/电机温度、母线电压电流：供TJC_Task串口屏显示
                g_ctrl_temp_c = msg.data.status2.ctrl_temp_c;

                g_motor_temp_c = msg.data.status2.motor_temp_c;

                g_bus_voltage_v = msg.data.status2.bus_voltage_v;

                g_bus_current_a = msg.data.status2.bus_current_a;

#if TWAI_DEBUG_PRINT_ENABLE
                if (twai_rx_dbg_due(TWAI_MSG_MOTOR_STATUS_2))
                {
                    ESP_LOGI("TWAI", "RX ST2: ctrl %dC, motor %dC, V %.1f, I %.1f",
                             msg.data.status2.ctrl_temp_c,
                             msg.data.status2.motor_temp_c,
                             msg.data.status2.bus_voltage_v,
                             msg.data.status2.bus_current_a);
                }
#endif
                break;

            case TWAI_MSG_BMS_STATUS_1:

                // BMS CAN 当前硬件有故障：TWAI_BMS_ENABLE=0 时暂不更新SOC；
                // TS电压已改由Energy_Task经SW1 I1的ADC采样更新，与BMS无关
#if TWAI_BMS_ENABLE
                g_bms_soc = msg.data.bms_status1.soc; // SOC(0~1)：供TJC_Task串口屏显示
#endif

#if TWAI_DEBUG_PRINT_ENABLE
                if (twai_rx_dbg_due(TWAI_MSG_BMS_STATUS_1))
                {
                    ESP_LOGI("TWAI", "RX BMS1: V %.1f, I %.1f, SOC %.1f%%",
                             msg.data.bms_status1.total_voltage_v,
                             msg.data.bms_status1.total_current_a,
                             msg.data.bms_status1.soc * 100.0f);
                }
#endif
                break;

            case TWAI_MSG_BMS_STATUS_2:

                // BMS CAN 当前硬件有故障：TWAI_BMS_ENABLE=0 时暂不更新电芯信息
#if TWAI_BMS_ENABLE
                // 电芯温度/电压：供TJC_Task串口屏显示(n13/n17/n18)
                g_cell_max_voltage_mv = msg.data.bms_status2.max_cell_voltage_mv;

                g_cell_min_voltage_mv = msg.data.bms_status2.min_cell_voltage_mv;

                g_cell_max_temp_c = msg.data.bms_status2.max_cell_temp_c;

                g_cell_min_temp_c = msg.data.bms_status2.min_cell_temp_c;
#endif
#if TWAI_DEBUG_PRINT_ENABLE
                if (twai_rx_dbg_due(TWAI_MSG_BMS_STATUS_2))
                {
                    ESP_LOGI("TWAI", "RX BMS2: cell T %d/%d C, V %u/%u mV",
                             msg.data.bms_status2.max_cell_temp_c,
                             msg.data.bms_status2.min_cell_temp_c,
                             msg.data.bms_status2.max_cell_voltage_mv,
                             msg.data.bms_status2.min_cell_voltage_mv);
                }
#endif
                break;

            default:

                break;
            }
        }
    }
}

// ============================================================================
// TJC_Task：淘晶驰X2 6寸串口屏显示任务(UART2：TX=GPIO12，RX=GPIO13，由TJC独占)
// 周期：100ms汇总一次各任务的最新数据，拼成一批TJC指令一次性发送
// (TJC协议每条指令以0xFF×3结尾，见components/TJC/TJC.h)
// 屏幕组件映射：TJC.h中的TJC_CMP_xxx宏对应屏幕工程里的组件ID，
// 布局或控件名改动只改宏，本任务不用动
// 开机流程：不判断TS电压(0.3V上电阈值已取消) -> 等屏幕播完开机动画
//   -> 扫表自检(n0/n1/j0/j1/j2从0->100->0，约1.5秒) -> 进入100ms周期数据刷新
// 刷新率：33ms周期(约30Hz)，台架实测该速率接收稳定，实际项目运行统一采用；
//   无论模拟数据还是真实传感器数据都走同一条循环，速率不变。
//   注意：一批约500字节在115200下要发43ms，30Hz超出线路带宽，实际约23Hz(串口持续满负荷)，
//   这是115200下单批500字节的物理上限；若将来要真正30Hz刷新需提高波特率或缩减每批指令
// 当前模式：TJC_SIMPLE_TEST_ENABLE=0，发送完整模拟仪表数据(真实运行后换成传感器数据，速率不变)；
//   设为1则只每秒发送"n1ss"测试字节，不发送仪表数据
// 数据源：全部读取全局变量(单写多读)：
//   车速/轮速=TyreSpeed_Task，转向=AS5600_Task，电压电流功率用电量=Energy_Task，
//   电机信息/综合报警=TWAI_Task收报更新(BMS报文暂不处理，SOC/电芯信息保持0)，刹车压力=ADCTask采集，
//   水温=ADCTask采集+NTC B=3950换算(NTC_Adc_To_Temp_C)，
//   加速度/姿态指针=MPU6050组件缓存
// 带宽估算：约25条指令×~18字节≈490字节，115200波特率下约43ms发完，
//   100ms刷新周期内可发完，稳定10Hz刷新；9600下约510ms，慢到不可用
//   (见TJC.h的TJC_UART_BAUD说明)
// ============================================================================
// 实际项目运行刷新周期：33ms(≈30Hz)，台架已验证该速率下接收端稳定
// 历史验证档位：1000(1Hz)/500/200/100；注意1批约25条指令×~20字节≈500字节，
//   115200下需约43ms发完，所以请求30Hz时UART2实际只能跑到约23Hz，
//   TX缓冲(1024字节)写满后uart_write_bytes会阻塞，自动限速到线路带宽
#define TJC_UPDATE_PERIOD_MS 33
#define TJC_BOOT_DELAY_MS 0     // 上电后不再等待，立即开始刷新仪表(屏幕开机动画期间丢的指令由后续周期刷新补上)
#define TJC_BOOT_SWEEP_ENABLE 1 // 1=保留1.5秒开机扫表动画(只去掉前面5秒等待)；0=跳过扫表直接刷真实数据

// ---------- 简单链路测试模式(当前关闭) ----------
// 1=不再轮询整套仪表数据，只按固定周期发送一条字面测试指令，用于单独验证
//   ESP32->屏幕链路/抓串口波形；内容随意(屏幕工程里没有这个组件，无实际含义)，
//   自动补0xFF×3结尾。0=恢复下面的完整仪表数据刷新
#define TJC_SIMPLE_TEST_ENABLE 0
#define TJC_SIMPLE_TEST_PAYLOAD "n1ss" // 字面测试字节(随机字符，无屏幕语义)
#define TJC_SIMPLE_TEST_PERIOD_MS 1000 // 发送周期：1秒
#define TJC_BAUD_HANDSHAKE_ROUNDS 1    // 上电握手轮数：一轮依次按115200/38400/9600尝试切到115200，尽快开始刷表
#define TJC_BAUD_HANDSHAKE_GAP_MS 300  // 每轮波特率握手之间的间隔
// 屏幕上电特征码监听：屏幕program.s里有 printh 00 00 00 ff ff ff 88 ff ff ff，
// 屏幕每次上电都会在TX按program.s里baud=的速率发这10个字节。
// 要求program.s里也写baud=115200(与固件一致)，否则特征码会以旧速率发出，UART2按115200收就是乱码、匹配不到
// (上电后固件握手会把屏幕当前波特率切到115200，但特征码只在开机那一瞬间发一次)。
// ESP32在UART2 RX上找它：收到 = 屏幕TX->GPIO13链路通、屏幕确实在运行这个工程；收不到 = 查屏幕TX接线/共地。
#define TJC_RX_SNIFF_ENABLE 1
// TSDIANYAIO(ADC I1)的0.3V上电判断已取消：当前只调试TJC，不读ADC、不看TS电压
#define TJC_SWEEP_STEP_MS 50 // 扫表动画步进：50ms×30步=1.5秒
#define TJC_SWEEP_STEPS 30   // 0->100->0三角波步数

// 表盘量程/坐标换算系数(画板标注，屏幕布局变动只改这里)
#define TJC_RPM_MAX 5500.0f // 转速进度条满量程(电机转速RPM)

// ---------- 电机转速 <-> 车速换算(后轮，43:11减速增扭) ----------
// 电机动力经43:11减速齿轮增扭后传到后轮：后轮转速 = 电机转速 × 11/43。
// 18寸轮胎周长 C=1.43632m，于是：
//   1km/h 对应后轮 1000/(60×C) ≈ 11.6036 rpm
//   1km/h 对应电机 11.6036 × 43/11 ≈ 45.3595 rpm
// 例：电机1000rpm→22.05km/h，3000rpm→66.14km/h，5500rpm(满量程)→121.25km/h
#define MOTOR_GEAR_MOTOR_TEETH 11 // 电机侧齿轮齿数
#define MOTOR_GEAR_WHEEL_TEETH 43 // 后轮侧齿轮齿数(减速增扭)
#define WHEEL_RPM_PER_KMH (1000.0f / (60.0f * TYRE_CIRCUM_M)) // ≈11.6036 rpm/(km/h)
#define MOTOR_RPM_PER_KMH (WHEEL_RPM_PER_KMH * MOTOR_GEAR_WHEEL_TEETH / MOTOR_GEAR_MOTOR_TEETH) // ≈45.3595 rpm/(km/h)
// TWAI转速有效期：超过该时间没收到0x0CFFC6EF就回退到轮速，防止CAN断线后表显停在上次值
#define TJC_TWAI_SPEED_TIMEOUT_MS 500

// ---------- 统一车速调试输出 ----------
// 1=把TJC实际使用的车速(轮速或TWAI转速换算值)打印到调试串口；0=关闭
#define TJC_SPEED_DEBUG_ENABLE 1
#define TJC_SPEED_DEBUG_MIN_MS 500   // 打印节流：每500ms一条，避免30Hz刷新刷屏
#define TJC_BRAKE_MPA_MAX 4.0f       // 刹车压力进度条满量程(MPa)
#define TJC_BRAKE_SENSOR_V_SPAN 4.0f // 压力传感器输出范围：0.5~4.5V
#define TJC_BRAKE_SENSOR_MPA 10.0f   // 压力传感器量程：0~10MPa
#define TJC_G_FULL 2.0f              // 加速度指针满量程(±2g，超过爆表)
#define TJC_ANGLE_FULL 2.0f          // 姿态指针满量程(±2°，超过爆表)
#define TJC_P1_Y_CENTER 265          // 加速度指针Y：200(2g向前)~330(2g向后)
#define TJC_P1_Y_SPAN 65
#define TJC_P1_X_CENTER 90 // 加速度指针X：25(2g向左)~155(2g向右)
#define TJC_P1_X_SPAN 65
#define TJC_P4_Y_CENTER 260 // 角度指针p4的Y：195(2°俯视)~325(2°仰视)
#define TJC_P4_Y_SPAN 65
#define TJC_P4_X_CENTER 840 // 角度指针p4的X：775(2°左滚)~905(2°右滚)
#define TJC_P4_X_SPAN 65

// ---------- 调试串口镜像 ----------
// 把发给TJC屏幕的指令同步打印到调试串口，便于对照屏幕工程检查组件名/数值是否发对。
// 指令尾的0xFF×3换成'|'显示，避免二进制字符把串口搞乱。
// 当前0：真实数据模式下TWAI/AS5600/HC-12调试输出占用调试串口，屏幕镜像会让串口
// 刷屏混在一起；需要检查屏幕指令内容时再改回1
#define TJC_DEBUG_PRINT_ENABLE 0
// 刷新批打印比例：每N批打印1次。1=每批都打印；高速压测时必须>1：
// 一批约500字节，30Hz全打约15KB/s，会超过115200调试串口(约11.5KB/s)把任务拖慢，
// 这里每10批打1次(约2Hz、1KB/s)，既能看内容又不干扰屏幕串口的实际速率
#define TJC_DEBUG_PRINT_EVERY_N 10

// ---------- 模拟数据模式(台架无传感器调试用) ----------
// 1=用随周期变化的假数据驱动整屏(数值/指针在动=ESP32->屏幕刷新链路正常)；
// 0=读真实传感器全局变量(实际项目运行模式)
#define TJC_SIM_ENABLE 0

#if TJC_DEBUG_PRINT_ENABLE
// 发送自检：一批指令的最后一条也必须以0xFF×3结尾，
// 否则屏幕会把这条指令当参数吞掉(淘晶驰协议的硬性要求)，这里发现就报警
static void TJC_Debug_Check_Tail(const char *buf)
{
    size_t n = strlen(buf);
    if (n < 3 || (uint8_t)buf[n - 1] != 0xFF ||
        (uint8_t)buf[n - 2] != 0xFF || (uint8_t)buf[n - 3] != 0xFF)
    {
        ESP_LOGW("TJC", "tail is not 0xFF x3, screen may ignore this batch");
    }
}

static void TJC_Debug_Log_Sent(const char *buf)
{
    char out[640]; // 一批指令约500字节，超长截断，不影响实际发送
    size_t j = 0;
    for (size_t i = 0; buf[i] != '\0' && j < sizeof(out) - 1; i++)
    {
        out[j++] = (buf[i] == '\xff') ? '|' : buf[i];
    }
    out[j] = '\0';
    ESP_LOGI("TJC", "TX %s", out);
}

// 首批附一份HEX镜像：串口工具"HEX模式"能通、字符模式不通时，用来逐字节对照。
// 固件发的就是HEX模式的等价字节流：ASCII命令 + 原始0xFF×3
// (字符模式打不出0xFF字节，只能发"\xff"这4个可见字符，屏幕永远等不到指令结尾)，
// 这里打出来应看到每条指令末尾都是 FF FF FF
static void TJC_Debug_Log_Hex(const char *buf)
{
    char out[3 * 96 + 2]; // 前96字节足够覆盖前几条指令及其结尾
    size_t n = strlen(buf);
    if (n > 96)
    {
        n = 96;
    }
    size_t j = 0;
    for (size_t i = 0; i < n; i++)
    {
        j += (size_t)sprintf(out + j, "%02X ", (uint8_t)buf[i]);
    }
    out[j] = '\0';
    ESP_LOGI("TJC", "HEX(first %u bytes): %s", (unsigned)n, out);
}
#endif

#if TJC_RX_SNIFF_ENABLE
// 屏幕上电特征码(屏幕program.s：printh 00 00 00 ff ff ff 88 ff ff ff)
static const uint8_t TJC_SCREEN_BOOT_SIG[10] = {0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x88, 0xFF, 0xFF, 0xFF};

// 从UART2 RX取数据做10字节滑动窗口匹配；本批数据里出现屏幕上电特征码返回true
static bool TJC_Rx_Sniff_Boot_Signature(void)
{
    static uint8_t win[10]; // 最近10个RX字节
    static int fill = 0;
    uint8_t ch;
    bool found = false;

    while (uart_read_bytes(UART_NUM_2, &ch, 1, 0) == 1)
    {
        if (fill < (int)sizeof(win))
        {
            win[fill++] = ch;
        }
        else
        {
            memmove(win, win + 1, sizeof(win) - 1);
            win[sizeof(win) - 1] = ch;
        }
        if (fill == (int)sizeof(win) && memcmp(win, TJC_SCREEN_BOOT_SIG, sizeof(win)) == 0)
        {
            found = true;
        }
    }
    return found;
}
#endif

#if TJC_BOOT_SWEEP_ENABLE
// 开机扫表动画：n0/n1/j0/j1/j2从0->100->0(画板：约1.5秒，开机自检样式)
static void TJC_Boot_Sweep(void)
{
    for (int i = 0; i <= TJC_SWEEP_STEPS; i++)
    {
        // 三角波：0->100->0，共30步
        int v = (i <= TJC_SWEEP_STEPS / 2)
                    ? (i * 100 / (TJC_SWEEP_STEPS / 2))
                    : ((TJC_SWEEP_STEPS - i) * 100 / (TJC_SWEEP_STEPS / 2));
        char buf[128];
        buf[0] = '\0';
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_SPEED_KMH, v);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_BRAKE_BAR, v);    // j0 刹车
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_BRAKE_NUM, v);    // n1 刹车数值(与j0绑定)
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_THROTTLE_BAR, v); // j1 油门
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_REAR_RPM_BAR, v); // j2 转速条
        TJC_Send_Buf(buf);
#if TJC_DEBUG_PRINT_ENABLE
        TJC_Debug_Check_Tail(buf); // 自检0xFF×3结尾
        TJC_Debug_Log_Sent(buf);
#endif
        vTaskDelay(pdMS_TO_TICKS(TJC_SWEEP_STEP_MS));
    }
}
#endif // TJC_BOOT_SWEEP_ENABLE

// 数值限幅到[min,max](指针爆表：超出量程顶在表盘端点)
static int TJC_Clamp(int v, int min, int max)
{
    if (v < min)
    {
        return min;
    }
    if (v > max)
    {
        return max;
    }
    return v;
}

#if TJC_SIM_ENABLE
// ============ 模拟数据波形工具(仅TJC_SIM_ENABLE=1时编译) ============
// 三角波0~100：每period步到达峰值，2*period步一个完整来回(100ms/步，period=100约20s)
static int TJC_Sim_Triangle(uint32_t tick, uint32_t period)
{
    uint32_t phase = tick % (2 * period);
    return (int)((phase <= period ? phase : 2 * period - phase) * 100 / period);
}

// 正弦/余弦波：2*period步一圈，返回±amp
static float TJC_Sim_Sine(uint32_t tick, uint32_t period, float amp)
{
    return amp * sinf(2.0f * 3.14159265f * (float)(tick % (2 * period)) / (float)(2 * period));
}

static float TJC_Sim_Cos(uint32_t tick, uint32_t period, float amp)
{
    return amp * cosf(2.0f * 3.14159265f * (float)(tick % (2 * period)) / (float)(2 * period));
}
#endif

// ============ 原始HEX回放探针 ============
// 串口线上只有字节，"字符模式/HEX模式"只是PC串口助手的输入解析方式。
// 用户已确认：串口助手HEX模式发 n0.val=666、j0.val=66 这串字节屏幕有反应。
// 这里把这串字节原样(直接uart_write_bytes，不经过任何拼字符串逻辑)从UART2回放，
// 用来单独判断 ESP32(GPIO12) -> 屏幕RX 这条链路：
//   屏幕显示666/66       = 链路通，问题在后续指令内容/时序
//   屏幕毫无变化         = 查GPIO12到屏幕RX的线、4P座顺序(VCC/TX/RX/GND)、共地
// 简单测试模式下关闭：上电后只保留波特率握手+周期测试字节，不再发666/66
#define TJC_RAW_HEX_PROBE_ENABLE 0

#if TJC_RAW_HEX_PROBE_ENABLE
static const uint8_t TJC_RAW_HEX_PROBE[] = {
    'n',
    '0',
    '.',
    'v',
    'a',
    'l',
    '=',
    '6',
    '6',
    '6',
    0xFF,
    0xFF,
    0xFF, // n0.val=666
    'j',
    '0',
    '.',
    'v',
    'a',
    'l',
    '=',
    '6',
    '6',
    0xFF,
    0xFF,
    0xFF, // j0.val=66
};

// 原样回放已确认能显示的HEX字节：重复5次(200ms间隔)，防止第一包正好落在
// 握手/冲缓冲的过渡期被屏幕吞掉；随后停1.5秒再进扫表，留时间肉眼确认666
static void TJC_Send_Raw_Hex_Probe(void)
{
    ESP_LOGI("TJC", "raw HEX probe: n0.val=666 / j0.val=66 (exact bytes confirmed with PC HEX mode) x5");
    for (int i = 0; i < 5; i++)
    {
        uart_write_bytes(UART_NUM_2, TJC_RAW_HEX_PROBE, sizeof(TJC_RAW_HEX_PROBE));
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    vTaskDelay(pdMS_TO_TICKS(1500)); // 停1.5秒：屏幕若有反应应能看到666
}
#endif

// ============ NTC水温换算(10K NTC，B=3950) ============
// 电路(常见接法，以原理图为准)：V_REF -> R_DIV -> ADC节点 -> NTC -> GND
//   V_adc = V_REF×R_ntc/(R_DIV+R_ntc) -> R_ntc = R_DIV×V_adc/(V_REF-V_adc)
//   Beta公式：T(K) = 1/(1/T0 + ln(R/R0)/B)
// 若实际电路是NTC在上、R_DIV在下，把R_ntc公式换成
//   R_DIV×(V_REF-V_adc)/V_adc 即可
#define NTC_B 3950.0f        // NTC B值(25/85℃)
#define NTC_R0 10000.0f      // 25℃标称阻值(Ω)
#define NTC_T0 298.15f       // 25℃(开尔文)
#define NTC_R_DIV 10000.0f   // 分压电阻(Ω)，以原理图为准
#define NTC_V_REF_MV 3300.0f // 分压上拉电压(mV)，以原理图为准

// ADC原始值 -> 水温(℃)；接近开路/短路时返回-100表示数据无效
static float NTC_Adc_To_Temp_C(uint16_t raw)
{
    float v_mv = (float)raw * ADC_FULLSCALE_MV / 4095.0f; // ADC管脚电压(mV)
    // 12dB满量程仅3.1V：开路时节点3.3V被ADC截断在3100mV(raw=4095)，
    // 所以开路检测用raw阈值：raw>=4030(≈3050mV≈-22℃)判为开路。
    // 代价：传感器正常但水温低于-22℃时也会显示-100(赛车运行工况不会出现)
    if (v_mv <= 50.0f || raw >= 4030)
    {
        return -100.0f; // 短路(≈0V)或开路(≈3.3V被截断)：传感器断线
    }
    float r_ntc = NTC_R_DIV * v_mv / (NTC_V_REF_MV - v_mv);
    float t_k = 1.0f / (1.0f / NTC_T0 + logf(r_ntc / NTC_R0) / NTC_B);
    return t_k - 273.15f;
}

#if ADC_DEBUG_PRINT_ENABLE
// ADC调试输出：五路原始值 + 按现有量程换算后的物理量。
// 换算公式与Energy_Task(TS电压/电流)、TJC_Task(T2刹车/水温)保持一致，仅用于调试观察
static void ADC_Debug_Print(const adc_data_t *adc)
{
    // I0=PowerIO(TS电流)：管脚电压反推3/5分压，1.0V零点(实测1.0365V)→0A、4.5V→200A
    float cur_map_mv = (float)adc->adc[0] * ADC_FULLSCALE_MV / 4095.0f * TS_DIVIDER_INV;
    float cur_a = (cur_map_mv - TS_SENSOR_V_ZERO * 1000.0f) /
                  ((TS_SENSOR_V_MAX - TS_SENSOR_V_MIN) * 1000.0f) * TS_SENSOR_RANGE_A;
    // 这里保留原始换算值(含负值)：调试就是要看真实读数/噪声，
    // 仪表显示的迟滞死区在Energy_Task里只作用于g_current_a
    // I1=TSDIANYAIO(TS电压)：0~5V对应0~1000V(减实测零点)
    float ts_v = ((float)adc->adc[1] * ADC_FULLSCALE_MV / 4095.0f / 1000.0f - TS_VOLTAGE_ZERO_V) *
                 (TS_VOLTAGE_SENSOR_RANGE_V / TS_VOLTAGE_SENSOR_V_MAX);
    if (ts_v < 0.0f)
    {
        ts_v = 0.0f; // 零点以下按0
    }
    // I2=BRAKEIO(制动)：标称0.5~4.5V对应0~10MPa(减实测零点)，输出单位Pa
    float brk_v = (float)adc->adc[2] * ADC_FULLSCALE_MV / 4095.0f / 1000.0f;
    float brk_pa = (brk_v - TJC_BRAKE_SENSOR_V_ZERO) / TJC_BRAKE_SENSOR_V_SPAN *
                   TJC_BRAKE_SENSOR_MPA * 1000000.0f; // MPa→Pa
    if (brk_pa < 0.0f)
    {
        brk_pa = 0.0f; // 刹车压力不可能为负，零点以下按0
    }

    ESP_LOGI("ADC", "raw i0=%u i1=%u i2=%u i3=%u i4=%u | TS %.1fV %.1fA | brake %.0fPa | water %.1f/%.1fC",
             adc->adc[0], adc->adc[1], adc->adc[2], adc->adc[3], adc->adc[4],
             ts_v, cur_a, brk_pa,
             NTC_Adc_To_Temp_C(adc->adc[3]), NTC_Adc_To_Temp_C(adc->adc[4]));
}
#endif

void TJC_Task(void *param)
{
    TJC_Init(); // UART2驱动安装(GPIO12 TX / GPIO13 RX)

    // 启动时打印实际生效的引脚角色，便于对照接线：屏幕TX->GPIO13(RX)，屏幕RX<-GPIO12(TX)
    ESP_LOGI("TJC", "uart2 ready: TX=GPIO12, RX=GPIO13, %dbaud", TJC_UART_BAUD);

#if TJC_RX_SNIFF_ENABLE
    // 屏幕若刚上电，特征码可能已经躺在RX缓冲里，先扫一遍(驱动装得晚就扫不到，不影响后续)
    bool sig_seen = TJC_Rx_Sniff_Boot_Signature();
    if (sig_seen)
    {
        ESP_LOGI("TJC", "screen boot signature OK: screen TX->GPIO13 link works");
    }
#endif

    // 开机上电不再等待屏幕动画(TJC_BOOT_DELAY_MS=0)：屏幕动画期间丢掉的指令
    // 由30Hz周期刷新自动补上，画面一就绪就能看到真实数据
    vTaskDelay(pdMS_TO_TICKS(TJC_BOOT_DELAY_MS));

    // 0.3V TS电压上电判断已取消：当前只调试TJC，不读ADC I1、不判高压，
    // 上电无条件进入握手+周期刷新(台架只给12V也能正常出画面)
    ESP_LOGI("TJC", "boot: TS voltage check disabled -> baud handshake + sweep + dashboard");

    // 屏幕可能停在三种速率之一：115200(program.s已改) / 38400(program.s旧值) /
    // 9600(出厂默认，program.s没写baud时)。TJC_Baud_Handshake()每轮依次按这三个
    // 速率各发"baud=115200"，只有速率对上的那遍会被屏幕执行(其余是无害乱码)，
    // 不用管屏幕现在到底是哪个速率，几轮下来总会命中并切到115200。
    for (int i = 0; i < TJC_BAUD_HANDSHAKE_ROUNDS; i++)
    {
        TJC_Baud_Handshake();
        vTaskDelay(pdMS_TO_TICKS(TJC_BAUD_HANDSHAKE_GAP_MS));
    }
    // 发一个0xff×3冲掉屏幕解析缓存残留(防止上电前收到的不完整字节留在屏幕缓存里)，
    // 然后做自检扫表(由TJC_BOOT_SWEEP_ENABLE控制)，最后进入30Hz周期数据刷新。
    TJC_Send_Buf("\xff\xff\xff");
    vTaskDelay(pdMS_TO_TICKS(50)); // 留50ms让屏幕处理完这条空指令

#if TJC_RAW_HEX_PROBE_ENABLE
    // 先回放用户用串口助手HEX模式验证过的同一串字节，单独验证ESP32->屏幕RX链路
    TJC_Send_Raw_Hex_Probe();
#endif

#if !TJC_SIMPLE_TEST_ENABLE && TJC_BOOT_SWEEP_ENABLE
    TJC_Boot_Sweep(); // 扫表自检(简单测试模式/已禁用扫表时跳过，直接进入周期刷新)
#endif

#if TJC_SIMPLE_TEST_ENABLE
    // ============ 简单链路测试模式 ============
    // 不拼整套仪表数据，只按固定周期发送一条字面测试指令(自动补0xFF×3结尾)，
    // 用于单独验证 ESP32 -> 屏幕 链路。恢复完整仪表刷新：TJC_SIMPLE_TEST_ENABLE 改回 0
    ESP_LOGI("TJC", "simple test mode: send \"%s\" every %d ms", TJC_SIMPLE_TEST_PAYLOAD,
             TJC_SIMPLE_TEST_PERIOD_MS);
    while (1)
    {
        const char test_buf[] = TJC_SIMPLE_TEST_PAYLOAD "\xff\xff\xff";
        TJC_Send_Buf(test_buf);

#if TJC_DEBUG_PRINT_ENABLE
        TJC_Debug_Check_Tail(test_buf); // 自检0xFF×3结尾
        TJC_Debug_Log_Sent(test_buf);   // 镜像打印：TX n1ss|||
#endif

#if TJC_RX_SNIFF_ENABLE
        // 顺带监听屏幕发来的数据(纯被动接收，不影响发送)
        if (TJC_Rx_Sniff_Boot_Signature() && !sig_seen)
        {
            sig_seen = true;
            ESP_LOGI("TJC", "screen boot signature OK: screen TX->GPIO13 link works");
        }
#endif

        vTaskDelay(pdMS_TO_TICKS(TJC_SIMPLE_TEST_PERIOD_MS));
    }
#else
    char buf[1024]; // 一批指令的拼接缓冲：23条指令约450字节，1024足够

#if TJC_DEBUG_PRINT_ENABLE
    uint32_t dbg_send_cnt = 0; // 调试镜像计数：每TJC_DEBUG_PRINT_EVERY_N批打印一次
#endif

    while (1)
    {
        buf[0] = '\0';

#if TJC_SIM_ENABLE
        // ---------- 模拟数据(台架无传感器调试用) ----------
        // 传感器任务全部未使能，全局变量恒为0，屏幕显示全0无法判断100ms刷新链路是否正常。
        // 这里按周期生成一组随时间变化的假数据驱动整屏：数值/指针在动即说明
        // ESP32->屏幕链路与周期刷新都正常。恢复真实传感器任务后把TJC_SIM_ENABLE改0。
        static uint32_t sim_tick = 0;
        sim_tick++;
        int sim_tri = TJC_Sim_Triangle(sim_tick, 100);          // 三角波0~100(约20s一个来回)
        int sim_tri2 = TJC_Sim_Triangle(sim_tick + 50, 100);    // 相位错开50步(约5s)
        g_fused_speed_kmh = sim_tri * 1.2f;                     // 车速0~120km/h
        g_motor_speed_rpm = sim_tri2 * 55.0f;                   // 电机转速0~5500rpm
        g_motor_torque_permil = (uint16_t)(sim_tri * 10);       // 转矩0~1000‰
        g_steer_angle_deg = TJC_Sim_Sine(sim_tick, 100, 30.0f); // 转向±30°
        g_ts_voltage_v = 100.0f + sim_tri * 5.0f;               // TS电压100~600V
        g_current_a = sim_tri2 * 1.5f;                          // TS电流0~150A
        g_power_wh += 0.5f;                                     // 用电量持续累加
        g_motor_temp_c = 30.0f + sim_tri * 0.4f;                // 电机温度30~70℃
        g_ctrl_temp_c = 25.0f + sim_tri2 * 0.35f;               // 电控温度25~60℃
        g_cell_max_temp_c = (int16_t)(28 + sim_tri * 0.3f);     // 电芯最高温28~58℃
        g_cell_min_temp_c = (int16_t)(25 + sim_tri2 * 0.2f);    // 电芯最低温25~45℃
        g_motor_alarm_level = 0;
#endif

        // 转向角转[-180,180)：AS5600输出[0,360)
        float steer = g_steer_angle_deg;
        if (steer > 180.0f)
        {
            steer -= 360.0f;
        }

        // ---------- 指针坐标(画板标注坐标，2g/2°满量程，超过爆表) ----------
        // MPU6050轴按车轴安装(见MPU6050.h轴交换配置)：ax=前进，ay=左(右手系)
        float ax_g, ay_g, az_g, roll_deg, pitch_deg;
#if TJC_SIM_ENABLE
        // 模拟IMU：±1g摆动让加速度指针绕表盘画圈 + ±1.5°姿态摆动
        ax_g = TJC_Sim_Sine(sim_tick, 100, 1.0f);
        ay_g = TJC_Sim_Cos(sim_tick, 100, 1.0f);
        az_g = 0.0f;
        (void)az_g; // 总G值只算XY面，Z轴不用；显式标记防未使用告警
        roll_deg = TJC_Sim_Sine(sim_tick + 25, 100, 1.5f);
        pitch_deg = TJC_Sim_Cos(sim_tick + 25, 100, 1.5f);
#else
        MPU6050_Get_Accel_G(&ax_g, &ay_g, &az_g);
        MPU6050_Get_Attitude(&roll_deg, &pitch_deg);
#endif

        // p1加速度指针：p1.y=265-ax/2g*65(2g向前=200)，p1.x=90-ay/2g*65(2g向左=25)
        int p1y = TJC_Clamp((int)(TJC_P1_Y_CENTER - ax_g / TJC_G_FULL * TJC_P1_Y_SPAN),
                            TJC_P1_Y_CENTER - TJC_P1_Y_SPAN, TJC_P1_Y_CENTER + TJC_P1_Y_SPAN);
        int p1x = TJC_Clamp((int)(TJC_P1_X_CENTER - ay_g / TJC_G_FULL * TJC_P1_X_SPAN),
                            TJC_P1_X_CENTER - TJC_P1_X_SPAN, TJC_P1_X_CENTER + TJC_P1_X_SPAN);
        // p4角度指针：p4.y=260+pitch/2°*65(2°仰视=325)，p4.x=840+roll/2°*65(2°右滚=905)
        int p4y = TJC_Clamp((int)(TJC_P4_Y_CENTER + pitch_deg / TJC_ANGLE_FULL * TJC_P4_Y_SPAN),
                            TJC_P4_Y_CENTER - TJC_P4_Y_SPAN, TJC_P4_Y_CENTER + TJC_P4_Y_SPAN);
        int p4x = TJC_Clamp((int)(TJC_P4_X_CENTER + roll_deg / TJC_ANGLE_FULL * TJC_P4_X_SPAN),
                            TJC_P4_X_CENTER - TJC_P4_X_SPAN, TJC_P4_X_CENTER + TJC_P4_X_SPAN);

        // ---------- 轮速信息统一来源 ----------
        // 默认用车速(轮速传感器两轮脉冲平均)；一旦收到TWAI电机转速，就按43:11齿比
        // 换算成车速优先使用。n0车速与j2转速条共用这个车速，保证两处显示一致。
        uint32_t speed_now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        bool speed_from_twai = g_motor_speed_valid &&
                               (uint32_t)(speed_now_ms - g_motor_speed_ms) <= TJC_TWAI_SPEED_TIMEOUT_MS;
        float speed_kmh = speed_from_twai
                              ? (g_motor_speed_rpm / MOTOR_RPM_PER_KMH) // 电机转速(rpm) -> 车速(km/h)
                              : g_fused_speed_kmh;

#if TJC_SPEED_DEBUG_ENABLE
        // 调试串口打印TJC实际显示的车速及来源：wheel=轮速，TWAI=电机转速换算
        static uint32_t s_speed_dbg_ms = 0;
        if ((uint32_t)(speed_now_ms - s_speed_dbg_ms) >= TJC_SPEED_DEBUG_MIN_MS)
        {
            s_speed_dbg_ms = speed_now_ms;
            ESP_LOGI("TJC", "speed %.1f km/h (%s | wheel %.1f km/h, motor %.0f rpm)",
                     speed_kmh, speed_from_twai ? "TWAI" : "wheel",
                     g_fused_speed_kmh, g_motor_speed_rpm);
        }
#endif

        // ---------- 进度条百分比(画板标注，只传数字即可) ----------
        // j2转速条：统一由车速反推电机转速(×43/11齿比，rpm=km/h×45.36)，再/5500RPM×100
        int rpm_pct = TJC_Clamp((int)(speed_kmh * MOTOR_RPM_PER_KMH / TJC_RPM_MAX * 100.0f), 0, 100);
        // j1油门：转矩指令值变为百分比(‰/1000×100 = ‰/10)
        int torque_pct = TJC_Clamp((int)(g_motor_torque_permil / 10), 0, 100);
        // j0刹车压力：ADC I2(BRAKEIO)，0.5~4.5V对应0~10MPa，未经分压，
        // 预设4MPa满量程：MPa=(V-0.5)/4×10，pct=MPa/4×100
#if TJC_SIM_ENABLE
        int brake_pct = TJC_Sim_Triangle(sim_tick + 75, 100); // 模拟刹车压力0~100%
#else
        float brake_v = (float)adc_snapshot(2) * ADC_FULLSCALE_MV / 4095.0f / 1000.0f;
        int brake_pct = TJC_Clamp((int)((brake_v - TJC_BRAKE_SENSOR_V_ZERO) / TJC_BRAKE_SENSOR_V_SPAN *
                                        TJC_BRAKE_SENSOR_MPA / TJC_BRAKE_MPA_MAX * 100.0f),
                                  0, 100);
#endif

#if TJC_SIM_ENABLE
        // 模拟水温(真实水温走NTC查表，模拟模式直接给40~90℃)
        int water_i3_c = 40 + TJC_Sim_Triangle(sim_tick, 100) / 2;          // 40~90℃
        int water_i4_c = 40 + TJC_Sim_Triangle(sim_tick + 50, 100) * 2 / 5; // 40~80℃
#else
        int water_i3_c = (int32_t)NTC_Adc_To_Temp_C(adc_snapshot(3));
        int water_i4_c = (int32_t)NTC_Adc_To_Temp_C(adc_snapshot(4));
#endif

        // ---------- 拼接指令(缓冲放不下时该条自动丢弃，正常不会发生) ----------
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_SPEED_KMH, (int32_t)speed_kmh); // 统一车速(轮速/TWAI换算)
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_MOTOR_ALARM, (int32_t)g_motor_alarm_level);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_REAR_RPM_BAR, rpm_pct);                        // j2 转速条
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_THROTTLE_BAR, torque_pct);                     // j1 油门
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_TORQUE_PCT, torque_pct);                       // n2 与j1同等发送
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_BRAKE_BAR, brake_pct);                         // j0 刹车压力
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_BRAKE_NUM, brake_pct);                         // n1 刹车数值(与j0绑定)
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_TS_VOLT_X, (int32_t)(g_ts_voltage_v * 10.0f)); // 浮点1位小数×10
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_TS_CURR_X, (int32_t)(g_current_a * 10.0f));    // 浮点1位小数×10
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_ENERGY_WH, (int32_t)g_power_wh);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_STEER_DEG, (int32_t)steer);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_WATER_I3, water_i3_c);                     // ℃
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_WATER_I4, water_i4_c);                     // ℃
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_BATTERY_TEMP, (int32_t)g_cell_max_temp_c); // n11 电池温度(取最高电芯温度)
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_MOTOR_TEMP, (int32_t)g_motor_temp_c);      // n13 电机温度
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_CTRL_TEMP, (int32_t)g_ctrl_temp_c);        // n15 电控温度
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_CELL_T_MAX, (int32_t)g_cell_max_temp_c);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_CELL_T_MIN, (int32_t)g_cell_min_temp_c);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_SD_STATUS, (g_sd_ret == ESP_OK) ? 0 : 1); // n10 SD状态：1=挂载失败，0=正常
        TJC_Append_Attr(buf, sizeof(buf), TJC_CMP_ACCEL_PTR, "x", p1x);
        TJC_Append_Attr(buf, sizeof(buf), TJC_CMP_ACCEL_PTR, "y", p1y);
        TJC_Append_Attr(buf, sizeof(buf), TJC_CMP_ATT_PTR, "x", p4x);
        TJC_Append_Attr(buf, sizeof(buf), TJC_CMP_ATT_PTR, "y", p4y);
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_TOTAL_G_X,
                       (int32_t)(sqrtf(ax_g * ax_g + ay_g * ay_g) * 100.0f)); // 浮点2位小数×100
        TJC_Append_Num(buf, sizeof(buf), TJC_CMP_TOTAL_ANG_X,
                       (int32_t)(sqrtf(roll_deg * roll_deg + pitch_deg * pitch_deg) * 100.0f));

        // 一次性发送整批指令(单次uart_write_bytes)
        TJC_Send_Buf(buf);

#if TJC_DEBUG_PRINT_ENABLE
        // 每批都自检0xFF×3结尾；镜像打印每N批1次(见TJC_DEBUG_PRINT_EVERY_N)
        TJC_Debug_Check_Tail(buf);
        if ((++dbg_send_cnt % TJC_DEBUG_PRINT_EVERY_N) == 0)
        {
            TJC_Debug_Log_Sent(buf);
        }
        if (dbg_send_cnt == 1)
        {
            TJC_Debug_Log_Hex(buf); // 首批打HEX，和串口工具HEX模式逐字节对照
        }
#endif

#if TJC_RX_SNIFF_ENABLE
        // 持续监听屏幕发来的数据：捕获到上电特征码说明屏幕TX->GPIO13链路通(打一次即可)
        if (TJC_Rx_Sniff_Boot_Signature() && !sig_seen)
        {
            sig_seen = true;
            ESP_LOGI("TJC", "screen boot signature OK: screen TX->GPIO13 link works");
        }
#endif

        vTaskDelay(pdMS_TO_TICKS(TJC_UPDATE_PERIOD_MS)); // 实际项目刷新周期：30Hz
    }
#endif // TJC_SIMPLE_TEST_ENABLE
}

// ============================================================================
// HC12_Task：无线数据发送任务(UART1 GPIO10 TX -> HC-12无线串口模块)
// 周期：500ms拼一帧key:value数据(约260字节)经HC-12发给PC端(JavaReadUart)
// 格式：key:value,key:value,...\n(PC端按key解析，与顺序无关)
// 波特率：UART1固定9600(HC-12独占UART1)，260字节约0.27s发完，500ms周期余量足够
// 注意：HC-12模块本身也要配成9600(AT指令AT+B9600)，PC端串口助手同样设9600；
//   只发当前已使能的传感器：轮速 + MPU6050 + ADC(电压/电流/刹车/水温/用电量)。
//   未使能的悬架行程、Wishbone应变片、轮胎温度、磁力计、AS5600转向、
//   TWAI电机/BMS字段已从帧里删除，不再占用无线带宽。
// ============================================================================
#define HC12_PERIOD_MS 500 // 无线发送周期：500ms(2Hz)，裁剪后整帧约260字节@9600约0.27s

void HC12_Task(void *param)
{
    HC12_UART_Init(); // UART1驱动安装(GPIO10 TX / GPIO11 RX)，HC-12独占

    // HC-12模块上电初始化延时：等模块内部完成启动/配置，避免开机第一帧发不出去
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 缓冲区放静态区，不占任务栈；裁剪后整帧约260字节，512足够
    static char buf[512];

    while (1)
    {
        // 刹车压力(Bar)：ADC I2，0.5~4.5V对应0~10MPa=0~100Bar，未经分压
        float brake_v = (float)adc_snapshot(2) * ADC_FULLSCALE_MV / 4095.0f / 1000.0f;
        float brake_bar = (brake_v - TJC_BRAKE_SENSOR_V_ZERO) / TJC_BRAKE_SENSOR_V_SPAN * 100.0f;
        if (brake_bar < 0.0f)
        {
            brake_bar = 0.0f;
        }

        // MPU6050(加速度m/s²、角速度°/s)：当前唯一使能的IIC传感器(AS5600已关)。
        // 标零完成前不发原始值，统一按0发送，避免PC端看到未归零/漂移的数据
        float ax_g = 0.0f, ay_g = 0.0f, az_g = 0.0f;
        float gx_dps = 0.0f, gy_dps = 0.0f, gz_dps = 0.0f;
        if (MPU6050_Is_Ready())
        {
            MPU6050_Get_Accel_G(&ax_g, &ay_g, &az_g);
            MPU6050_Get_Gyro_DPS(&gx_dps, &gy_dps, &gz_dps);
        }

        // 逐字段拼接key:value(PC端按key解析，顺序无关)
        snprintf(buf, sizeof(buf),
                 "ts_voltage:%.1f,ts_current:%.1f,brake_pressure:%.1f,"
                 "speed:%.1f,water_temp:%.1f,coolant_temp:%.1f,"
                 "front_wheel_speed_left:%.1f,front_wheel_speed_right:%.1f,"
                 "power_consumption:%.1f,"
                 "accel_x:%.2f,accel_y:%.2f,accel_z:%.2f,"
                 "gyro_x:%.2f,gyro_y:%.2f,gyro_z:%.2f\n",
                 g_ts_voltage_v, g_current_a, brake_bar,
                 g_fused_speed_kmh,
                 NTC_Adc_To_Temp_C(adc_snapshot(3)),
                 NTC_Adc_To_Temp_C(adc_snapshot(4)),
                 g_wheel_speed_lf, g_wheel_speed_rf,
                 g_power_wh,
                 ax_g * 9.80665f, ay_g * 9.80665f, az_g * 9.80665f, // m/s²
                 gx_dps, gy_dps, gz_dps);

        HC12_Send_String(buf);

        vTaskDelay(pdMS_TO_TICKS(HC12_PERIOD_MS));
    }
}

// ============================================================================
// SdLog_Task：SD卡连续数据记录(CSV)
// 和上电计数(只在上电时写一次)不同：这里按固定周期把仪表数据追加写入SD卡，
// 每SDLOG_FLUSH_INTERVAL_MS(1秒)fflush+fsync一次，掉电最多丢最后1秒数据。
// 文件：/sdcard/dash_log_v2.csv(列定义见SDLOG_HEADER)
//   - 文件不存在/为空时先写一行表头；
//   - 每次上电追加一行 "# boot=N uptime_ms=..." 作为分段标记，多次上电数据不混；
//   - 直接用Excel/pandas按逗号解析(以#开头的行跳过)
// 前提：卡要在上电时插好(或上电后插上，任务会每秒重试挂载，挂上后立即开始记录)，
//       且必须是FAT/FAT32格式(ESP-IDF的FATFS支持FAT12/16/32，但不认exFAT；
//       2GB卡一般是FAT16，能直接用；64GB以上新卡常是exFAT，需要重新格式化)。
// 周期10ms(100Hz)：一行约150~175字节，约16KB/s、~55MB/小时；2GB卡约能连续记36小时。
// 100Hz已是传感器数据的实际上限(电流/电压100Hz、MPU6050 100Hz、ADC 50Hz)，
// 再提高只会重复记录同一批值。要延长记录时间可把SDLOG_PERIOD_MS改成20(50Hz)或50(20Hz)。
// 若确实要500Hz：把CONFIG_FREERTOS_HZ改成1000，再把SDLOG_PERIOD_MS改成2。
// 只读其它任务已更新好的全局变量，不碰ADC/I2C/CAN，不影响实时任务。
// ============================================================================
#define SDLOG_ENABLE 1               // 1=启用SD卡连续记录；0=关闭(只保留上电计数)
#define SDLOG_PERIOD_MS 10           // 记录周期(ms)：10=100Hz
#define SDLOG_FLUSH_INTERVAL_MS 1000 // 每1秒fflush+fsync一次，兼顾掉电安全与SD写入寿命
#define SDLOG_STATUS_EVERY_N 1000    // 每N行打印一次已写行数(100Hz下≈10s)；0=不打印
// 新文件名：从本版起增加cmd_torque_permil列(电机控制命令转矩)，
// 旧dash_log.csv是27列、新格式28列，同文件追加会出现两种列数不好解析，
// 故换新文件名；原来的dash_log.csv保留可继续分析
#define SDLOG_FILE "dash_log_v2.csv"

// FreeRTOS tick默认100Hz(1 tick=10ms)：周期小于1个tick时pdMS_TO_TICKS()会算出0，
// vTaskDelay(0)不延时会让任务忙等占满CPU，所以周期必须≥1 tick。
#if (SDLOG_PERIOD_MS * CONFIG_FREERTOS_HZ) < 1000
#error "SDLOG_PERIOD_MS小于1个FreeRTOS tick：先把CONFIG_FREERTOS_HZ提高到1000，再设SDLOG_PERIOD_MS=2(500Hz)"
#endif
// torque_permil=电机状态1反馈转矩(0x0CFFC6EF)，
// cmd_torque_permil=电机控制命令转矩(0x08C1EF21，VCU->MCU)，两者单位均为‰
#define SDLOG_HEADER                                                     \
    "time_ms,ts_v,ts_a,power_w,ah,wh,speed_kmh,motor_rpm,"               \
    "torque_permil,cmd_torque_permil,"                                   \
    "brake_bar,water_i3_c,water_i4_c,motor_temp_c,ctrl_temp_c,"          \
    "cell_tmax_c,cell_tmin_c,steer_deg,wheel_lf_kmh,wheel_rf_kmh,"       \
    "ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,roll_deg,pitch_deg\n"

#if SDLOG_ENABLE
// fflush只把stdio缓冲交给VFS(FatFs)，文件长度/目录项要fsync(f_sync)后才写进FAT。
// 只fflush不fsync时，直接断电(本机没有关机流程)后PC上看到的文件长度仍是0，
// 表现为“文件在但没有任何数据”。所以表头和每次定时flush后都要fsync。
static bool SdLog_Sync(FILE *f)
{
    if (fflush(f) != 0)
    {
        return false;
    }
    return fsync(fileno(f)) == 0;
}

static void SdLog_Task(void *param)
{
    // 上电时卡没插好/挂载失败：每秒重试，插上卡后自动开始记录(不用重新上电)。
    // 重试期间g_sd_ret保持失败，TJC的n10显示1；挂载成功后n10变0。
    while (g_sd_ret != ESP_OK)
    {
        ESP_LOGW("SDLog", "SD not mounted (%s), retry every 1s...", esp_err_to_name(g_sd_ret));
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_err_t ret = sdcard_init();
        if (ret == ESP_OK)
        {
            g_sd_ret = ESP_OK;
            s_poweron_count = poweron_counter_increment(); // 补写本次上电序号(分段标记用)
        }
        else
        {
            g_sd_ret = ret;
        }
    }

    char path[48];
    snprintf(path, sizeof(path), "%s/%s", MOUNT_POINT, SDLOG_FILE);

    // 新文件(不存在或0字节)才写表头；已有文件只追加本次上电的分段标记
    struct stat st;
    bool new_file = (stat(path, &st) != 0) || (st.st_size == 0);

    FILE *f = NULL;
    int64_t last_flush_us = esp_timer_get_time();
    uint32_t rows_written = 0; // 本次启动累计写入行数(只用于状态打印)
    bool startup_logged = false;

    while (1)
    {
        if (f == NULL)
        {
            f = fopen(path, "ab");
            if (f == NULL)
            {
                ESP_LOGE("SDLog", "open %s failed, retry in 1s", path);
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            if (new_file)
            {
                fputs(SDLOG_HEADER, f);
                new_file = false;
            }
            fprintf(f, "# boot=%lu uptime_ms=%lld\n", (unsigned long)s_poweron_count,
                    (long long)(esp_timer_get_time() / 1000));
            // 表头/分段标记都写不进去：卡满或写保护，关掉重开等1s
            if (!SdLog_Sync(f))
            {
                ESP_LOGE("SDLog", "write header failed on %s (full or write-protected?)", path);
                fclose(f);
                f = NULL;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            if (!startup_logged)
            {
                ESP_LOGI("SDLog", "logging to %s, period=%d ms", path, SDLOG_PERIOD_MS);
                startup_logged = true;
            }
            last_flush_us = esp_timer_get_time();
        }

        // 刹车压力(Bar)：ADC I2，与HC12/TJC换算一致
        float brake_v = (float)adc_snapshot(2) * ADC_FULLSCALE_MV / 4095.0f / 1000.0f;
        float brake_bar = (brake_v - TJC_BRAKE_SENSOR_V_ZERO) / TJC_BRAKE_SENSOR_V_SPAN * 100.0f;
        if (brake_bar < 0.0f)
        {
            brake_bar = 0.0f;
        }

        // MPU6050：标零完成前保持0，避免记录未归零数据
        float ax_g = 0.0f, ay_g = 0.0f, az_g = 0.0f;
        float gx_dps = 0.0f, gy_dps = 0.0f, gz_dps = 0.0f;
        float roll_deg = 0.0f, pitch_deg = 0.0f;
        if (MPU6050_Is_Ready())
        {
            MPU6050_Get_Accel_G(&ax_g, &ay_g, &az_g);
            MPU6050_Get_Gyro_DPS(&gx_dps, &gy_dps, &gz_dps);
            MPU6050_Get_Attitude(&roll_deg, &pitch_deg);
        }

        int64_t now_us = esp_timer_get_time();
        int n = fprintf(f,
                        "%lld,%.1f,%.2f,%.0f,%.4f,%.1f,%.1f,%.0f,%u,%u,"
                        "%.1f,%.1f,%.1f,%.0f,%.0f,%d,%d,%.1f,%.1f,%.1f,"
                        "%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f\n",
                        (long long)(now_us / 1000),
                        (double)g_ts_voltage_v, (double)g_current_a,
                        (double)g_power_w, (double)g_energy_ah, (double)g_power_wh,
                        (double)g_fused_speed_kmh, (double)g_motor_speed_rpm,
                        (unsigned)g_motor_torque_permil,
                        (unsigned)g_motor_cmd_torque_permil,
                        (double)brake_bar,
                        (double)NTC_Adc_To_Temp_C(adc_snapshot(3)),
                        (double)NTC_Adc_To_Temp_C(adc_snapshot(4)),
                        (double)g_motor_temp_c, (double)g_ctrl_temp_c,
                        (int)g_cell_max_temp_c, (int)g_cell_min_temp_c,
                        (double)g_steer_angle_deg,
                        (double)g_wheel_speed_lf, (double)g_wheel_speed_rf,
                        (double)ax_g, (double)ay_g, (double)az_g,
                        (double)gx_dps, (double)gy_dps, (double)gz_dps,
                        (double)roll_deg, (double)pitch_deg);

        if (n < 0)
        {
            // 写失败(SD拔出/卡满)：关掉重开，1秒后再试，不拖死任务
            ESP_LOGW("SDLog", "write failed, reopening %s", path);
            fclose(f);
            f = NULL;
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rows_written++;

        // 每N行打印一次已写行数：确认任务真的在写卡(100Hz下1000行≈10s一条)
        if (SDLOG_STATUS_EVERY_N > 0 && (rows_written % SDLOG_STATUS_EVERY_N) == 0)
        {
            ESP_LOGI("SDLog", "rows=%lu, file=%s", (unsigned long)rows_written, path);
        }

        // 按时间而不是按行数flush：周期从10Hz改到100Hz后仍保持每秒同步一次
        if ((now_us - last_flush_us) >= (int64_t)SDLOG_FLUSH_INTERVAL_MS * 1000)
        {
            // 缓冲写失败(卡拔出/卡满)只会在这里暴露，关掉重开。
            // fsync后文件长度立即更新，掉电最多丢最近1秒，但文件不会显示成0字节。
            if (!SdLog_Sync(f))
            {
                ESP_LOGW("SDLog", "sync failed on %s (card removed/full?), reopening", path);
                fclose(f);
                f = NULL;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            last_flush_us = now_us;
        }

        vTaskDelay(pdMS_TO_TICKS(SDLOG_PERIOD_MS));
    }
}
#endif

void app_main(void)

{

    // ============ 调试串口输出过滤 ============
    // 调试SD卡期间只保留SD相关日志，其它组件全部静默(运行时过滤，不用改各模块的调试宏)。
    // 想看其它模块时按tag加一行esp_log_level_set；想恢复全部输出删掉这一组即可。
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_log_level_set("SDCard", ESP_LOG_INFO);  // sdspi.c：挂载成功/失败
    esp_log_level_set("SDLog", ESP_LOG_INFO);   // SdLog_Task：写入行数/同步错误
    esp_log_level_set("PowerOn", ESP_LOG_INFO); // poweron_counter.c：上电计数
    esp_log_level_set("main", ESP_LOG_INFO);    // app_main里的SD初始化失败提示
    // SD/文件系统底层只在出错时打印(mount/card init失败原因)
    esp_log_level_set("vfs_fat", ESP_LOG_WARN);
    esp_log_level_set("vfs_fat_sdmmc", ESP_LOG_WARN);
    esp_log_level_set("sdmmc_common", ESP_LOG_WARN);
    esp_log_level_set("sdmmc_init", ESP_LOG_WARN);

    // ============ 当前硬件使能清单 ============
    // 已使能：TJC串口屏(真实数据) + SD卡上电计数 + SD卡连续数据记录(100Hz CSV)
    //         + ADC采集/用电量
    //         + MPU6050姿态/加速度(陀螺仪为主+低权重加速度卡尔曼+静止零偏自学习)
    //         + 轮速中断 + HC-12(500ms一帧，只发已使能传感器)
    //         + TWAI CAN收发(250kbps，TX=GPIO20/RX=GPIO19，收发调试打印开)
    // 未使能：AS5600转向角、悬架行程SUSADC、Wishbone应变片、
    //         轮胎温度Tyretemp、AK09911C磁力计
    // 说明：TJC_Task读真实传感器全局变量驱动整屏，未使能的传感器对应显示保持0；
    //       轮速区(n0车速/j2转速条)默认用轮速，收到TWAI电机转速后按43:11齿比
    //       (约45.36rpm=1km/h)换算，TJC实际使用的车速每500ms打印到调试串口

    // ============ 统一硬件初始化(所有任务共享，只在这里初始化一次) ============

    // 1. SD卡挂载 + 上电计数：每次低压上电计数+1，写回 /sdcard/poweron_count.txt
    //    挂载失败不中断启动，只打日志(其它功能不受影响)
    g_sd_ret = sdcard_init();
    if (g_sd_ret != ESP_OK)
    {
        ESP_LOGE("main", "SD card init failed, power-on counter disabled");
    }
    else
    {
        s_poweron_count = poweron_counter_increment(); // 本次上电序号，SD日志分段标记用
    }

    // 2~8. 硬件初始化：按上面使能清单初始化，未使能的保持注释
    CD74HC4067PWR_Init(); // 复用器(ADCTask/Energy_Task用)
    // HX711_Init();                       // HX711应变片(Wishbone/Tyretemp用，未使能)
    IIC_Init(GPIO_NUM_17, GPIO_NUM_18); // IIC总线(MPU6050用)
    MPU6050_Init();                     // MPU6050姿态/加速度
    MPU6050_config();
    // AS5600_Init();                      // AS5600转向角(暂时不使能)
    // AS5600_config();
    // AK09911C_Init();                    // AK09911C磁力计(未使能)
    // AK09911C_config();
    adc_basic_init(); // ADC1(SW1模拟量采集用)

    // ============ 任务创建 ============
    xTaskCreatePinnedToCore(ADCTask, "ADCTask", 4096, NULL, 3, NULL, 1);

    //  AK09911C测试代码(未使能)

    // xTaskCreatePinnedToCore(AK09911C_Task, "AK09911C_Task", 4096, NULL, 3, NULL, 1);

    //  AS5600转向角采集任务(暂时不使能，恢复时取消下面这行注释)

    // xTaskCreatePinnedToCore(AS5600_Task, "AS5600_Task", 4096, NULL, 3, NULL, 1);

    //  MPU6050姿态/加速度采集任务

    xTaskCreatePinnedToCore(MPU6050_Task, "MPU6050_Task", 4096, NULL, 3, NULL, 1);

    //  TyreSpeed轮速中断任务(两轮脉冲计数直接换算车速)

    xTaskCreatePinnedToCore(TyreSpeed_Task, "TyreSpeed_Task", 4096, NULL, 3, NULL, 1);

    //  Wishbone应变片测试代码(未使能)

    // xTaskCreatePinnedToCore(Wishbone_Task, "Wishbone_Task", 4096, NULL, 3, NULL, 1);

    //  Tyretemp轮胎温度测试代码(未使能)

    // xTaskCreatePinnedToCore(Tyretemp_Task, "Tyretemp_Task", 4096, NULL, 3, NULL, 1);

    //  SUSADC悬架行程测试代码(未使能)

    // xTaskCreatePinnedToCore(SUSADC_Task, "SUSADC_Task", 4096, NULL, 3, NULL, 1);

    //  Energy用电量计算任务(安时积分)

    xTaskCreatePinnedToCore(Energy_Task, "Energy_Task", 4096, NULL, 3, NULL, 1);

    //  TWAI CAN收发任务(250kbps，GPIO20 TX/GPIO19 RX，10ms发一帧，收报更新仪表全局变量)

    xTaskCreatePinnedToCore(TWAI_Task, "TWAI_Task", 4096, NULL, 3, NULL, 1);

    //  TJC串口屏显示任务(UART2：GPIO12 TX / GPIO13 RX，33ms刷新，读真实传感器数据)

    xTaskCreatePinnedToCore(TJC_Task, "TJC_Task", 4096, NULL, 3, NULL, 1);

    //  HC-12无线数据发送任务(UART1：GPIO10 TX / GPIO11 RX，9600，500ms发一帧key:value数据)

    xTaskCreatePinnedToCore(HC12_Task, "HC12_Task", 8192, NULL, 3, NULL, 1);

    //  SD卡连续数据记录任务(100Hz CSV，/sdcard/dash_log_v2.csv)
    //  放core 0、优先级2：SD写入偶发阻塞时不影响core 1上的实时采集/显示任务

#if SDLOG_ENABLE
    xTaskCreatePinnedToCore(SdLog_Task, "SdLog_Task", 8192, NULL, 2, NULL, 0);
#endif
}
