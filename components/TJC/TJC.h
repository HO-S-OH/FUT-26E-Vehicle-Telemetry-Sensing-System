#ifndef _TJC_H_
#define _TJC_H_

#include <stddef.h>
#include <stdint.h>

// ============ 串口/屏幕参数 ============
// 屏幕波特率115200。屏幕工程program.s里也建议写 baud=115200 保持一致；
// 没写也没关系：TJC_Baud_Handshake()上电会自动把屏幕切到115200(不写flash，
// 每次上电都要切一次)。一批约500字节在115200下需~43ms，100ms刷新周期内可发完
#define TJC_UART_BAUD 115200
#define TJC_TX_BUF_SIZE 1024 // UART2 TX环形缓冲：一批指令约500字节，需一次放下

// ============ 屏幕组件名映射(需与TJC屏幕工程里的组件ID一致) ============
// 依据画板《仪表任务(串口屏)》的控件标注：n=数字 j=进度条 x=浮点 p=指针
// 布局或控件名改动只改这些宏，TJC_Task不用动
#define TJC_CMP_SPEED_KMH    "n0"  // 车速(km/h，整数；默认轮速，收到TWAI转速后为换算值)
#define TJC_CMP_TORQUE_PCT   "n2"  // 电机控制器反馈转矩百分比数值(与j1进度条同等发送)
#define TJC_CMP_ENERGY_WH    "n3"  // 累计用电量(Wh)
#define TJC_CMP_STEER_DEG    "n4"  // 转向角(°，-180~180)
#define TJC_CMP_SD_STATUS    "n10" // SD卡状态：1=挂载失败(无卡/坏卡)，0=正常
#define TJC_CMP_BATTERY_TEMP "n11" // 电池温度(℃)
#define TJC_CMP_WATER_I3     "n12" // 水箱温度I3(℃，10K NTC B=3950换算)
#define TJC_CMP_MOTOR_TEMP   "n13" // 电机温度(℃)
#define TJC_CMP_WATER_I4     "n14" // 水箱温度I4(℃，10K NTC B=3950换算)
#define TJC_CMP_CTRL_TEMP    "n15" // 电控温度(℃)
#define TJC_CMP_MOTOR_ALARM  "n16" // 电机控制器综合报警(0=正常，1=三级，2=二级，3=一级)
#define TJC_CMP_CELL_T_MAX   "n17" // 最高电芯温度(℃)
#define TJC_CMP_CELL_T_MIN   "n18" // 最低电芯温度(℃)
#define TJC_CMP_BRAKE_BAR    "j0"  // 刹车压力进度条(0~100，压力/4MPa×100)
#define TJC_CMP_BRAKE_NUM    "n1"  // 刹车压力数值(与j0.val绑定，每周期发送同一个0~100值)
#define TJC_CMP_THROTTLE_BAR "j1"  // 电机控制器反馈转矩进度条(0~100，转矩‰/10；来源0x0CFFC6EF)
#define TJC_CMP_REAR_RPM_BAR "j2"  // 电机转速进度条(0~100，统一由车速经43:11齿比反推电机转速/5500RPM×100)
#define TJC_CMP_TS_VOLT_X   "x0"  // TS总电压(浮点，1位小数，发送值×10)
#define TJC_CMP_TS_CURR_X   "x1"  // TS电流(浮点，1位小数，发送值×10)
#define TJC_CMP_TOTAL_G_X   "x3"  // 整车XY面总G值(浮点，2位小数，发送值×100)
#define TJC_CMP_TOTAL_ANG_X "x6"  // 整车XY面总角度(浮点，2位小数，发送值×100)
#define TJC_CMP_ACCEL_PTR   "p1"  // 加速度指针(G值圆点，坐标由x/y属性控制)
#define TJC_CMP_ATT_PTR     "p4"  // 角度指针(俯仰/横滚圆点，坐标由x/y属性控制；屏幕工程里是p4)

// 初始化UART2(TX=GPIO12，RX=GPIO13，由TJC独占)并安装驱动
void TJC_Init(void);

// 屏幕波特率兼容握手：依次按115200/38400(program.s旧值)/9600(出厂默认)
// 发送"baud=115200"，只有屏幕当前速率对上的那遍会生效，最后UART2固定在TJC_UART_BAUD
void TJC_Baud_Handshake(void);

// 追加一条原始指令(自动补0xFF×3结尾)，用于page跳转等非赋值指令；失败返回0
int TJC_Append_Cmd(char *buf, size_t buf_size, const char *cmd);

// 追加一条文本组件赋值：comp.txt="格式化内容"，自动补0xFF×3结尾；失败返回0
int TJC_Append_Text(char *buf, size_t buf_size, const char *comp, const char *fmt, ...);

// 追加一条数字组件赋值：comp.val=整数，自动补0xFF×3结尾；失败返回0
int TJC_Append_Num(char *buf, size_t buf_size, const char *comp, int32_t val);

// 追加一条属性赋值：comp.attr=整数(如p1.x=90、p1.y=265)，自动补0xFF×3结尾；失败返回0
int TJC_Append_Attr(char *buf, size_t buf_size, const char *comp, const char *attr, int32_t val);

// 把拼接好的一批指令一次性发送到屏幕(单次uart_write_bytes，不逐条写)
void TJC_Send_Buf(const char *buf);

#endif
