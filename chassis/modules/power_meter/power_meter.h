/**
 * @file power_meter.h
 * @brief 外置功率计(无线开关功率计 / INA226·INA228 类)的接收与解析模块
 *
 * ============================ 用途 ============================
 * 给底盘功率控制的 RLS 在线辨识提供**独立的实测功率真值**(不依赖超级电容、不依赖裁判
 * 系统的 0x0202 报文), 用于实时适配模型参数 k1、k2。
 *
 * 与裁判系统 0x0202 相比, 外置功率计的价值在于:
 *   1) 可以精确接在**底盘支路**上(电源分配板给四路 C620 的那一段), 测到的就是纯底盘
 *      功率, 不掺云台/发射/图传/工控机的功率 —— 这是 RLS 能收敛的前提;
 *   2) 采样率通常更高(数十~数百 Hz), 而不是裁判报文的 10Hz;
 *   3) 与裁判系统无关, 台架调试、没有裁判系统时也能标定。
 *
 * ===================== 为什么不能直接喂 RLS =====================
 * RLS 跑在 1kHz 的功率控制环里, 而功率计只有几十 Hz。若每拍都拿"当前的 φ"去拟合
 * "同一个陈旧的 P_meas", 参数必然发散(power_manager.h 里 PM_RLS_ENABLE 曾被置 0 的
 * 原因就是这个)。所以本模块只管**收数据 + 打时间戳 + 递增序号**, 真正的门控在
 * ChassisPowerManagerSetMeasuredPowerWithSeq() 里完成。
 *
 * ============================ 传输方式 ============================
 * 本模块与"怎么把数据送到 MCU"解耦, 三种接法都能用(见 power_meter_input_xxx):
 *
 *   A. 串口(推荐, 最简单): 功率计的 TX → STM32 的空闲 UART RX, 25~200Hz ASCII 或二进制帧。
 *      C 板三个串口全被占用时的腾挪办法见 .Doc/功率计接入与RLS标定.md
 *   B. USB 虚拟串口: 工控机/上位机把功率计的 WiFi 数据转发到 VCP, 再调 PowerMeterInputAscii()
 *   C. I2C 直读电流传感器: 绕过功率计的主控, 让 STM32 作为**第二个 I2C 主机**直接读
 *      INA226/INA228 的电压/电流寄存器(见 power_meter_ina226.h), 采样率最高、延迟最低且
 *      完全确定, 是"既想标定又想实时辨识"时最稳的方案。
 *
 * 所有接法最终都汇聚到 PowerMeterFeed() 一个入口, 上层的接线只有一行。
 */

#ifndef POWER_METER_H
#define POWER_METER_H

#include <stdint.h>

/* ====================== 可调参数 ====================== */

/** 超过该时间没有新样本就判为离线(ms) */
#define PM_METER_TIMEOUT_MS 500U

/* ---------------- 接法开关 ----------------
 * 三种接法可以任意组合; 都置 0 时模块只是"存在但不工作", 不会影响原有逻辑。
 */

/**
 * 1 = 用 I2C 直接读功率计板上的 INA228(推荐, 采样率高、延迟确定、不占串口)。
 * 打开后需要在 ChassisInit 里调用 INA228Init(), 并在一个 ≤500Hz 的任务里调用 INA228Poll()。
 * 本工程的无线开关功率计 Pro 板上实测为 INA228AIDGST + 两个 1mΩ 并联(0.5mΩ), 地址 0x40。
 */
#define PM_METER_USE_I2C 0

/**
 * 1 = 允许通过串口/USB 转发接收 ASCII 或二进制帧(调 PowerMeterInputAscii/Binary)。
 * 串口的初始化与注册仍需你自己在对应 module 里完成(见 .Doc/功率计接入与RLS标定.md)。
 */
#define PM_METER_USE_UART 1

/**
 * 底盘支路以外的固定功耗补偿(W)。
 * 若功率计接在电池总线上(而不是底盘支路), 云台/发射/图传/工控机的功耗也会被计入。
 * 这部分是"与底盘运动无关的直流分量", 建议用下面的台架方法实测后填在这里, 或者直接
 * 把它并入 power_manager 的 k3。
 *   ⚠️ 但它不是严格恒定的(云台转动、摩擦轮启停都会变), 所以**首选还是把功率计接在
 *      底盘支路上**, 本补偿只作应急。
 */
#define PM_METER_BASELINE_OFFSET_W 0.0f

/* ====================== 数据结构 ====================== */

/** 功率计一帧数据 */
typedef struct
{
    float voltage;    /**< 母线电压(V) */
    float current;    /**< 电流(A), 放电为正 */
    float power;      /**< 功率(W), 若传感器只给电压电流则由此二者乘积得到 */
    uint32_t seq;     /**< 样本序号, 每收到一帧 +1, 供 RLS 做新样本门控 */
} PowerMeterFrame_s;

/* ====================== 接口 ====================== */

/**
 * @brief 初始化功率计模块(仅清状态, 不占用任何外设)
 * @note  串口/I2C 的具体初始化由对应的 input 函数或 power_meter_ina226 完成
 */
void PowerMeterInit(void);

/**
 * @brief 统一入口: 喂入一帧实测数据(所有传输方式最终都调用它)
 * @param voltage 电压(V)
 * @param current 电流(A)
 * @param power   功率(W); 若传 0 则内部用 voltage*current 计算
 * @note 会自动: 序号 +1、更新时间戳、扣除 PM_METER_BASELINE_OFFSET_W、判在线
 */
void PowerMeterFeed(float voltage, float current, float power);

/**
 * @brief 从 ASCII 文本中解析一帧并喂入(用于串口/上位机转发)
 *
 * @param line    一帧文本(不必以 '\0' 结尾, 但必须给长度)
 * @param len     帧长度
 * @return uint8_t 1 表示解析成功, 0 表示该帧无法识别
 *
 * @note 支持以下常见格式(自动识别, 大小写不敏感):
 *    "12.4,3.05"            → 电压,电流
 *    "V:24.1 I:3.05"        → 带标签
 *    "24.1V 3.05A 73.5W"    → 带单位
 *    "P=73.5"               → 只给功率
 *    JSON 片段 "power":73.5 → 从网页接口抄下来的 JSON 也能用
 */
uint8_t PowerMeterInputAscii(const char *line, uint16_t len);

/**
 * @brief 解析二进制帧并喂入(自己的 MCU 通过 CAN/串口转发时用)
 *
 * 帧格式(小端, 共 10 字节):
 *   [0] 0xA5 帧头
 *   [1] 0x5A 帧头
 *   [2..5]  float power(W)
 *   [6..9]  帧尾 CRC16-CCITT(对 [0..5] 计算)
 *
 * @return uint8_t 1 表示校验通过并已喂入
 */
uint8_t PowerMeterInputBinary(const uint8_t *frame, uint16_t len);

/**
 * @brief 获取最近一帧数据
 */
PowerMeterFrame_s PowerMeterGet(void);

/**
 * @brief 功率计是否在线(PM_METER_TIMEOUT_MS 内收到过数据)
 */
uint8_t PowerMeterIsOnline(void);


#endif // !POWER_METER_H
