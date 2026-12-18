/**
 * @file power_meter_ina228.h
 * @brief 直接读取「无线开关功率计 Pro」板上的 INA228AIDGST(绕过 ESP32-C3 与 WiFi)
 *
 * ==================== 这块板的实测参数(依据原理图 v1.2) ====================
 *
 *   电流传感器: INA228AIDGST(U4)                —— 注意是 INA228, **不是** INA226!
 *   分流电阻:   R8、R11 各 1mΩ 并联 → 0.5mΩ     —— CAL 寄存器必须按 0.0005Ω 算
 *   ADC 量程:   ±40.96mV(ADCRANGE=0)            —— 0.5mΩ × 81.92A = 40.96mV 满量程
 *   I2C:        SDA=IO8(GPIO8)、SCL=IO9(GPIO9)  —— 由 ESP32-C3 主控, 我们做第二个主机
 *   地址:       A0、A1 均接 GND → 0x40(7 位地址)
 *   供电:       VS=+3.3V, 与 STM32 同电平 → **可直连**, 不需要电平转换
 *   功率计自身: 输入 VCC_IN(电池) → 开关(MOS) → VCC_OUT(整机)
 *              VBUS 引脚接在 VCC_IN, 所以 INA228 报的是**整机**电压/电流/功率
 *   板子标注:   60V / 2×170A; 单个分流电阻额定功率约 4.5W, 两个并联 ≈9W
 *
 * ⚠️ 关键结论: 因为 VBUS 在 VCC_IN(电池侧), 这块板测的是**整机总功率**,
 *    包含底盘四个 C620 + 云台 + 发射 + 图传 + 工控机 + 功率计自身。
 *    要做 RLS 的 k1/k2 辨识, 必须扣掉"与底盘运动无关"的基线(见 .Doc 文档第 3 节),
 *    或者把这块板改接到底盘支路上。这是本项目最容易踩的坑。
 *
 * ==================== 硬件接法 ====================
 *
 *   功率计板 INA228:  SDA  SCL  GND   ←→   STM32 的 I2C(PF0=SDA / PF1=SCL, hi2c2)
 *   不需要接 VCC(两边各自有 3.3V 供电), 但**必须共地**。
 *
 *   三个注意点:
 *     1) 总线上已经有两个主机(ESP32-C3 在正常轮询 INA228 刷屏幕), 我们插进去是第三个
 *        设备、第二个主机。I2C 是多主机总线, 走仲裁, 正常情况下能共存; 但偶尔会 NACK,
 *        所以本驱动做了"重试 2 次 + 连续失败自动复位总线"。
 *     2) ESP32-C3 固件可能会把 IO8/IO9 做其它用途(按键/电源控制)。若发现读不出来且
 *        地址扫描无应答, 先确认这两个脚没有被固件拉低/占用, 必要时在 ESP32 固件里启用
 *        I2C 从机或干脆把它的 I2C 停掉。
 *     3) 不要额外再并上拉电阻 —— 板上已有 10K(R7 等), STM32 内部上拉保持关闭。
 *        hi2c2 当前配置为 I2C_Fast(400kHz), 与 10K 上拉配合正常工作。
 *
 * ==================== 参数说明 ====================
 *
 *   INA228 电流换算:
 *      Current_LSB = I_max / 2^19           (2^19 = 524288, 因为电流是 20 位有符号)
 *      CAL_SHUNT   = 13107.2e6 * I_max * R_shunt
 *      硬件电流 = CURRENT 寄存器(20 位) × Current_LSB
 *   INA228 功率换算:
 *      硬件功率 = POWER 寄存器(24 位) × 3.2 × Current_LSB
 *   本驱动自动按你给的 I_max 和 R_shunt 算 CAL, 不需要手填。
 *
 *   例(本板): R_shunt = 0.0005Ω, I_max = 100A
 *      Current_LSB = 100/524288 = 190.7uA
 *      CAL_SHUNT   = 13107.2e6 × 100 × 0.0005 = 655,360
 *      功率 LSB    = 3.2 × 190.7uA = 0.61mW
 *   分辨率极高 —— 实测: 24V/2A 时 VSHUNT = 1mV → 3200 个 LSB(312.5nV/LSB),
 *   功率量化误差约 0.03%, 远好于 RLS 需要的精度。这也是推荐用 I2C 直读的原因。
 *   (对比: 裁判系统 0x0202 的功率是 10Hz、精度一般; 本方案是 ~30Hz、20 位 ADC。)
 */

#ifndef POWER_METER_INA228_H
#define POWER_METER_INA228_H

#include <stdint.h>
#include "i2c.h"

/** INA228 的 7 位 I2C 地址(A0/A1 均接地) */
#define INA228_ADDR_DEFAULT 0x40U

/**
 * INA228 的 ADC 配置字(写入 ADC_CONFIG 寄存器 0x01)
 *   AVG=16 次平均(1180us), 全部通道连续转换 → 约 260us*... 实测 ≈ 30Hz 输出
 *   ADCRANGE=0 → 分流电压满量程 ±40.96mV(对应 0.5mΩ 下 ±81.92A)
 * 可选:
 *   INA228_ADC_CFG_AVG4   0.1ms 转换 + 4 次平均  → 约 110Hz
 *   INA228_ADC_CFG_AVG1   0.1ms 转换 + 不平均    → 约 400Hz(噪声大)
 *   INA228_ADC_CFG_AVG128 默认值, 约 3.7Hz(太慢, 不建议 RLS 用)
 */
#define INA228_ADC_CFG_AVG16 0xFB68U
#define INA228_ADC_CFG_AVG4 0xFB58U
#define INA228_ADC_CFG_AVG1 0xFB50U
#define INA228_ADC_CFG_AVG128 0xFB6FU

/** 初始化配置 */
typedef struct
{
    I2C_HandleTypeDef *hi2c; /**< 总线句柄(本工程用 &hi2c2) */
    uint8_t addr;            /**< 7 位地址, 0 = INA228_ADDR_DEFAULT(0x40) */
    float r_shunt;           /**< 分流电阻(Ω); 本板 = 0.0005f(两个 1mΩ 并联) */
    float i_max;             /**< 量程上限(A); 建议 100.0f, 最大可用到 81.92A(受 ADCRANGE 限制) */
    uint16_t adc_config;     /**< ADC_CONFIG; 0 = INA228_ADC_CFG_AVG16 */
} INA228_Init_Config_s;

/**
 * @brief 初始化 INA228: 复位 → 写 ADC_CONFIG → 写 CAL → 回读校验
 * @return 0 成功; -1 通信失败; -2 参数错误; -3 回读不一致(地址错/芯片不是 INA228)
 */
int8_t INA228Init(INA228_Init_Config_s *config);

/**
 * @brief 读一次测量值并喂给 power_meter 模块(自动递增 seq, 供 RLS 新样本门控)
 * @param bus_voltage 输出母线电压(V), 可为 NULL
 * @param current     输出电流(A), 可为 NULL
 * @param power       输出功率(W), 可为 NULL
 * @return 0 成功, <0 通信失败(已内部重试)
 */
int8_t INA228Poll(float *bus_voltage, float *current, float *power);

/**
 * @brief 通信异常时恢复总线(连续失败后自动调用)
 */
void INA228Recover(void);


#endif // !POWER_METER_INA228_H
