/**
 * @file power_meter_ina228.c
 * @brief INA228AIDGST 直读驱动(用于「无线开关功率计 Pro」板, 第二个 I2C 主机)
 *
 * INA228 寄存器(与 INA226 完全不同, 不能混用):
 *   0x00 CONFIG     16 位: RST(15) RSTACC(14) CONVDLY[13:6] TEMPCOMP(5) ADCRANGE(4) 保留
 *   0x01 ADC_CONFIG 16 位: MODE[15:12] VBUSCT[11:9] VSHCT[8:6] VTCT[5:3] AVG[2:0]
 *   0x02 VSHUNT     24 位, 数据在 [23:4](20 位有符号), LSB 312.5nV @ADCRANGE=0
 *   0x03 VBUS       24 位, 数据在 [23:4](20 位无符号), LSB 195.3125uV
 *   0x04 TEMP       24 位, [23:4] 有符号, LSB 7.8125m°C
 *   0x05 VSHUNT/INT
 *   0x06 POWER      24 位**全部使用**(无符号), LSB = 3.2 × Current_LSB
 *   0x07 CURRENT    24 位, 数据在 [23:4](20 位有符号), LSB = Current_LSB
 *   0x08 ENERGY     40 位(不用)
 *   0x09 CHARGE     40 位(不用)
 *   0x0A CAL        16 位: CAL_SHUNT = 13107.2e6 × I_max × R_shunt
 *   0x0B DIAG_ALRT
 *
 * 关键差异(踩过的坑):
 *   - VSHUNT/VBUS/CURRENT 是 **24 位寄存器、20 位数据左对齐**, 必须右移 4 位; INA226 是 16 位。
 *   - CAL 的公式与 INA226 完全不同: INA226 是 0.00512/(I_LSB·R), 这里是 13107.2e6·I_max·R。
 *   - ADCRANGE=0 时 VSHUNT 满量程 ±40.96mV(LSB 312.5nV); =1 时 ±163.84mV(LSB 78.125nV)。
 */

#include "power_meter_ina228.h"
#include "power_meter.h"
#include "bsp_dwt.h"

#define INA228_REG_CONFIG 0x00U
#define INA228_REG_ADC_CONFIG 0x01U
#define INA228_REG_VSHUNT 0x02U
#define INA228_REG_VBUS 0x03U
#define INA228_REG_TEMP 0x04U
#define INA228_REG_POWER 0x06U
#define INA228_REG_CURRENT 0x07U
#define INA228_REG_CAL 0x0AU

/** 连续多少次通信失败后判定总线需要恢复 */
#define INA228_ERR_RECOVER_THRESHOLD 10U
/** 单次寄存器访问的重试次数(总线上还有 ESP32 主机会仲裁, 偶发 NACK 正常) */
#define INA228_RETRY_CNT 2U

/* ---------------- 观测变量 ---------------- */

/* ---------------- 内部状态 ---------------- */
static I2C_HandleTypeDef *ina_i2c;
static uint8_t ina_addr = INA228_ADDR_DEFAULT;
static float ina_r_shunt = 0.0005f;
static float ina_i_lsb = 0.0001907f; /* I_max / 2^19 */
static float ina_power_lsb = 0.00061f; /* 3.2 × Current_LSB */
static uint8_t ina_err_streak;
static uint8_t ina_ready;

/* ==================== 底层寄存器访问 ==================== */

static int8_t INA228WriteReg(uint8_t reg, uint16_t val)
{
    uint8_t buf[3];

    if (ina_i2c == NULL)
        return -1;

    buf[0] = reg;
    buf[1] = (uint8_t)(val >> 8);
    buf[2] = (uint8_t)(val & 0xFFU);

    if (HAL_I2C_Master_Transmit(ina_i2c, (uint16_t)(ina_addr << 1), buf, 3, 5) != HAL_OK)
    {
        ina_err_streak++;
        return -1;
    }

    ina_err_streak = 0;
    return 0;
}

/**
 * @brief 读 len 字节(寄存器自增, INA228 支持连续读)
 * @note  HAL_I2C_Mem_Read 内部是 "写寄存器指针 → repeated start → 读", 正好符合 INA228 时序。
 */
static int8_t INA228ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (ina_i2c == NULL || buf == NULL || len == 0U)
        return -1;

    if (HAL_I2C_Mem_Read(ina_i2c, (uint16_t)(ina_addr << 1), reg, I2C_MEMADD_SIZE_8BIT,
                         buf, len, 5) != HAL_OK)
    {
        ina_err_streak++;
        return -1;
    }

    ina_err_streak = 0;
    return 0;
}

static int8_t INA228ReadReg(uint8_t reg, uint16_t *val)
{
    uint8_t buf[2];

    if (INA228ReadRegs(reg, buf, 2) != 0)
        return -1;

    *val = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    return 0;
}

void INA228Recover(void)
{
    /* 释放总线后重新初始化 I2C 外设, 退出从机把 SDA 拉死的异常状态 */
    if (ina_i2c != NULL)
    {
        HAL_I2C_DeInit(ina_i2c);
        HAL_Delay(2);
        HAL_I2C_Init(ina_i2c);
    }
    ina_err_streak = 0;
    ina_ready = 0;
}

/* ==================== 对外接口 ==================== */

int8_t INA228Init(INA228_Init_Config_s *config)
{
    uint16_t adc_cfg;
    uint16_t cal;
    uint16_t verify = 0;
    float cal_f;

    if (config == NULL || config->hi2c == NULL)
        return -2;

    ina_i2c = config->hi2c;
    ina_addr = (config->addr == 0U) ? INA228_ADDR_DEFAULT : config->addr;
    ina_r_shunt = (config->r_shunt > 0.0f) ? config->r_shunt : 0.0005f;

    /* ---- 1. Current_LSB = I_max / 2^19 ---- */
    {
        float i_max = (config->i_max > 0.0f) ? config->i_max : 100.0f;
        ina_i_lsb = i_max / 524288.0f;
        ina_power_lsb = ina_i_lsb * 3.2f;
    }

    /* ---- 2. CAL_SHUNT = 13107.2e6 * I_max * R_shunt ---- */
    cal_f = 13107.2e6f * (config->i_max > 0.0f ? config->i_max : 100.0f) * ina_r_shunt;
    if (cal_f < 1.0f)
        cal_f = 1.0f;
    if (cal_f > 65535.0f)
        cal_f = 65535.0f;
    cal = (uint16_t)(cal_f + 0.5f);

    /* ---- 3. 复位芯片(写 CONFIG.RST) ---- */
    (void)INA228WriteReg(INA228_REG_CONFIG, 0x8000U);
    HAL_Delay(5); /* 复位后需要约 300us~1ms; 取 5ms 更稳 */

    /* ---- 4. 写 ADC_CONFIG ---- */
    adc_cfg = (config->adc_config == 0U) ? INA228_ADC_CFG_AVG16 : config->adc_config;
    if (INA228WriteReg(INA228_REG_ADC_CONFIG, adc_cfg) != 0)
        return -1;

    /* ---- 5. 写 CAL(必须在读 CURRENT/POWER 之前) ---- */
    if (INA228WriteReg(INA228_REG_CAL, cal) != 0)
        return -1;

    /* ---- 6. 回读校验: 确认地址对、芯片确实是 INA228(空总线上会读到 0xFFFF/0x0000) ---- */
    if (INA228ReadReg(INA228_REG_ADC_CONFIG, &verify) != 0)
        return -1;

    if (verify != adc_cfg)
        return -3;

    ina_err_streak = 0;
    ina_ready = 1;
    return 0;
}

/**
 * @brief 读一次 24 位寄存器(3 字节, 大端)
 */
static int8_t INA228Read24(uint8_t reg, uint32_t *out)
{
    uint8_t buf[3];

    if (INA228ReadRegs(reg, buf, 3) != 0)
        return -1;

    *out = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[2];
    return 0;
}

int8_t INA228Poll(float *bus_voltage, float *current, float *power)
{
    uint32_t raw_bus = 0, raw_cur = 0, raw_pwr = 0;
    float v, i, p;
    uint8_t retry;

    if (ina_i2c == NULL)
        return -2;

    if (!ina_ready)
    {
        return -3; /* 初始化失败过; 由上层决定是否重试 INA228Init() */
    }

    /* 三个寄存器各读一次; 偶发 NACK(与 ESP32 主机仲裁)时整组重试 */
    for (retry = 0; retry <= INA228_RETRY_CNT; retry++)
    {
        if (INA228Read24(INA228_REG_VBUS, &raw_bus) == 0 &&
            INA228Read24(INA228_REG_CURRENT, &raw_cur) == 0 &&
            INA228Read24(INA228_REG_POWER, &raw_pwr) == 0)
            break;

        if (retry < INA228_RETRY_CNT)
            HAL_Delay(1);
    }

    if (retry > INA228_RETRY_CNT)
    {
        if (ina_err_streak >= INA228_ERR_RECOVER_THRESHOLD)
            INA228Recover();
        return -1;
    }

    /* ---- VBUS: 20 位无符号, 数据在 [23:4]; LSB 195.3125uV ---- */
    v = (float)((raw_bus >> 4) & 0x000FFFFFU) * 0.0001953125f;

    /* ---- CURRENT: 20 位有符号, 数据在 [23:4]; LSB = Current_LSB ---- */
    {
        int32_t cur = (int32_t)((raw_cur >> 4) & 0x000FFFFFU);
        if (cur & 0x00080000L) /* 符号扩展(第 19 位为符号位) */
            cur -= 0x00100000L;
        i = (float)cur * ina_i_lsb;
    }

    /* ---- POWER: 24 位无符号, 全部有效; LSB = 3.2 × Current_LSB ---- */
    p = (float)raw_pwr * ina_power_lsb;


    if (bus_voltage != NULL)
        *bus_voltage = v;
    if (current != NULL)
        *current = i;
    if (power != NULL)
        *power = p;

    /* 关键: 喂给 power_meter, 由它递增 seq, 上层据此做"新样本门控" */
    PowerMeterFeed(v, i, p);

    return 0;
}
