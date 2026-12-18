/**
 * @file power_meter.c
 * @brief 外置功率计接收模块实现: ASCII / 二进制解析 + 序号递增 + 在线判定
 *
 * @note 本文件不直接持有任何外设句柄, 因此可以同时支持串口、USB 转发、I2C 直读三种接法。
 *       各接法的"最后一公里"见:
 *         - 串口 / 上位机转发 → 在对应 module 的接收回调里调用 PowerMeterInputAscii()
 *         - I2C 直读传感器     → power_meter_ina226.c 直接调用 PowerMeterFeed()
 */

#include "power_meter.h"
#include "bsp_dwt.h"
#include "string.h"
#include "stdlib.h"
#include "math.h"


/* ---------------- 内部状态 ---------------- */
static PowerMeterFrame_s meter_frame;
static uint32_t meter_last_tick; /* 最近一次收到数据的时刻(ms) */
static uint8_t meter_ever_rx;    /* 是否曾经收到过数据 */

void PowerMeterInit(void)
{
    memset(&meter_frame, 0, sizeof(meter_frame));
    meter_last_tick = 0;
    meter_ever_rx = 0;

}

void PowerMeterFeed(float voltage, float current, float power)
{
    float p = power;

    /* 传感器只给电压电流时用乘积 */
    if (p <= 0.0f && voltage > 0.0f)
        p = voltage * current;

    /* 扣掉非底盘负载的基线(见 PM_METER_BASELINE_OFFSET_W 的说明) */
    p -= PM_METER_BASELINE_OFFSET_W;
    if (p < 0.0f)
        p = 0.0f;

    meter_frame.voltage = voltage;
    meter_frame.current = current;
    meter_frame.power = p;
    meter_frame.seq++; /* 关键: 序号递增, 上层据此判断"这是一个新样本" */

    meter_last_tick = (uint32_t)DWT_GetTimeline_ms();
    meter_ever_rx = 1;

}

PowerMeterFrame_s PowerMeterGet(void)
{
    return meter_frame;
}

uint8_t PowerMeterIsOnline(void)
{
    if (!meter_ever_rx)
        return 0;

    if ((uint32_t)DWT_GetTimeline_ms() - meter_last_tick > PM_METER_TIMEOUT_MS)
    {
        return 0;
    }

    return 1;
}

/* ==================== ASCII 解析 ==================== */

/**
 * @brief 从缓冲区里找一个浮点数, 返回解析到的值与消耗的字符数
 * @return 解析成功返回 1
 */
static uint8_t ParseFloatAt(const char *s, uint16_t len, uint16_t *pos, float *out)
{
    uint16_t i = *pos;
    uint16_t start;
    uint8_t has_digit = 0;
    char tmp[16];
    uint16_t n = 0;

    /* 跳过非数字字符 */
    while (i < len && !((s[i] >= '0' && s[i] <= '9') || s[i] == '-' || s[i] == '+' || s[i] == '.'))
        i++;

    start = i;

    while (i < len && ((s[i] >= '0' && s[i] <= '9') || s[i] == '-' || s[i] == '+' || s[i] == '.'))
    {
        if (s[i] >= '0' && s[i] <= '9')
            has_digit = 1;
        if (n < sizeof(tmp) - 1)
            tmp[n++] = s[i];
        i++;
    }

    if (!has_digit || n == 0)
        return 0;

    tmp[n] = '\0';
    *out = (float)atof(tmp);
    *pos = i;
    (void)start;
    return 1;
}

/**
 * @brief 在一个字符串片段里查找标签(如 "P:" / "power")
 */
static uint8_t ContainsCI(const char *s, uint16_t len, const char *needle)
{
    uint16_t nl = (uint16_t)strlen(needle);
    uint16_t i, j;

    if (nl == 0 || nl > len)
        return 0;

    for (i = 0; i + nl <= len; i++)
    {
        for (j = 0; j < nl; j++)
        {
            char a = s[i + j];
            char b = needle[j];
            if (a >= 'A' && a <= 'Z')
                a = (char)(a - 'A' + 'a');
            if (b >= 'A' && b <= 'Z')
                b = (char)(b - 'A' + 'a');
            if (a != b)
                break;
        }
        if (j == nl)
            return 1;
    }
    return 0;
}

uint8_t PowerMeterInputAscii(const char *line, uint16_t len)
{
    uint16_t pos = 0;
    float values[8];
    uint16_t val_cnt = 0;

    if (line == NULL || len == 0)
        return 0;

    /* ---- 1. 优先找带标签的功率/电压/电流, 兼容 JSON 与 "V:.. I:.. P:.." ---- */
    {
        /* 依次在 "功率/power/W" 标签附近取一个数 */
        const char *p_tags[] = {"power", "\"p\"", "p:", "p=", "w:", "w="};
        const char *v_tags[] = {"voltage", "\"u\"", "u:", "u=", "v:", "v="};
        const char *i_tags[] = {"current", "\"i\"", "i:", "i=", "a:", "a="};
        float got_power = -1.0f, got_voltage = -1.0f, got_current = -1.0f;
        uint8_t k;

        for (k = 0; k < sizeof(p_tags) / sizeof(p_tags[0]); k++)
        {
            uint16_t at = 0;
            /* 定位标签位置 */
            while (at + strlen(p_tags[k]) <= len)
            {
                if (ContainsCI(line + at, (uint16_t)(len - at), p_tags[k]))
                {
                    uint16_t q = (uint16_t)(at + strlen(p_tags[k]));
                    if (ParseFloatAt(line, len, &q, &got_power))
                        break;
                }
                at++;
            }
            if (got_power >= 0.0f)
                break;
        }

        for (k = 0; k < sizeof(v_tags) / sizeof(v_tags[0]); k++)
        {
            uint16_t at = 0;
            while (at + strlen(v_tags[k]) <= len)
            {
                if (ContainsCI(line + at, (uint16_t)(len - at), v_tags[k]))
                {
                    uint16_t q = (uint16_t)(at + strlen(v_tags[k]));
                    if (ParseFloatAt(line, len, &q, &got_voltage))
                        break;
                }
                at++;
            }
            if (got_voltage >= 0.0f)
                break;
        }

        for (k = 0; k < sizeof(i_tags) / sizeof(i_tags[0]); k++)
        {
            uint16_t at = 0;
            while (at + strlen(i_tags[k]) <= len)
            {
                if (ContainsCI(line + at, (uint16_t)(len - at), i_tags[k]))
                {
                    uint16_t q = (uint16_t)(at + strlen(i_tags[k]));
                    if (ParseFloatAt(line, len, &q, &got_current))
                        break;
                }
                at++;
            }
            if (got_current >= 0.0f)
                break;
        }

        if (got_power >= 0.0f || (got_voltage >= 0.0f && got_current >= 0.0f))
        {
            PowerMeterFeed(got_voltage < 0.0f ? 0.0f : got_voltage,
                           got_current < 0.0f ? 0.0f : got_current,
                           got_power < 0.0f ? 0.0f : got_power);
            return 1;
        }
    }

    /* ---- 2. 回退: 没有标签, 按出现顺序取数字 ---- */
    while (val_cnt < 8)
    {
        uint16_t before = pos;
        float v;

        /* 跨过分隔符 */
        while (pos < len && !((line[pos] >= '0' && line[pos] <= '9') || line[pos] == '-'))
            pos++;

        if (pos >= len)
            break;

        if (!ParseFloatAt(line, len, &pos, &v))
        {
            pos = (uint16_t)(before + 1); /* 防御: 避免死循环 */
            continue;
        }

        values[val_cnt++] = v;
    }

    if (val_cnt == 0)
    {
        return 0;
    }

    /* 1 个数: 认为就是功率; 2 个数: 电压+电流; ≥3 个数: 电压+电流+功率 */
    if (val_cnt == 1)
    {
        PowerMeterFeed(0.0f, 0.0f, values[0]);
        return 1;
    }
    else if (val_cnt == 2)
    {
        PowerMeterFeed(values[0], values[1], 0.0f);
        return 1;
    }
    else
    {
        PowerMeterFeed(values[0], values[1], values[2]);
        return 1;
    }
}

/* ==================== 二进制解析 ==================== */

static uint16_t CRC16CCITT(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t b;

    for (i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (b = 0; b < 8; b++)
        {
            if (crc & 0x8000U)
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t PowerMeterInputBinary(const uint8_t *frame, uint16_t len)
{
    float power;
    uint16_t crc_rx, crc_calc;

    if (frame == NULL || len < 10)
        return 0;

    if (frame[0] != 0xA5U || frame[1] != 0x5AU)
        return 0;

    memcpy(&power, &frame[2], 4);

    crc_calc = CRC16CCITT(frame, 6);
    crc_rx = (uint16_t)(frame[6] | ((uint16_t)frame[7] << 8));

    if (crc_calc != crc_rx)
    {
        return 0;
    }

    PowerMeterFeed(0.0f, 0.0f, power);
    return 1;
}
