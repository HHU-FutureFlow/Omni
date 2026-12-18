/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:29:49
 */
#include "super_cap.h"
#include "bsp_dwt.h"
#include "memory.h"
#include "stdlib.h"

static SuperCapInstance *super_cap_instance = NULL; // 可以由app保存此指针

static void SuperCapRxCallback(CANInstance *_instance)
{
    uint8_t *rxbuff;
    SuperCap_Msg_s *Msg;
    uint8_t status;
    if (!_instance || !super_cap_instance || _instance->rx_len != 8U)
        return;
    rxbuff = _instance->rx_buff;
    Msg = &super_cap_instance->cap_msg;

    /* 0x112 超电板 → 底盘, 8 字节:
     *   [0:1] 剩余电量 ×100,  [2] 能量等级 0~255,  [3:4] 底盘功率 ×10(W, 有符号)
     *   [5:6] 电容电压 ×100,  [7] 高 3 位 state / 低 5 位 fault */
    Msg->remain_pct = (uint16_t)(rxbuff[0] << 8 | rxbuff[1]);
    Msg->level = rxbuff[2];
    Msg->power = (int16_t)(rxbuff[3] << 8 | rxbuff[4]);
    Msg->vol = (uint16_t)(rxbuff[5] << 8 | rxbuff[6]);

    /* 3+5 分割: 故障位有 5 个(CIN_OC=0x10), 4+4 会让 0x10 溢出到状态位 */
    status = rxbuff[7];
    Msg->state = (uint8_t)((status >> 5) & 0x07);
    Msg->fault = (uint8_t)(status & 0x1F);

    /* 打时间戳: 上层用它做在线超时判定, 避免只看 rx_len 导致掉线后一直用陈旧数据 */
    super_cap_instance->last_rx_tick = HAL_GetTick();
    ++super_cap_instance->rx_seq;
}

SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config)
{
    super_cap_instance = (SuperCapInstance *)malloc(sizeof(SuperCapInstance));
    if (!super_cap_instance)
        return NULL;
    memset(super_cap_instance, 0, sizeof(SuperCapInstance));
    
    supercap_config->can_config.can_module_callback = SuperCapRxCallback;
    super_cap_instance->can_ins = CANRegister(&supercap_config->can_config);
    return super_cap_instance;
}

// 0x111 使用大端序，功率指令按有符号 16 位编码。
uint8_t SuperCapSend(SuperCapInstance *instance, const SuperCap_Ctrl_Msg_s *data)
{
    if (!instance || !instance->can_ins || !data)
        return 0U;
    const uint16_t fields[] = {data->buff_energy, (uint16_t)data->cap_cmd,
                               data->hp, data->chassis_power_x100};
    for (unsigned i = 0; i < 4; ++i)
    {
        instance->can_ins->tx_buff[2 * i] = (uint8_t)(fields[i] >> 8);
        instance->can_ins->tx_buff[2 * i + 1] = (uint8_t)fields[i];
    }
    return CANTransmit(instance->can_ins, 1);
}

SuperCap_Msg_s SuperCapGet(SuperCapInstance *instance)
{
    return instance->cap_msg;
}

uint8_t SuperCapIsOnline(SuperCapInstance *instance, uint32_t timeout_ms)
{
    if (instance == NULL || instance->can_ins == NULL || !instance->rx_seq || instance->can_ins->rx_len != 8U)
        return 0;

    return (HAL_GetTick() - instance->last_rx_tick <= timeout_ms) ? 1U : 0U;
}