/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:25:46
 */
#ifndef SUPER_CAP_H
#define SUPER_CAP_H

#include "bsp_can.h"

#pragma pack(1)
typedef struct
{
    uint16_t remain_pct; // 剩余电量百分比 ×100(0~10000), 即 0.00%~100.00%
    uint8_t level;       // 能量等级 0~255 = (Vcap²−5²)/(24²−5²)×255, 能量环直接用它
    int16_t power;       // 底盘实时功率(W, 已乘 10): 正 = 底盘在耗电
    uint16_t vol;        // 电容电压 ×100(V), 即 0.01V 分辨率
    uint8_t state;       // 超电板状态: 1 HOLD 2 CHARGE 3 DISCHARGE 4 FAULT
    uint8_t fault;       // 超电板故障位: bit0 母线欠压 bit1 母线过压 bit2 电容过压
                         //                bit3 电容过流 bit4 母线过流
} SuperCap_Msg_s;

/* 超电板 0x112 状态字节对应值(高 3 位 = state, 低 5 位 = fault) */
#define SUPER_CAP_STATE_HOLD 1U
#define SUPER_CAP_STATE_CHARGE 2U
#define SUPER_CAP_STATE_DISCHARGE 3U
#define SUPER_CAP_STATE_FAULT 4U

/* 超电板 0x111 功率指令编码: int16, 单位 W, >0 充电 / <0 放电 */
typedef struct
{
    uint16_t buff_energy;        // 缓冲能量(J), 超电板只用于上报
    int16_t cap_cmd;             // 功率指令(W): >0 充电 / <0 放电
    uint16_t hp;                 // 当前血量(台架扫描模式用)
    uint16_t chassis_power_x100; // 底盘功率 ×100(W), 仅供超电板观测
} SuperCap_Ctrl_Msg_s;
#pragma pack()

/** 超过该时间没有收到反馈报文即判为离线(ms) */
#define SUPER_CAP_TIMEOUT_MS 100U

/* 超级电容实例 */
typedef struct
{
    CANInstance *can_ins;   // CAN实例
    SuperCap_Msg_s cap_msg; // 超级电容信息
    uint32_t rx_seq;
    uint32_t last_rx_tick;  // 最近一次收到反馈的时刻(ms), 用于在线判定
} SuperCapInstance;

/* 超级电容初始化配置 */
typedef struct
{
    CAN_Init_Config_s can_config;
} SuperCap_Init_Config_s;

/**
 * @brief 初始化超级电容
 * 
 * @param supercap_config 超级电容初始化配置
 * @return SuperCapInstance* 超级电容实例指针
 */
SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config);

/**
 * @brief 发送超级电容控制信息
 * 
 * @param instance 超级电容实例
 * @param data 超级电容控制信息
 */
uint8_t SuperCapSend(SuperCapInstance *instance, const SuperCap_Ctrl_Msg_s *data);

/**
 * @brief 获取超级电容最近一次反馈的信息(电压/电流/底盘实时功率)
 * 
 * @param instance 超级电容实例
 * @return SuperCap_Msg_s 超级电容信息
 */
SuperCap_Msg_s SuperCapGet(SuperCapInstance *instance);

/**
 * @brief 判断超级电容是否在线(最近 timeout_ms 内收到过反馈报文)
 * @param instance   超级电容实例(可为 NULL)
 * @param timeout_ms 超时时间(ms), 建议传入 SUPER_CAP_TIMEOUT_MS
 * @return 1 在线 / 0 离线或从未收到数据
 */
uint8_t SuperCapIsOnline(SuperCapInstance *instance, uint32_t timeout_ms);

#endif // !SUPER_CAP_Hd
