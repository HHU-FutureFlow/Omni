#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "dji_motor.h"
#include "power_manager.h"

DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config);
void PowerControl(void);
void SetPowerLimit(float power_limit);
float GetPowerLimit(void);

/**
 * @brief 向功率控制模块提供底盘实测总功率(超级电容或裁判系统反馈)
 * @param power 实测功率(W)
 * @param valid 1 表示数据可信(用于 RLS 在线辨识 k1、k2), 0 表示无有效反馈
 */
void PowerControlSetMeasuredPower(float power, uint8_t valid);

/**
 * @brief 向功率控制模块提供低频实测功率(功率计/裁判系统), 带样本序号门控
 * @param power 实测底盘功率(W)
 * @param valid 1 表示数据可信
 * @param seq   样本序号, 数据源每收到一个新样本就 +1(单调递增)
 * @note  RLS 只在 seq 变化时迭代一次, 并与该采样间隔的平均 φ 对齐, 因此 10~50Hz 的
 *        功率计也能安全驱动在线辨识。使用本接口后遗忘因子应取 PM_RLS_LAMBDA_SLOW。
 */
void PowerControlSetMeasuredPowerWithSeq(float power, uint8_t valid, uint32_t seq);

/**
 * @brief 向功率控制模块提供裁判系统反馈(功率上限/等级/兵种/缓冲能量)
 * @param power_limit   裁判下发的底盘功率上限(W)
 * @param robot_level   机器人等级(1..PM_REFEREE_MAX_LEVEL)
 * @param division      兵种(PM_DIVISION_INFANTRY/HERO/SENTRY)
 * @param buffer_energy 缓冲能量(J)
 * @param online        1 表示数据可信, 0 表示无反馈(按档位表回退)
 */
void PowerControlSetRefereeFeedback(float power_limit, uint8_t robot_level, PowerDivision_e division,
                                    float buffer_energy, uint8_t online);

/**
 * @brief 向功率控制模块喂入超级电容反馈(每个控制周期调用一次)
 * @param level  电容能量等级 0..255(超电板 0x112 第 3 字节)
 * @param volt   电容电压(V)，用于放电限流和低压保护
 * @param state  超电板状态: 1 HOLD / 2 CHARGE / 3 DISCHARGE / 4 FAULT
 * @param fault  超电板故障位, 非 0 时本模块不再按"电容能补功率"抬高上限
 * @param online 1 = SUPER_CAP_TIMEOUT_MS 内收到过超电板报文
 * @note  在线且无故障时, 底盘功率上限由电容能量环接管(见 power_manager.h 的超级电容段);
 *        不在线时自动退回基于裁判缓冲能量的老能量环, 不需要额外开关。
 */
void PowerControlSetCapFeedback(float level, float volt, uint8_t state, uint8_t fault, uint8_t online);

/**
 * @brief 取本周期应下发给超电板的功率指令(W): >0 充电, <0 放电
 * @note  由 chassis.c 填进 CAN 0x111 的 byte[2:3](int16 大端)
 */
float PowerControlGetCapCmd(void);

/**
 * @brief 使能/失能超级电容能量环(0 = 退回"只用裁判上限")
 */
void PowerControlSetCapEnable(uint8_t enable);
void PowerControlAllowDischarge(uint8_t allowed);
void PowerControlCapSent(int16_t cmd_w, uint8_t sent);

#endif
