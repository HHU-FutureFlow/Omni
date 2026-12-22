#ifndef HEAT_CONTROL_H
#define HEAT_CONTROL_H

#include <stdint.h>

/* =========================================================================
 * 枪口热量控制模块
 * 
 * 核心思路: 根据「剩余热量」Qres = heat_limit - barrel_heat 分段线性调节射速,
 * 在尽可能多射的同时不触发超热量锁定。
 * 
 * 换算关系:
 *   f (发/秒) = cooling_rate / heat_per_shot           // 热平衡射频
 *   n (°/s)   = f * 360 * REDUCTION_RATIO_LOADER / bullets_per_rev  // 电机转速
 * ========================================================================= */

/* 热量控制配置参数(可在运行时修改,所有数值仅为初始参考值) */
typedef struct
{
    /* ---- 三级阈值 ---- */
    float Qthrsh; /* 强制停射阈值: Qres低于此值→射速=0 (默认20.0f) [TODO: 实测标定] */
    float Qsatu;  /* 饱和(线性起点)阈值: Qres在此与Qwarn之间→线性调速 (默认50.0f) [TODO: 实测标定] */
    float Qwarn;  /* 满速阈值: Qres高于此值→满速射击 (默认200.0f) [TODO: 实测标定] */

    /* ---- 物理参数 ---- */
    float heat_per_shot;   /* 每发弹丸发热量, 17mm=10.0f (裁判系统固定值) */
    float bullets_per_rev; /* 拨盘输出轴每圈载弹数 (默认8.0f, 须与shoot.c中公式一致) [TODO: 确认机械设计] */
    float f_max;           /* 满速射速上限 发/秒 (默认8.0f, 对应键鼠模式) [TODO: 根据比赛策略调整] */

    /* ---- 抗抖动参数 ---- */
    float hysteresis;          /* 死区半宽: 切换回低一档需额外越过此值 (默认2.0f热量) [TODO: 根据射频波动调整] */
    uint8_t filter_samples;    /* 连续确认采样数: 连续N次越线才切换状态 (默认3) [TODO: 根据任务频率调整] */
} HeatControl_Config_s;

/* 热量控制输入(每次调用前由外部填充,通常来自裁判系统0x0201/0x0202) */
typedef struct
{
    float heat_limit;    /* 热量上限 Qmax (来自 shooter_barrel_heat_limit) */
    float barrel_heat;   /* 当前热量 Qnow (来自 shooter_17mm_barrel_heat) */
    float cooling_rate;  /* 冷却速率 热量/秒 (来自 shooter_barrel_cooling_value) */
} HeatControl_Input_s;

/* 获取默认配置(返回后可微调各参数再传入 Compute) */
HeatControl_Config_s HeatControl_GetDefaultConfig(void);

/**
 * @brief  核心计算函数: 根据热量输入和安全策略输出限制后的射速 (发/秒)
 * @param  input   裁判系统实时热量数据指针
 * @param  config  可调配置参数指针
 * @return 安全射速 发/秒, 范围 [0, config.f_max]
 * 
 * @note   调用频率建议 ≥10Hz (ShootTask 通常 200Hz, 远超此要求)
 *         内部有静态状态计数器, 多次调用之间自动保持迟滞状态
 */
float HeatControl_Compute(const HeatControl_Input_s *input,
                          const HeatControl_Config_s *config);

/**
 * @brief  连发模式包装: 取操作手射速与热控安全射速的较小值
 * @param  input              裁判系统实时热量数据指针
 * @param  config             可调配置参数指针
 * @return 安全射速 (发/秒), 范围 [0, config.f_max]
 *         调用方用这个值 × 360 × REDUCTION_RATIO_LOADER / bullets_per_rev 换算电机转速
 */
float HeatControl_GetBurstMotorSpeed(const HeatControl_Input_s *input,
                                     const HeatControl_Config_s *config
                                     );

/**
 * @brief  单发/三连发检查: 剩余热量是否足够发射 N 发弹丸
 * @param  input          裁判系统实时热量数据指针
 * @param  shots_needed   要打的发数 (1 或 3)
 * @param  safety_margin  安全余量 (热量), 防止刚发射完立刻超限 (建议单发10, 三连发10)
 * @return 1=可以发射, 0=热量不够, 应阻止本次发射
 */
uint8_t HeatControl_CanShoot(const HeatControl_Input_s *input,
                             uint8_t shots_needed, float safety_margin);

/**
 * @brief  测试模式: 用模拟热量填充输入结构体 (未接裁判系统时使用)
 * @param  input             输出的热量输入结构体指针
 * @param  motor_angle_delta 拨盘电机自上次调用起转过的角度 (°), 从 loader->measure.total_angle 差值得到
 * @param  dt                距离上次调用过的时间 (秒)
 * 
 * 内部维护 static 热量累计变量,
 * 每 45° → 1发 → +10热, 零头累积到下一帧,
 * 冷却=40*dt (Lv2步兵典型值),
 * heat_limit 写死 250, 方便无裁判系统时验证热控逻辑。
 */
void HeatControl_FillTestInput(HeatControl_Input_s *input,
                               float motor_angle_delta, float dt);

#endif /* HEAT_CONTROL_H */