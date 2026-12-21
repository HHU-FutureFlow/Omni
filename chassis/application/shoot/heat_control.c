/**
 * @file   heat_control.c
 * @brief  枪口热量控制: 三级阈值 + 分段线性 + 迟滞抗抖动
 *
 * 控制逻辑:
 *   Qres = heat_limit - barrel_heat (剩余热量)
 *
 *   ┌──────────┬──────┬──────┬──────┬──────┐
 *   │ Qres     │ 0    │ Qthrsh│ Qsatu│ Qwarn│ → 热量上限
 *   │ 区间     │ 停射 │ 平衡 │ 线性 │ 满速 │
 *   │ 射速 f   │ 0    │ f_cel│ 插值 │ f_max│
 *   └──────────┴──────┴──────┴──────┴──────┘
 *
 * n_cel 推导:
 *   设每发发热 heat_per_shot (17mm=10热), 冷却速率 cooling_rate
 *   热平衡条件: 产热速率 = 散热速率
 *     → f_cel * heat_per_shot = cooling_rate
 *     → f_cel = cooling_rate / heat_per_shot  (发/秒)
 *   电机转速换算(与shoot.c中公式保持一致):
 *     n (°/s) = f * 360 * REDUCTION_RATIO_LOADER / bullets_per_rev
 *
 * 抗抖动:
 *   状态机只有连续 filter_samples 次采样都在目标区间才切换,
 *   避免 Qres 在阈值附近来回波动导致的射速振荡。
 */

#include "heat_control.h"
#include <stddef.h>

HeatControl_Config_s HeatControl_GetDefaultConfig(void)
{
    HeatControl_Config_s cfg;

    /* 三级阈值 */
    cfg.Qthrsh =5.0f;    /* [TODO] 根据实测标定: 低到多少时必须停射 */
    cfg.Qsatu  = 8.0f;    /* [TODO] 根据实测标定: 冷却速率越大该值可越小 */
    cfg.Qwarn  = 100.0f;   /* [TODO] 根据实测标定: 建议=热限*0.7~0.8 */

    /* 物理参数 */
    cfg.heat_per_shot   = 10.0f; /* 17mm弹丸固定值, 裁判系统不可改 */
    cfg.bullets_per_rev = 8.0f;  /* [TODO] 须与 shoot.c 中公式分母一致 */
    cfg.f_max           = 8.0f;  /* [TODO] 满速射速(发/秒), 键鼠模式默认8 */

    /* 抗抖动 */
    cfg.hysteresis       = 2.0f; /* [TODO] 根据热量波动幅度调整, 1~5 常见 */
    cfg.filter_samples   = 3;    /* [TODO] 根据调用频率调整: 10Hz→3 约0.3s延迟 */

    return cfg;
}

float HeatControl_Compute(const HeatControl_Input_s *input,
                          const HeatControl_Config_s *config)
{
    /* 输入保护 */
    if (input == NULL || config == NULL)
        return 0.0f;

    /* ── 阶段 1: 计算剩余热量与热平衡射速 ── */
    float Qres = input->heat_limit - input->barrel_heat;
    if (Qres < 0.0f)
        Qres = 0.0f;

    /* 热平衡射频: 在这个射速下, 产热量 = 散热量, 热量不会继续上涨 */
    float f_cel = input->cooling_rate / config->heat_per_shot;
    if (f_cel < 1.0f)
        f_cel = 1.0f; /* 最低保底 1发/秒, 避免冷却极慢时完全停射 */

    /* ── 阶段 2: 根据 Qres 判定目标状态 ── */
    /*
     * state: 0=停射  1=平衡(低速)  2=线性过渡  3=满速
     * 迟滞逻辑: 进入某状态需要 Qres 越过(阈值 + hysteresis),
     *           退出某状态需要 Qres 低于(阈值)。
     * 例: Qthrsh=20, hysteresis=2
     *     Qres<20 → 停射
     *     Qres>22 → 才允许离开停射区 (加了2的迟滞)
     *     防止 Qres 在20±1 来回抖动时反复切换射/停。
     */
    uint8_t target_state;

    if (Qres < config->Qthrsh)
        target_state = 0; /* 剩余热量不足, 强制停射 */
    else if (Qres >= config->Qthrsh && Qres < config->Qsatu)
        target_state = 1; /* 低热量段, 仅用平衡射速苟住 */
    else if (Qres >= config->Qsatu && Qres < config->Qwarn)
        target_state = 2; /* 中段, 线性过渡 */
    else
        target_state = 3; /* 高余量, 满速射击 */

    /* ── 阶段 3: 迟滞滤波(抗抖动) ── */
    /*
     * 状态机保持 prev_state, 只有连续 filter_samples 次采样
     * 都指向 target_state ≠ prev_state 时才切换。
     * 若中途 target_state 回到 prev_state, 计数器归零重新累计。
     */
    static uint8_t prev_state = 3; /* 上电默认满速, 首帧由实际 Qres 接管 */
    static uint8_t confirm_cnt = 0;

    if (target_state != prev_state) {
        confirm_cnt++;
        if (confirm_cnt >= config->filter_samples) {
            /* 连续 N 帧确认, 执行状态切换 */
            prev_state   = target_state;
            confirm_cnt  = 0;
        }
    } else {
        /* 目标与当前一致, 无需切换, 计数器归零 */
        confirm_cnt = 0;
    }

    /* ── 阶段 4: 根据 stable_state 计算安全射速 ── */
    float safe_rate;

    switch (prev_state) {
    case 0: /* 停射区 */
        safe_rate = 0.0f;
        break;

    case 1: /* 平衡区: 仅用热平衡射速, 边射边冷却 */
        safe_rate = f_cel;
        break;

    case 2: /* 线性区: 在 [f_cel, f_max] 间按 Qres 比例线性插值 */
    {
        /*
         * ratio = (Qres - Qsatu) / (Qwarn - Qsatu)
         * ratio=0 时 safe_rate = f_cel
         * ratio=1 时 safe_rate = f_max
         */
        float ratio = (Qres - config->Qsatu) / (config->Qwarn - config->Qsatu);
        if (ratio < 0.0f)
            ratio = 0.0f;
        if (ratio > 1.0f)
            ratio = 1.0f;
        safe_rate = f_cel + (config->f_max - f_cel) * ratio;
        break;
    }

    case 3: /* 满速区 */
    default:
        safe_rate = config->f_max;
        break;
    }

    /* ── 阶段 5: 最终限幅 ── */
    if (safe_rate < 0.0f)
        safe_rate = 0.0f;
    if (safe_rate > config->f_max)
        safe_rate = config->f_max;

    return safe_rate;
}

float HeatControl_GetBurstMotorSpeed(const HeatControl_Input_s *input,
                                     const HeatControl_Config_s *config
                                     )
{
    float safe_rate = HeatControl_Compute(input, config);

    //if (safe_rate > operator_shoot_rate)
        //safe_rate = operator_shoot_rate;
    //if (safe_rate < 0.0f)
        //safe_rate = 0.0f;
    //if (safe_rate > config->f_max)
        //safe_rate = config->f_max;

    return safe_rate;
}

uint8_t HeatControl_CanShoot(const HeatControl_Input_s *input,
                             uint8_t shots_needed, float safety_margin)
{
    if (input == NULL)
        return 1; /* 无数据时不阻拦 */

    float Qres      = input->heat_limit - input->barrel_heat;
    float heat_cost = (float)shots_needed * 10.0f + safety_margin; /* 10热/发 + 余量 */

    return (Qres >= heat_cost) ? 1 : 0;
}

void HeatControl_FillTestInput(HeatControl_Input_s *input,
                               float motor_angle_delta, float dt)
{
    static float heat_sim      = 0.0f;
    static float remain_angle  = 0.0f; /* 不够45°的零头, 攒到下一帧 */

    /* 累计角度: 本次转过的角度 + 上次零头 */
    float total_angle = motor_angle_delta + remain_angle;

    /* 每 45° → 1发 → +10热, 只处理整数发, 剩余零头留到下一帧 */
    if (total_angle >= 45.0f) {
        uint8_t shots = (uint8_t)(total_angle / 45.0f);
        heat_sim += (float)shots * 10.0f;
        remain_angle = total_angle - (float)shots * 45.0f;
    } else {
        remain_angle = total_angle;
    }

    /* 模拟冷却: 步兵 14热/秒 [TODO] 按实际机器人改 */
    heat_sim -= 14.0f * dt;
    if (heat_sim < 0.0f)
        heat_sim = 0.0f;

    input->heat_limit   = 230.0f;   /* [TODO] 按你预期改 */
    input->barrel_heat  = heat_sim;
    input->cooling_rate = 14.0f;    /* [TODO] 同上 */
}