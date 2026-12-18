/**
 * @file power_manager.h
 * @author 移植自 RM2024-PowerModule (ENTERPRIZE 战队开源底盘功率控制)
 * @brief 底盘功率控制模块: 电机功率模型 + RLS 在线辨识 + 功率分配 + 力矩限幅
 *
 * @par 1. 电机功率模型 (简化三参数模型)
 *      单个电机消耗的功率:
 *          P_i = τ_i·ω_i + k1·|ω_i| + k2·τ_i² + k3/n
 *      整个底盘总功率:
 *          P = Σ(τ_i·ω_i) + k1·Σ|ω_i| + k2·Σ(τ_i²) + k3
 *      其中 τ_i 为电机**输出轴**力矩(N·m), ω_i 为电机**输出轴**角速度(rad/s),
 *      n 为电机数(四轮底盘 n=4), k3 为底盘静态损耗(等于各电机静态损耗之和)。
 *
 *      @attention τ 与 ω 必须取同一根轴! torque_const 由 M3508 输出轴力矩常数换算,
 *                 所以 ω 也要用输出轴角速度(即电调反馈的转子 rpm 除以 REDUCTION_RATIO_WHEEL,
 *                 见 power_manager.c 的 MotorOmegaRadPerSec())。
 *                 否则 P = τ·ω 会被放大约减速比倍, 预测功率虚高 → 底盘无力。
 *
 * @par 2. RLS 在线辨识 k1 / k2
 *      以"超级电容 / 裁判系统反馈的底盘实时功率"为真值, 用递归最小二乘(RLS)持续修正 k1、k2,
 *      使模型自适应电机个体差异、环境(温度)变化, 无需手工调参:
 *          样本向量 φ = [ Σ|ω| , Στ² ]  (τ、ω 均取电机反馈值)
 *          期望输出 y = P_measured - Σ(τ·ω) - k3
 *          θ = [k1, k2]ᵀ 由 RLS 迭代求解
 *      注意: 只有在实测功率有效(电容或裁判系统正常通讯)且功率足够大时才会更新。
 *
 * @par 3. 功率环 (超功率时的分配与限幅)
 *      预测总功率 P_cmd > P_max 时:
 *        a) 按各轮"目标转速 - 反馈转速"的误差置信度加权, 把 P_max 分配给四个电机
 *           (误差大 = 需要更多力矩去纠偏, 分配更多功率; 误差普遍很小时退化为按原功率等比分配);
 *        b) 对每个电机解一元二次方程  k2·τ² + ω·τ + (k1|ω| + k3/n - P_i) = 0,
 *           取符号与 PID 输出一致的根作为该电机允许输出的最大力矩, 再换算回电流指令,
 *           从而在限功率的同时不破坏底盘原有的运动学解算(尽量不影响走直线)。
 *
 * @par 4. k3 的取值
 *      k3 先给一个保守常数 PM_DEFAULT_K3: 偏大的 k3 会让模型预测功率偏高 => 更早进入限幅
 *      => 不易超功率, 属于偏安全的估计。标定方法: 让底盘静止(不下发运动指令), 读取
 *      实测功率的稳定值即为 k3, 用其替换 PM_DEFAULT_K3 即可。
 *
 * @par 5. 能量环 (Energy Loop)
 *      缓冲能量只在"实测功率超过 chassis_power_limit"时被扣减, 而本季不回充(用掉就没了)。
 *      用裁判系统反馈的缓冲能量(buffer_energy)动态给出本周期的功率上限 P_max
 *      (见下方 PM_ENERGY_MODE 与 PM_ENERGY_* 参数)。
 *      本季采用 BUDGET 模式: 把缓冲能量当成一块可用额度 —— 只要它还高于 reserve,
 *      就把功率上限抬高 referee_max_power + bonus, 允许底盘主动超功率、把这块钱花在
 *      加速爆发上; 额度越少超额越小, 接近 reserve 时自动收回。
 *      (另有 OFF / GUARD / RECHARGE 三种模式, 见下文)
 *      电容在线且正常时改用超电管理，只有按住 Shift 才允许放电。
 */

#ifndef POWER_MANAGER_H
#define POWER_MANAGER_H

#include <stdint.h>

/* ============================== 可调参数 ============================== */

/** 底盘总功率上限(W), 需求为 50W */
#define CHASSIS_TOTAL_POWER_LIMIT 50.0f

/** 底盘电机数量(功率分配按四电机设计) */
#define PM_MOTOR_CNT 4

/** RLS 初始参数(参考开源默认值, 运行后会自适应收敛) */
#define PM_DEFAULT_K1 0.1f
#define PM_DEFAULT_K2 2.0f

/** 底盘静态损耗 k3(W) —— 保守值(开源四轮实测约 2.8W, 此处取约 2 倍以保证不超功率) */
#define PM_DEFAULT_K3 4.2f

/**
 * @brief 电流原始值 → 力矩(N·m) 的换算系数
 * @note  M3508 + C620 电调: 原始电流 ±16384 对应 ±20A, 输出轴力矩常数约 0.29 N·m/A
 *        => 20 * 0.29 / 16384 ≈ 0.000354 N·m/原始电流单位。
 *        该系数只影响 k2 的数值大小(τ 被同比例缩放), 不影响功率模型的自洽性。
 */
#define PM_DEFAULT_TORQUE_CONST 0.000354f

/**
 * RLS 在线辨识总开关: 0 = 关闭(只用固定的 k1/k2 与离线标定值, 不再自动更新)。
 *
 * ⚠️ 原先置 0 的原因: 裁判系统 0x0202 是**低频**报文, 而 RLS 在 1kHz 每拍都迭代,
 *    会反复用**同一个陈旧的实测值**去拟合每拍都在变的 φ=[Σ|ω|, Στ²] → 参数被拉飞
 *    (顶到 PM_RLS_MAX_K1/K2 = 10/20) → estimated_power 虚高到几百 W。
 *
 * ✅ 现在可以置 1: 该问题已由 `ChassisPowerManagerSetMeasuredPowerWithSeq()` 的
 *    "新样本门控 + 窗口平均 φ" 机制解决(见 ChassisPowerManager_s 中的 measured_window_* 字段)。
 *    接线方式见 chassis.c 的 UpdatePowerFeedback(): 功率计/裁判数据都走 WithSeq 接口。
 *    注意: 门控生效后每样本只更新一次, 故使用 PM_RLS_LAMBDA_SLOW 作为遗忘因子。
 *    若仍走不带 seq 的 SetMeasuredPower()(每次调用都当成新样本), 必须保持 0。
 */
#define PM_RLS_ENABLE 1

/** RLS 遗忘因子(1kHz 下约 10s 有效窗口) */
#define PM_RLS_LAMBDA 0.9999f
/**
 * 低频实测源(功率计/裁判系统)专用遗忘因子。
 * 门控生效后, RLS 是"每个实测样本更新一次"而不是每拍更新, 迭代频率下降到 10~50Hz,
 * 因此遗忘因子必须同步放大, 否则有效记忆长度会从 10s 缩成零点几秒, 参数剧烈抖动。
 *   0.998 @ 20Hz ≈ 2.5s 有效窗口; 0.999 @ 20Hz ≈ 5s。
 * 现场经验: 先取 0.998 跑一圈, 若 k1/k2 抖动明显就加大到 0.999。
 */
#define PM_RLS_LAMBDA_SLOW 0.998f
/** RLS 协方差矩阵初值 */
#define PM_RLS_DELTA 1e-5f
/** 辨识结果下限(防止 k1/k2 收敛到 0 或负数) */
#define PM_RLS_MIN_PARAM 1e-5f
/** 辨识结果上限(防止发散) */
#define PM_RLS_MAX_K1 10.0f
#define PM_RLS_MAX_K2 20.0f
/** 实测功率死区(W): 实测功率过小时(近似静止/空载)不更新 RLS, 避免辨识失真 */
#define PM_RLS_POWER_DEADZONE 5.0f
/**
 * 样本激励死区(rad/s): Σ|ω| 低于该值时底盘近似静止, 样本向量退化(φ≈0),
 * 此时更新只会按遗忘因子不断放大协方差矩阵 P, 待重新运动时 θ 会跳变,
 * 故不更新 RLS。(必须大于 0, 以便在"电机失能标定 k3"等长期静止工况下保护辨识结果)
 */
#define PM_RLS_MIN_EXCITATION 5.0f

/** 误差置信度的上下阈值(输出轴角速度 rad/s): Σ|目标角速度 - 反馈角速度|
 *  参考实现 RM2024-PowerModule 中的 setAv/curAv 就是输出轴 rad/s, 因此直接沿用 15/20。
 *  ⚠️ 不能直接拿转子 rpm 比较: 转子 rpm 的数值约为输出轴 rad/s 的 133.7 倍
 *     (= REDUCTION_RATIO_WHEEL / RPM_2_RAD_PER_SEC), 否则很小的误差就会让 conf
 *     饱和到 1, 几乎全程按误差分配。 */
#define PM_ERROR_CONF_UPPER 20.0f
#define PM_ERROR_CONF_LOWER 15.0f

/** 安全裕度: 实际可用功率 = 功率上限 * (1 - PM_POWER_COMPENSATION_ALPHA) */
#define PM_POWER_COMPENSATION_ALPHA 0.02f

/* ==================== 裁判系统功率上限(档位表) ====================
 * 参考 RM2024-PowerModule: 裁判系统在线时用其下发的上限; 断连时按"兵种 + 机器人等级"
 * 查表回退(数据取自 RM2024 官方规则手册, 仅适配标准步兵)。 */
#define PM_REFEREE_MAX_LEVEL 10
typedef enum
{
    PM_DIVISION_INFANTRY = 0, /**< 步兵 */
    PM_DIVISION_HERO,         /**< 英雄 */
    PM_DIVISION_SENTRY,       /**< 哨兵 */
} PowerDivision_e;

/** 英雄底盘功率上限(W), 下标 = 等级-1 */
extern const uint8_t PM_RefereeHeroPowerLimit[PM_REFEREE_MAX_LEVEL];
/** 步兵底盘功率上限(W), 下标 = 等级-1 */
extern const uint8_t PM_RefereeInfantryPowerLimit[PM_REFEREE_MAX_LEVEL];
/** 哨兵底盘功率上限(W), 与等级无关 */
#define PM_REFEREE_SENTRY_POWER_LIMIT 100U

/** 裁判断连时的保守系数(参考 CAP_REFEREE_BOTH_GG_COE): 上限 = 查表值 * 系数 */
#define PM_REFEREE_BOTH_GG_COE 0.85f
/** 用户可配置功率下限 = 裁判上限 * 该系数(参考 MIN_MAXPOWER_CONFIGURED) */
#define PM_MIN_MAXPOWER_COEF 0.8f

/* ========================== 能量环(Energy Loop) ==========================
 * 缓冲能量(buffer_energy)是裁判给底盘的功率余量, 消耗规则:
 *   实测功率 ≤ chassis_power_limit 时不消耗; 只有实测功率**超过**上限时, 超出的部分
 *   才从缓冲能量里扣。扣光后若仍超功率 → 扣血。
 * ⚠️ 本季规则: 被扣掉的缓冲能量**不会回充**, 用完就没了。
 *
 * 因此有多种截然不同的用法, 由 PM_ENERGY_MODE 选择:
 *   OFF      完全不干预, 上限 = referee_max_power
 *   GUARD    低位兜底: 只在缓冲能量快见底时降额, 之上不干预(保守打法)
 *   BUDGET   当额度用(本季采用): 只要缓冲能量高于 reserve, 就按剩余额度把功率上限**抬高**,
 *            允许底盘在需要时主动超功率, 把这块额度花在加速爆发上;
 *            额度越少超额越小, 降到 reserve 时自动收回到裁判上限。
 *   RECHARGE 可回充赛制(RM2024 开源)双 PD(√E 域): base 50J / full 60J 促使其回充(本季不适用)
 *
 * BUDGET 控制律:
 *      bonus = clamp( (E_feedback - PM_ENERGY_BUDGET_RESERVE) / PM_ENERGY_BUDGET_HORIZON,
 *                     0, PM_ENERGY_BUDGET_MAX )
 *      base_max_power = full_max_power = referee_max_power + bonus
 *   → 满额(60J)时超额 = (60-10)/5 = 10W; 降到 35J 时超额 5W; 到 reserve(10J)时超额 0。
 *   ⚠️ 该模式下 SetPowerLimit() 设定的 user_max_power 会被抬高后的上限越过,
 *      即底盘允许以 referee_max_power + bonus 运行, 以消耗缓冲能量。
 *
 * 两路输出统一记为 base_max_power / full_max_power, 最终生效上限:
 *      max_power = clamp(user_configured, full_max_power, base_max_power)
 *   energy_base.output 语义随模式变化: GUARD = 削减量(W); BUDGET = 超额额度(W)。
 */
#define PM_ENERGY_MODE_OFF 0
#define PM_ENERGY_MODE_GUARD 1
#define PM_ENERGY_MODE_BUDGET 2
#define PM_ENERGY_MODE_RECHARGE 3
/** 能量环工作模式(本季: 缓冲能量当额度用) */
#define PM_ENERGY_MODE PM_ENERGY_MODE_BUDGET

/* --- BUDGET 模式参数(缓冲能量当额度用) --- */
/** 保留不花的缓冲能量(J): 低于该值不再超额(留作应急) */
#define PM_ENERGY_BUDGET_RESERVE 10.0f
/** 额度分摊时长(s): 剩余额度 / 该值 = 本周期允许的超额功率(W) */
#define PM_ENERGY_BUDGET_HORIZON 5.0f
/** 超额功率上限(W): 防止额度被一次性放完 */
#define PM_ENERGY_BUDGET_MAX 20.0f

/* --- GUARD 模式参数(低位兜底) --- */
/** 兜底保留的缓冲能量(J): 高于该值完全不干预, 低于该值才开始降额 */
#define PM_ENERGY_BUFF_RESERVE 5.0f
/** GUARD 模式 P 增益(W / √J) */
#define PM_ENERGY_KP_NR 15.0f
/** GUARD 模式 D 增益(W·s / √J), 默认不用(D 项在低能量区易震荡) */
#define PM_ENERGY_KD_NR 0.0f
/** GUARD 模式兜底功率下限(W): 能量见底时也不会把功率削到该值以下 */
#define PM_ENERGY_MIN_POWER 20.0f

/* --- RECHARGE 模式参数(RM2024 可回充, 本季不适用) --- */
/** 能量环 P 增益(W / √J), 参考 POWER_PD_KP */
#define PM_ENERGY_KP 50.0f
/** 能量环 D 增益(W·s / √J), 参考 PD 参数中的 0.2 */
#define PM_ENERGY_KD 0.2f
/** 单路能量环输出限幅(W), 参考 MAX_CAP_POWER_OUT */
#define PM_ENERGY_MAX_OUT 300.0f
/** full 路能量目标(J): 缓冲能量满值(60J) */
#define PM_ENERGY_FULL_BUFF_SET 60.0f
/** base 路能量目标(J): 让缓冲能量维持在该值附近 */
#define PM_ENERGY_BASE_BUFF_SET 50.0f
/** 能量环运算周期(s), 与电机控制任务一致(1kHz) */
#define PM_ENERGY_DT 0.001f

/* ======================= 超级电容(能量环) =======================
 * 电容并联在母线上: 底盘要多少、母线(裁判)只给多少, 差额由电容充/放。
 * 因此"功率上限"不再只由裁判决定, 而是:
 *      高负载且获得 Shift 许可时，按可用放电功率补足差额。
 *      低负载时从电机预算中扣除充电功率。
 * 电容该充多少/放多少, 由下面这路 √level 能量环算出来, 经 CAN 0x111 下发给超电板:
 *      cap_cmd > 0 充电(电容吸收母线余量)   < 0 放电(电容向母线补功率)
 *
 * 与超电固件(User/types.h)同步: level = (Vcap² - 5²)/(24² - 5²) × 255。
 * 正常放电在 7V 截止, 超电板回升到 7.5V 才重新启动, 电压环低压钳制为 5V。
 * 放电额度用电压计算, 避免整数 level 和 CAN 功率死区造成提前停放。
 */
/** 启用超级电容能量环(0 = 完全退回"只用裁判上限"的老行为) */
#define PM_CAP_ENABLE 1
/** 电容在线时底盘允许的最大功率(W): 裁判上限 + 该值(参考 MAX_CAP_POWER_OUT) */
#define PM_CAP_MAX_POWER_OUT 150.0f
/** 满能量点, 与超电板 CAP_LEVEL_FULL 一致, 约 23V。 */
#define PM_CAP_LEVEL_FULL 234.0f
#define PM_CAP_V_EMPTY 5.0f
#define PM_CAP_V_FULL 24.0f
#define PM_CAP_V_DISCHARGE 7.0f
#define PM_CAP_DIS_MIN_CMD 4.0f  // 超过超电板 3W 启动门槛, 保留末段放电能力
#define PM_CAP_DIS_CURRENT_MAX 8.0f  // 与超电板放电限流一致
/** 能量环 P 增益(W / √level)。 */
#define PM_CAP_KP 20.0f
/** 充电功率上限(W): 30F 模组约 6A, 再大电容电压上升过快、DCDC 也吃力 */
#define PM_CAP_CHG_MAX 30.0f
/** 放电功率上限(W): 受 DCDC 与电容内阻限制(150W 时压降约 3V) */
#define PM_CAP_DIS_MAX 150.0f
/** 充电留白(W): 预估需求之上再多留这么多余量, 避免"需求刚好等于实测"时功率环抖动 */
#define PM_CAP_CHG_HEADROOM 2.0f
/** 指令死区(W): |cmd| 小于该值直接归零, 防止 CAN 上长期发 ±0.3W 让超电板反复切模式 */
#define PM_CAP_CMD_DEADBAND 2.0f

/** 超级电容能量环状态(power_manager 内部使用) */
typedef struct
{
    uint8_t enable;   /**< 1 = 能量环接管功率上限 */
    uint8_t discharge_allowed; /**< Shift 放电许可，不影响低负载充电 */
    int16_t sent_w;   /**< 最近一次成功提交 CAN 的整瓦指令，正充负放 */
    uint8_t online;   /**< 1 = 超电板在线(由 chassis.c 每周期喂) */
    uint8_t state;    /**< 超电板上报的状态: 1 HOLD 2 CHARGE 3 DISCHARGE 4 FAULT */
    uint8_t fault;    /**< 超电板故障位: bit0 母线欠压 bit1 母线过压 bit2 电容过压
                           bit3 电容过流 bit4 母线过流 */
    float level;      /**< 电容能量等级 0..255(超电板算好上报) */
    float volt;       /**< 电容电压(V) */
    float cmd_w;      /**< 下发功率指令(W): >0 充, <0 放 */
    float p_chg_allow; /**< 能量环本周期允许的充电功率(W) */
    float p_dis_allow; /**< 能量环本周期允许的放电功率(W) */
} PowerCap_s;

/* ============================== 数据结构 ============================== */

/** 电机/底盘功率模型参数 */
typedef struct
{
    float k1;           /**< 转速损耗系数 [W·s/rad], 由 RLS 在线辨识 */
    float k2;           /**< 力矩平方损耗系数 [W/(N·m)²], 由 RLS 在线辨识 */
    float k3;           /**< 底盘静态损耗 [W], 保守常数 */
    float torque_const; /**< 电流原始值 → 力矩(N·m) 换算系数 */
} PowerModel_s;

/** 二维递归最小二乘(辨识 k1、k2) */
typedef struct
{
    float lambda;       /**< 遗忘因子 */
    float p[2][2];      /**< 协方差矩阵 */
    float theta[2];     /**< 待辨识参数 [k1, k2] */
    uint32_t update_cnt;/**< 累计更新次数(可用于判断辨识是否生效) */
} PowerRLS_s;

/** 单个底盘电机的运行数据 */
typedef struct
{
    float pid_output;      /**< PID 输出(电流指令, 原始尺度) */
    float max_output;      /**< 电流指令限幅(绝对值) */
    float set_speed;       /**< 目标转速(转子 rpm), 仅用于误差加权的功率分配 */
    float cur_speed;       /**< 反馈转速(转子 rpm), 模型内通过 MotorOmegaRadPerSec() 折算到输出轴 */
    float feedback_torque; /**< 反馈力矩(N·m, 输出轴), 由反馈电流换算 */
    float cmd_power;       /**< 本周期该电机预测消耗的功率(W) */
    uint8_t connected;     /**< 电调是否在线(1 在线 / 0 离线) */
} PowerMotorObj_s;

/**
 * @brief 能量环单路 PD 状态(√E 域)
 * @note  两路各持有一个: base(E_set=50J) 与 full(E_set=60J)
 */
typedef struct
{
    float set_point; /**< 能量目标值(J) */
    float kp;        /**< P 增益 */
    float kd;        /**< D 增益 */
    float err;       /**< 本次误差 e = √set - √feedback */
    float last_err;  /**< 上次误差(D 项用) */
    float output;    /**< 本路输出(功率削减量, W) */
    float max_power; /**< 本路给出的功率上限(W) */
} PowerPD_s;

/** 底盘功率管理器(四电机) */
typedef struct
{
    PowerModel_s model;              /**< 功率模型参数 */
    PowerRLS_s rls;                  /**< RLS 辨识器 */
    PowerPD_s energy_base;           /**< 能量环 base 路(E_set=50J) */
    PowerPD_s energy_full;           /**< 能量环 full 路(E_set=60J) */
    PowerMotorObj_s motor[PM_MOTOR_CNT]; /**< 四个电机的运行数据 */

    float user_max_power;   /**< 用户期望的功率上限(W), 由 CHASSIS_TOTAL_POWER_LIMIT 提供 */
    float max_power;        /**< 本周期实际生效的功率上限(W) */
    float measured_power;   /**< 实测底盘总功率(W), 来自超级电容/裁判系统/功率计 */
    uint8_t measured_valid; /**< 实测功率是否有效 */
    uint8_t rls_enable;     /**< 是否允许 RLS 在线辨识 */

    /* ---- 低频实测功率源(功率计/裁判系统 10~50Hz)专用: 新样本门控 + 窗口匹配 ----
     * 低频源的固有问题: 控制环 1kHz 每拍迭代, 但实测值只有 10~50Hz => 同一个 P_meas 会被
     * 反复拿去拟合每拍都在变的 φ, 参数必然被拉飞(power_manager.h 中 PM_RLS_ENABLE 的注释
     * 记录的就是这个现象)。解决办法: 每收到一个**新**样本只做**一次**更新, 且这次更新使用
     * 的 φ 是"上一个采样间隔内的平均值", 与 P_meas 的积分窗口在时间上对齐。
     * 接口见 ChassisPowerManagerSetMeasuredPowerWithSeq()。 */
    uint8_t measured_window_reset;       /**< 1 = 收到了新样本, 下一拍开始新的累加窗口 */
    uint16_t measured_window_cnt;        /**< 当前窗口已累加的控制周期数 */
    float measured_window_sum_omega;     /**< 窗口内 Σ|ω| 的累加 */
    float measured_window_sum_tau2;      /**< 窗口内 Στ² 的累加 */
    float measured_window_sum_eff_power; /**< 窗口内 Σ(τ·ω) 的累加 */
    float measured_window_sum_predict;   /**< 窗口内 Σ(P̂) 的累加(闭环自检用) */
    float measured_window_phi[2];        /**< 上一个完整窗口的平均 φ̄ = [Σ|ω|, Στ²] */
    float measured_window_eff_power;     /**< 上一个完整窗口的平均 Στ·ω */
    float measured_window_predict;       /**< 上一个完整窗口的平均模型预测功率 */
    uint16_t measured_window_cycles;     /**< 上一个完整窗口覆盖的控制周期数(诊断用) */
    uint32_t measured_seq;               /**< 最近一次收到的实测样本序号(由数据源递增) */
    uint32_t rls_seq_ack;                /**< 已经被 RLS 消费掉的样本序号 */
    uint8_t measured_seq_mode;           /**< 1 = 已启用新样本门控(关闭高频兼容路径) */
    float last_rls_power;                /**< 上一次真正用于 RLS 更新的实测值(用于识别陈旧数据) */

    /* ---- 裁判系统反馈(参见 ChassisPowerManagerSetRefereeFeedback) ---- */
    uint8_t referee_online;    /**< 裁判系统是否在线 */
    float referee_max_power;   /**< 裁判功率上限(W); 在线时取其下发值, 断连时查表 */
    float power_upper_limit;   /**< 物理功率上限(W, 无电容时 = referee_max_power) */
    float base_max_power;      /**< 能量环 base 路给出的功率上限(W) */
    float full_max_power;      /**< 能量环 full 路给出的功率上限(W) */
    float power_buff;          /**< 缓冲能量反馈(J) */
    uint8_t robot_level;       /**< 机器人等级(1..PM_REFEREE_MAX_LEVEL) */
    PowerDivision_e division;  /**< 兵种 */

    /* ---- 超级电容能量环(参见 PowerCapUpdate) ---- */
    PowerCap_s cap;            /**< 电容状态与能量环输出; 电容不在线时整段不参与计算 */

    /* ---- 电机掉线处理: 掉线后 1s 内仍按最后有效反馈计功率 ---- */
    uint16_t motor_disconnect_cnt[PM_MOTOR_CNT]; /**< 掉线持续计数(周期) */
    float last_fb_torque[PM_MOTOR_CNT];          /**< 最后有效反馈力矩(N·m) */
    float last_fb_omega[PM_MOTOR_CNT];           /**< 最后有效反馈角速度(rad/s) */

    float sum_cmd_power;    /**< 限幅前预测总功率(W) */
    float effective_power;  /**< 实际输出功率 Σ(τ·ω) (W) */
    float estimated_power;  /**< 模型预测的总功率(W, 基于反馈量) */
    float output[PM_MOTOR_CNT]; /**< 限幅后的电流指令 */
} ChassisPowerManager_s;

/* ============================== 接口 ============================== */

/**
 * @brief 初始化底盘功率管理器
 * @param cpm       管理器实例
 * @param max_power 底盘功率上限(W), 一般传入 CHASSIS_TOTAL_POWER_LIMIT
 */
void ChassisPowerManagerInit(ChassisPowerManager_s *cpm, float max_power);

/**
 * @brief 设置底盘功率上限(W)
 * @note  设置的是"用户期望上限", 实际生效上限每周期由能量环在此基础上计算(见 ChassisPowerManagerCalc)
 */
void ChassisPowerManagerSetMaxPower(ChassisPowerManager_s *cpm, float max_power);

/**
 * @brief 获取本周期实际生效的功率上限(W)
 * @note  与 cpm->max_power 相同, 能量环削功率时会小于用户设置的上限
 */
float ChassisPowerManagerGetMaxPower(const ChassisPowerManager_s *cpm);

/**
 * @brief 提供裁判系统反馈(功率上限/等级/兵种/缓冲能量), 供能量环与档位回退使用
 * @param cpm           管理器实例
 * @param power_limit   裁判下发的底盘功率上限(W)
 * @param robot_level   机器人等级(1..PM_REFEREE_MAX_LEVEL)
 * @param division      兵种(步兵/英雄/哨兵)
 * @param buffer_energy 缓冲能量(J)
 * @param online        1 = 裁判系统在线且数据有效; 0 = 断连(按档位表回退)
 */
void ChassisPowerManagerSetRefereeFeedback(ChassisPowerManager_s *cpm, float power_limit,
                                           uint8_t robot_level, PowerDivision_e division,
                                           float buffer_energy, uint8_t online);

/**
 * @brief 提供底盘实测总功率(超级电容或裁判系统反馈)
 * @param cpm    管理器实例
 * @param power  实测功率(W)
 * @param valid  1 表示数据可信(可以用于 RLS 辨识); 0 表示无有效反馈(如电容与裁判系统均断连)
 */
void ChassisPowerManagerSetMeasuredPower(ChassisPowerManager_s *cpm, float power, uint8_t valid);

/**
 * @brief 提供底盘实测总功率 + 样本序号(低频实测源专用, 如功率计/裁判系统)
 *
 * @param cpm    管理器实例
 * @param power  实测功率(W), 应为"底盘支路"功率(已扣除云台/发射/图传等非底盘负载)
 * @param valid  1 表示数据可信; 0 表示无有效反馈
 * @param seq    样本序号, 由数据源每收到一个新样本加一
 *
 * @note 这是让 RLS 能在 10~50Hz 低频实测源上安全工作的关键接口:
 *       1) seq 不变 => 不触发更新(同一个实测值绝不会被用来拟合多个不同的 φ);
 *       2) seq 变化 => 只触发**一次**更新, 且用上个采样间隔的**平均** φ̄;
 *       3) 因为只在新样本到来时迭代, 遗忘因子应明显增大(见 PM_RLS_LAMBDA_SLOW)。
 *       用 ChassisPowerManagerSetMeasuredPower() 时不带门控, 只适用于高频源(≥500Hz)。
 */
void ChassisPowerManagerSetMeasuredPowerWithSeq(ChassisPowerManager_s *cpm, float power,
                                                uint8_t valid, uint32_t seq);

/**
 * @brief 使能/失能 RLS 在线辨识
 * @param enable 0 失能 / 1 使能
 */
void ChassisPowerManagerSetRLSEnable(ChassisPowerManager_s *cpm, uint8_t enable);

/**
 * @brief 更新单个底盘电机的运行数据(每个控制周期调用一次)
 * @param cpm              管理器实例
 * @param idx              电机下标(0 ~ PM_MOTOR_CNT-1)
 * @param pid_output       PID 计算得到的电流指令(原始尺度)
 * @param max_output       该电机电流指令限幅(绝对值)
 * @param set_speed_rpm    目标转速(rpm)
 * @param cur_speed_rpm    反馈转速(rpm)
 * @param feedback_current 反馈电流(原始尺度, 用于 RLS 与实测功率计算)
 * @param connected        电调是否在线(1 在线 / 0 离线)
 */
void ChassisPowerManagerUpdateMotor(ChassisPowerManager_s *cpm, uint8_t idx,
                                    float pid_output, float max_output,
                                    float set_speed_rpm, float cur_speed_rpm,
                                    float feedback_current, uint8_t connected);

/**
 * @brief 执行功率控制: 预测功率 → 超限则分配功率并解算力矩 → 输出限幅后的电流指令
 * @note  同时内部会调用 RLS 更新 k1、k2(条件满足时), 结果写入 cpm->output[]
 */
void ChassisPowerManagerCalc(ChassisPowerManager_s *cpm);

/**
 * @brief 喂入超级电容反馈(每个控制周期调用一次, 在 ChassisPowerManagerCalc 之前)
 * @param cpm     管理器实例
 * @param level   电容能量等级 0..255(超电板 0x112 第 3 字节, 由电容电压换算)
 * @param volt    电容电压(V)，用于放电限流和低压保护
 * @param state   超电板状态: 1 HOLD / 2 CHARGE / 3 DISCHARGE / 4 FAULT
 * @param fault   超电板故障位(非 0 时本周期不接管功率上限)
 * @param online  1 = 100ms 内收到过超电板报文
 * @note  电容在线且无故障时, 功率上限由 PowerCapUpdate() 接管;
 *        否则自动退回基于裁判缓冲能量的老能量环(见 PM_ENERGY_MODE)。
 */
void ChassisPowerManagerSetCapFeedback(ChassisPowerManager_s *cpm, float level, float volt,
                                       uint8_t state, uint8_t fault, uint8_t online);

/**
 * @brief 取本周期应下发给超电板的功率指令(W): >0 充电, <0 放电
 * @note  直接写进 CAN 0x111 的 byte[2:3](int16 大端), 由 chassis.c 发给超电板
 */
float ChassisPowerManagerGetCapCmd(ChassisPowerManager_s *cpm);

/**
 * @brief 使能/失能超级电容能量环(0 = 退回只用裁判上限)
 */
void ChassisPowerManagerSetCapEnable(ChassisPowerManager_s *cpm, uint8_t enable);

#endif // !POWER_MANAGER_H
