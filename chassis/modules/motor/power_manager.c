/**
 * @file power_manager.c
 * @brief 底盘功率控制模块实现, 移植自 RM2024-PowerModule (ENTERPRIZE 战队开源功率控制)
 *        包含: 三参数电机功率模型 / 二维 RLS 在线辨识 k1、k2 / 按误差的功率分配 / 力矩解算限幅
 */

#include "power_manager.h"
#include "general_def.h"
#include "robot_def.h" // 取 REDUCTION_RATIO_WHEEL, 用于转子转速 → 输出轴角速度的折算

#include <math.h>
#include <stddef.h>
#include <string.h>


/* ==================== 裁判系统功率档位表(RM2024 规则手册) ==================== */
const uint8_t PM_RefereeHeroPowerLimit[PM_REFEREE_MAX_LEVEL]     = {55, 60, 65, 70, 75, 80, 85, 90, 100, 120};
const uint8_t PM_RefereeInfantryPowerLimit[PM_REFEREE_MAX_LEVEL] = {50, 50, 55, 60, 65, 70, 75, 80, 90, 100};

/** 电机掉线后仍按最后反馈计功率的保持周期数(1kHz 下 1000 = 1s, 参考开源实现) */
#define PM_MOTOR_DISCONNECT_HOLD 1000U

/* ============================== RLS 实现 ============================== */

/**
 * @brief 初始化 RLS
 * @param rls     RLS 实例
 * @param delta   协方差矩阵初值
 * @param lambda  遗忘因子
 * @param k1, k2  待辨识参数的初值
 */
static void PowerRLSInit(PowerRLS_s *rls, float delta, float lambda, float k1, float k2)
{
    if (rls == NULL)
        return;

    memset(rls, 0, sizeof(PowerRLS_s));
    rls->lambda = lambda;
    rls->theta[0] = k1;
    rls->theta[1] = k2;
    rls->p[0][0] = delta;
    rls->p[1][1] = delta;
}

/**
 * @brief 执行一次 RLS 迭代(常规递推最小二乘, 带遗忘因子)
 *        K = P·φ / (λ + φᵀ·P·φ)
 *        θ = θ + K·(y - φᵀ·θ)
 *        P = (P - K·φᵀ·P) / λ
 * @param rls  RLS 实例
 * @param phi  样本向量(2 维)
 * @param y    期望输出(实测值)
 */
static void PowerRLSUpdate(PowerRLS_s *rls, const float phi[2], float y)
{
    float pphi[2];      /* P·φ */
    float phi_p_phi;    /* φᵀ·P·φ */
    float denom;
    float gain[2];      /* K */
    float predict;
    float err;
    float p_new[2][2];  /* 更新后的协方差矩阵, 先算完再整体写回 */
    uint8_t i, j;

    if (rls == NULL)
        return;

    pphi[0] = rls->p[0][0] * phi[0] + rls->p[0][1] * phi[1];
    pphi[1] = rls->p[1][0] * phi[0] + rls->p[1][1] * phi[1];
    phi_p_phi = phi[0] * pphi[0] + phi[1] * pphi[1];

    denom = rls->lambda + phi_p_phi;
    if (denom < 1e-12f)
        return; /* 数值异常, 跳过本次更新避免发散 */

    gain[0] = pphi[0] / denom;
    gain[1] = pphi[1] / denom;

    predict = phi[0] * rls->theta[0] + phi[1] * rls->theta[1];
    err = y - predict;

    rls->theta[0] += gain[0] * err;
    rls->theta[1] += gain[1] * err;

    for (i = 0; i < 2; ++i)
    {
        for (j = 0; j < 2; ++j)
        {
            /* (K·φᵀ·P)[i][j] = K[i] * (φ[0]·P[0][j] + φ[1]·P[1][j]) */
            float kp_ij = gain[i] * (phi[0] * rls->p[0][j] + phi[1] * rls->p[1][j]);
            p_new[i][j] = (rls->p[i][j] - kp_ij) / rls->lambda;
        }
    }

    memcpy(rls->p, p_new, sizeof(p_new));
    rls->update_cnt++;
}

/* ============================== 对外接口 ============================== */

void ChassisPowerManagerInit(ChassisPowerManager_s *cpm, float max_power)
{
    if (cpm == NULL)
        return;

    memset(cpm, 0, sizeof(ChassisPowerManager_s));

    cpm->model.k1 = PM_DEFAULT_K1;
    cpm->model.k2 = PM_DEFAULT_K2;
    cpm->model.k3 = PM_DEFAULT_K3;
    cpm->model.torque_const = PM_DEFAULT_TORQUE_CONST;

    PowerRLSInit(&cpm->rls, PM_RLS_DELTA, PM_RLS_LAMBDA, PM_DEFAULT_K1, PM_DEFAULT_K2);

    cpm->max_power = max_power;
    cpm->user_max_power = max_power;
    cpm->measured_power = 0.0f;
    cpm->measured_valid = 0;
    cpm->rls_enable = PM_RLS_ENABLE; /* 1 = 在线辨识(需配合 WithSeq 门控接口) */

    /* 低频实测源的窗口累加器: 全部清零, 等第一个样本到来才开始积累 */
    cpm->measured_window_reset = 0;
    cpm->measured_window_cnt = 0;
    cpm->measured_window_cycles = 0;
    cpm->measured_seq = 0;
    cpm->rls_seq_ack = 0;
    cpm->measured_seq_mode = 0;
    cpm->last_rls_power = -1.0f; /* 初值取负数, 保证第一帧一定能通过"数值有变化"的判断 */


    /* 能量环初始化: 控制律由 PM_ENERGY_MODE 选择 */
#if PM_ENERGY_MODE == PM_ENERGY_MODE_GUARD
    /* GUARD: 单路低位兜底, 保留 reserve 额度 */
    cpm->energy_base.set_point = PM_ENERGY_BUFF_RESERVE;
    cpm->energy_base.kp = PM_ENERGY_KP_NR;
    cpm->energy_base.kd = PM_ENERGY_KD_NR;
#else
    cpm->energy_base.set_point = PM_ENERGY_BASE_BUFF_SET;
    cpm->energy_base.kp = PM_ENERGY_KP;
    cpm->energy_base.kd = PM_ENERGY_KD;
#endif
    cpm->energy_full.set_point = PM_ENERGY_FULL_BUFF_SET;
    cpm->energy_full.kp = PM_ENERGY_KP;
    cpm->energy_full.kd = PM_ENERGY_KD;

    /* 裁判系统状态: 默认断连, 按步兵 1 级兜底 */
    cpm->referee_online = 0;
    cpm->robot_level = 1;
    cpm->division = PM_DIVISION_INFANTRY;
    cpm->referee_max_power = (float)PM_RefereeInfantryPowerLimit[0];
    cpm->power_upper_limit = cpm->referee_max_power;
    cpm->base_max_power = max_power;
    cpm->full_max_power = max_power;

    /* 超级电容能量环: 是否接管由 enable 决定, 在线与否等 SetCapFeedback 喂进来 */
    cpm->cap.enable = PM_CAP_ENABLE;
    cpm->cap.online = 0;
    cpm->cap.level = 255.0f; /* 未收到反馈前按满电处理: 不放电、不抢充电 */
    cpm->cap.cmd_w = 0.0f;
}

void ChassisPowerManagerSetMaxPower(ChassisPowerManager_s *cpm, float max_power)
{
    if (cpm == NULL)
        return;

    cpm->user_max_power = max_power;
    cpm->max_power = max_power;
}

float ChassisPowerManagerGetMaxPower(const ChassisPowerManager_s *cpm)
{
    if (cpm == NULL)
        return 0.0f;

    return cpm->max_power;
}

void ChassisPowerManagerSetRefereeFeedback(ChassisPowerManager_s *cpm, float power_limit,
                                           uint8_t robot_level, PowerDivision_e division,
                                           float buffer_energy, uint8_t online)
{
    float limit;

    if (cpm == NULL)
        return;

    cpm->referee_online = online ? 1U : 0U;
    cpm->power_buff = buffer_energy;
    cpm->division = division;

    if (robot_level < 1U)
        robot_level = 1U;
    if (robot_level > PM_REFEREE_MAX_LEVEL)
        robot_level = PM_REFEREE_MAX_LEVEL;
    cpm->robot_level = robot_level;

    if (online && power_limit > 0.0f)
    {
        limit = power_limit;
    }
    else
    {
        /* 裁判断连: 按兵种 + 等级查表(保守系数在后文能量环处统一施加) */
        switch (division)
        {
        case PM_DIVISION_HERO:
            limit = (float)PM_RefereeHeroPowerLimit[robot_level - 1U];
            break;
        case PM_DIVISION_SENTRY:
            limit = (float)PM_REFEREE_SENTRY_POWER_LIMIT;
            break;
        default:
            limit = (float)PM_RefereeInfantryPowerLimit[robot_level - 1U];
            break;
        }
    }

    cpm->referee_max_power = limit;
    cpm->power_upper_limit = limit; /* 无超级电容: 物理上限 = 裁判上限 */
}

/**
 * @brief 超级电容能量环(√level 域), 直接接管本周期功率上限
 *
 * 与裁判缓冲能量那路能量环的区别:
 *   那一路是"从裁判手里多要一点额度", 受裁判规则约束(本季扣了不回充);
 *   这一路是"用自己车上的电容", 只受电容能量与 DCDC 能力约束, 可以大进大出。
 *   所以两路不能同时生效: 电容在线且无故障时由本函数全权决定 max_power,
 *   并顺便通过 cap.cmd_w 告诉超电板该充/该放多少; 电容不在线时本函数直接返回,
 *   由 EnergyLoopUpdate() 的老逻辑兜底。
 *
 * 控制律(level 由超电板算好: 0..255 对应 Vcap 5V..24V):
 *   p_chg_allow = KP·(√LEVEL_FULL − √level)    满电→0, 空电→满功率充
 *   p_dis_allow 按电压对应的能量等级计算, 7V 截止, 末段保留 4W 能力
 *   demand > ref :  assist = min(demand−ref, p_dis_allow);  cmd = −assist;  max = ref + min(assist, 已提交的放电功率)
 *   demand ≤ ref :  room   = min(ref−demand−留白, p_chg_allow); cmd = +room;  max = ref−room
 *
 * 为什么用"需求跟随"而不是"抬高裁判上限":
 *   cap_cmd 是绝对功率指令(>0 充 <0 放)。若简单地按 ref − max_power 算,
 *   底盘静止(需求≈0)时 max 被抬高, 差值会变成"放电", 等于往空母线上灌功率,
 *   电压会一路顶到过压。改成按 demand 算, 空闲时 cmd 自然是"充电",
 *   而且充电功率只取"裁判还会给、但电机没要"的那部分, 不会把电容充爆。
 *
 * @param cpm    管理器实例
 * @param demand 上一控制周期预测的电机总功率(W), 传 cpm->sum_cmd_power
 */
static void PowerCapUpdate(ChassisPowerManager_s *cpm, float demand)
{
    PowerCap_s *cap = &cpm->cap;
    float ref, level, cmd;


    if (!cap->enable)
    {
        cap->cmd_w = 0.0f;
        return;
    }

    /* 电容不在线 / 超电板自保护: 本周期不接管, 让裁判缓冲能量那路继续工作 */
    if (!cap->online || cap->fault != 0U || cap->state == 4U)
    {
        cap->cmd_w = 0.0f;
        cap->p_chg_allow = 0.0f;
        cap->p_dis_allow = 0.0f;
        return;
    }

    // 在线时尊重有效裁判上限，离线时使用降额回退值。
    ref = fminf(cpm->user_max_power, cpm->referee_online ?
                cpm->referee_max_power : cpm->base_max_power);
    if (demand > ref + PM_CAP_DIS_MAX)
        demand = ref + PM_CAP_DIS_MAX;

    level = cap->level;
    if (level < 0.0f)
        level = 0.0f;
    if (level > 255.0f)
        level = 255.0f;
    cap->level = level;

    /* √level 能量环: 越接近满电越不肯充, 越接近空电越不肯放, 天然不需要额外的满/空判据 */
    cap->p_chg_allow = PM_CAP_KP * (sqrtf(PM_CAP_LEVEL_FULL) - sqrtf(level));
    // 直接使用电压, 7V 以上保留至少 4W 能力, 跨过 CAN 整数编码和启动死区。
    // 需求不足时仍按实际需求发指令, 不强制向空载母线放电。
    cap->p_dis_allow = 0.0f;
    if (cap->discharge_allowed && cap->volt > PM_CAP_V_DISCHARGE)
    {
        float dis_level = (cap->volt * cap->volt - PM_CAP_V_EMPTY * PM_CAP_V_EMPTY) /
                          (PM_CAP_V_FULL * PM_CAP_V_FULL - PM_CAP_V_EMPTY * PM_CAP_V_EMPTY) * 255.0f;
        float stop_level = (PM_CAP_V_DISCHARGE * PM_CAP_V_DISCHARGE - PM_CAP_V_EMPTY * PM_CAP_V_EMPTY) /
                           (PM_CAP_V_FULL * PM_CAP_V_FULL - PM_CAP_V_EMPTY * PM_CAP_V_EMPTY) * 255.0f;
        cap->p_dis_allow = PM_CAP_KP * (sqrtf(dis_level) - sqrtf(stop_level));
        if (cap->p_dis_allow < PM_CAP_DIS_MIN_CMD)
            cap->p_dis_allow = PM_CAP_DIS_MIN_CMD;
        if (cap->p_dis_allow > cap->volt * PM_CAP_DIS_CURRENT_MAX)
            cap->p_dis_allow = cap->volt * PM_CAP_DIS_CURRENT_MAX;
    }
    if (cap->p_chg_allow < 0.0f || cap->volt >= PM_CAP_V_FULL)
        cap->p_chg_allow = 0.0f;
    if (cap->p_dis_allow < 0.0f)
        cap->p_dis_allow = 0.0f;
    if (cap->p_chg_allow > PM_CAP_CHG_MAX)
        cap->p_chg_allow = PM_CAP_CHG_MAX;
    if (cap->p_dis_allow > PM_CAP_DIS_MAX)
        cap->p_dis_allow = PM_CAP_DIS_MAX;

    if (demand > ref)
    {
        /* 底盘要得比裁判给的多: 差额由电容补, 上限同步抬到"裁判上限 + 电容补的量" */
        float assist = demand - ref;

        if (assist > cap->p_dis_allow)
            assist = cap->p_dis_allow;
        if (assist > PM_CAP_DIS_MAX)
            assist = PM_CAP_DIS_MAX;

        cmd = -assist;
        // 1 kHz 电机任务不能提前花掉尚未在 40 Hz 报文中请求的放电额度。
        cpm->max_power = ref + fminf(assist, fmaxf(0.0f, -(float)cap->sent_w));
        cpm->power_upper_limit = ref + PM_CAP_MAX_POWER_OUT;
    }
    else
    {
        /* 还有余量: 把余量拿去充电。上限 = ref − 充电功率 —— 电容吃掉的必须从电机额度里扣,
         * 否则电机的 45W 和电容的 30W 会叠加成 75W, 裁判那边照样超功率。
         * (原写法 max_power = demand + room 有两个问题:
         *   1) 电机 + 电容 = demand + 2·room, 稳态就超 ref;
         *   2) 电容快满时 room→0 让 max_power 跟着 demand 走, 再乘 0.98 补偿系数,
         *      相当于把电机功率每周期往下压 2%, 表现为"电容一满车就没劲"。)
         * 因为 room 已经被 (ref − demand − 留白) 限制过, ref − room ≥ demand + 留白,
         * 所以不会反过来压住电机已经在用的功率; 下面还有一道 floor 兜底。 */
        float room = ref - demand - PM_CAP_CHG_HEADROOM;

        if (room < 0.0f)
            room = 0.0f;
        if (room > cap->p_chg_allow)
            room = cap->p_chg_allow;
        if (room > PM_CAP_CHG_MAX)
            room = PM_CAP_CHG_MAX;

        cmd = room;
        cpm->max_power = ref - room;
        if (cpm->max_power < demand)
            cpm->max_power = demand;
        cpm->power_upper_limit = ref;
    }

    /* 死区: 别让 CAN 上长期挂着 ±0.3W 的指令, 超电板会在 CHARG/DISCHARGE 之间反复切 */
    if (cmd > -PM_CAP_CMD_DEADBAND && cmd < PM_CAP_CMD_DEADBAND)
        cmd = 0.0f;

    // 上一帧仍在充电时继续为充电留出预算，直到新的 CAN 指令提交。
    if (cap->sent_w > 0)
        cpm->max_power = fminf(cpm->max_power, fmaxf(0.0f, ref - cap->sent_w));
    cap->cmd_w = cmd;

    cpm->base_max_power = cpm->max_power;
    cpm->full_max_power = cpm->max_power;
}

void ChassisPowerManagerSetCapFeedback(ChassisPowerManager_s *cpm, float level, float volt,
                                       uint8_t state, uint8_t fault, uint8_t online)
{
    if (cpm == NULL)
        return;

    cpm->cap.level = level;
    cpm->cap.volt = volt;
    cpm->cap.state = state;
    cpm->cap.fault = fault;
    cpm->cap.online = online;

    /* 超电板自己报了故障(母线过压/欠压、电容过流…): 它已经把四开关封锁,
     * 这时候还按"电容能补功率"去抬上限就是纯超发, 所以只标记在线、不接管 */
    if (!online || fault != 0U || state == 4U)
    {
        cpm->cap.cmd_w = 0.0f;
        cpm->cap.sent_w = 0;
    }
}

float ChassisPowerManagerGetCapCmd(ChassisPowerManager_s *cpm)
{
    if (cpm == NULL)
        return 0.0f;

    return cpm->cap.cmd_w;
}

void ChassisPowerManagerSetCapEnable(ChassisPowerManager_s *cpm, uint8_t enable)
{
    if (cpm == NULL)
        return;

    cpm->cap.enable = enable ? 1U : 0U;
    if (!cpm->cap.enable)
        cpm->cap.cmd_w = 0.0f;
}

/**
 * @brief 能量环(用裁判系统缓冲能量闭环, 动态给出本周期功率上限)
 *
 * 控制律由 PM_ENERGY_MODE 选择:
 *   OFF      两路直接用 referee_max_power, 绝不干预
 *   GUARD    低位兜底(单路, √E 域): e = √reserve - √E_fb; out = clamp(Kp·e,0,MAX_OUT)
 *            P_max = max(referee - out, PM_ENERGY_MIN_POWER)
 *   BUDGET   额度使用(默认): bonus = clamp((E_fb - reserve)/horizon, 0, BUDGET_MAX)
 *            P_max = referee_max_power + bonus   (允许主动超功率消耗额度)
 *   RECHARGE 可回充赛制(RM2024)双 PD: base 50J / full 60J (本季不适用)
 *
 * 最终生效上限 = clamp(user_configured, full_max_power, base_max_power)
 * - 裁判断连/无反馈: 上限 = referee_max_power * PM_REFEREE_BOTH_GG_COE, 熄灭能量环
 */
static void EnergyLoopUpdate(ChassisPowerManager_s *cpm)
{
    /* 无有效能量反馈: 保守降额, 熄灭能量环 */
    if (!cpm->referee_online)
    {
        cpm->energy_base.err = 0.0f;
        cpm->energy_base.last_err = 0.0f;
        cpm->energy_base.output = 0.0f;
        cpm->energy_full.err = 0.0f;
        cpm->energy_full.last_err = 0.0f;
        cpm->energy_full.output = 0.0f;
        cpm->base_max_power = fminf(CHASSIS_POWER_LIMIT_DEFAULT,
                                     cpm->referee_max_power * PM_REFEREE_BOTH_GG_COE);
        cpm->full_max_power = cpm->base_max_power;
    }
#if PM_ENERGY_MODE == PM_ENERGY_MODE_OFF
    else
    {
        /* 关闭: 两路直接用裁判上限 */
        cpm->base_max_power = cpm->referee_max_power;
        cpm->full_max_power = cpm->referee_max_power;
    }
#elif PM_ENERGY_MODE == PM_ENERGY_MODE_GUARD
    else
    {
        /* 低位兜底: 只在缓冲能量快见底时降额, 之上完全不干预 */
        float sqrt_fb = sqrtf(fmaxf(cpm->power_buff, 0.0f));
        float out;

        cpm->energy_base.err = sqrtf(cpm->energy_base.set_point) - sqrt_fb;
        out = cpm->energy_base.kp * cpm->energy_base.err;
        if (cpm->energy_base.kd != 0.0f)
            out += cpm->energy_base.kd * (cpm->energy_base.err - cpm->energy_base.last_err) / PM_ENERGY_DT;
        cpm->energy_base.last_err = cpm->energy_base.err;
        if (out < 0.0f)
            out = 0.0f; /* 能量高于 reserve: 不干预 */
        else if (out > PM_ENERGY_MAX_OUT)
            out = PM_ENERGY_MAX_OUT;
        cpm->energy_base.output = out;

        /* full 路在 GUARD 模式下不使用, 两路取同一上限 */
        cpm->energy_full.err = 0.0f;
        cpm->energy_full.last_err = 0.0f;
        cpm->energy_full.output = 0.0f;

        cpm->base_max_power = cpm->referee_max_power - out;
        if (cpm->base_max_power < PM_ENERGY_MIN_POWER)
            cpm->base_max_power = PM_ENERGY_MIN_POWER;
        cpm->full_max_power = cpm->base_max_power;
    }
#elif PM_ENERGY_MODE == PM_ENERGY_MODE_BUDGET
    else
    {
        /* 额度模式(本季): 缓冲能量高于 reserve 时按剩余额度抬高功率上限, 允许主动超功率。
         * 底盘只有在"想要更多功率"(预测功率超过原上限)时才会真的超限 → 额度自然只在
         * 需要爆发时被花掉; 额度越少超额越小, 降到 reserve 时自动收回到裁判上限。 */
        float bonus = 0.0f;

        cpm->energy_base.err = cpm->power_buff - PM_ENERGY_BUDGET_RESERVE;
        cpm->energy_base.last_err = cpm->energy_base.err;
        if (cpm->power_buff > PM_ENERGY_BUDGET_RESERVE)
            bonus = (cpm->power_buff - PM_ENERGY_BUDGET_RESERVE) / PM_ENERGY_BUDGET_HORIZON;
        if (bonus > PM_ENERGY_BUDGET_MAX)
            bonus = PM_ENERGY_BUDGET_MAX;
        if (bonus < 0.0f)
            bonus = 0.0f;
        cpm->energy_base.output = bonus; /* BUDGET 模式下语义为"超额额度(W)" */

        cpm->energy_full.err = 0.0f;
        cpm->energy_full.last_err = 0.0f;
        cpm->energy_full.output = 0.0f;

        cpm->base_max_power = cpm->referee_max_power + bonus;
        cpm->full_max_power = cpm->base_max_power;
    }
#else /* PM_ENERGY_MODE_RECHARGE */
    else
    {
        float min_configured = cpm->referee_max_power * PM_MIN_MAXPOWER_COEF;
        float sqrt_fb = sqrtf(fmaxf(cpm->power_buff, 0.0f));
        float out;

        /* --- base 路(E_set = 50J) --- */
        cpm->energy_base.err = sqrtf(cpm->energy_base.set_point) - sqrt_fb;
        out = cpm->energy_base.kp * cpm->energy_base.err;
        if (cpm->energy_base.kd != 0.0f)
            out += cpm->energy_base.kd * (cpm->energy_base.err - cpm->energy_base.last_err) / PM_ENERGY_DT;
        cpm->energy_base.last_err = cpm->energy_base.err;
        if (out < 0.0f)
            out = 0.0f; /* E 高于目标: 不额外加功率 */
        else if (out > PM_ENERGY_MAX_OUT)
            out = PM_ENERGY_MAX_OUT;
        cpm->energy_base.output = out;
        cpm->base_max_power = cpm->referee_max_power - out;
        if (cpm->base_max_power < min_configured)
            cpm->base_max_power = min_configured;

        /* --- full 路(E_set = 60J) --- */
        cpm->energy_full.err = sqrtf(cpm->energy_full.set_point) - sqrt_fb;
        out = cpm->energy_full.kp * cpm->energy_full.err;
        if (cpm->energy_full.kd != 0.0f)
            out += cpm->energy_full.kd * (cpm->energy_full.err - cpm->energy_full.last_err) / PM_ENERGY_DT;
        cpm->energy_full.last_err = cpm->energy_full.err;
        if (out < 0.0f)
            out = 0.0f;
        else if (out > PM_ENERGY_MAX_OUT)
            out = PM_ENERGY_MAX_OUT;
        cpm->energy_full.output = out;
        cpm->full_max_power = cpm->referee_max_power - out;
        if (cpm->full_max_power < min_configured)
            cpm->full_max_power = min_configured;
    }
#endif

    /* 生效上限 = clamp(user_configured, full_max_power, base_max_power) */
    {
        float p = cpm->user_max_power;
        if (p < cpm->full_max_power)
            p = cpm->full_max_power;
        if (p > cpm->base_max_power)
            p = cpm->base_max_power;
        cpm->max_power = p;
    }
}

void ChassisPowerManagerSetMeasuredPower(ChassisPowerManager_s *cpm, float power, uint8_t valid)
{
    if (cpm == NULL)
        return;

    cpm->measured_power = power;
    cpm->measured_valid = valid;

    /* 从"带序号门控"切回高频源(超级电容)或裁判系统的数值变化保护路径。
     * 否则 measured_seq_mode 一旦置 1 就永远不再清零 → 4.3 兼容路径永久关闭,
     * 功率计离线后 RLS 会静默停止更新。
     * 同时丢弃未闭合的窗口, 并把遗忘因子恢复为高频源用的 PM_RLS_LAMBDA。 */
    if (cpm->measured_seq_mode)
    {
        cpm->measured_seq_mode = 0;
        cpm->measured_window_reset = 0;
        cpm->measured_window_cnt = 0;
        cpm->measured_window_sum_omega = 0.0f;
        cpm->measured_window_sum_tau2 = 0.0f;
        cpm->measured_window_sum_eff_power = 0.0f;
        cpm->measured_window_sum_predict = 0.0f;
        cpm->rls.lambda = PM_RLS_LAMBDA;
    }
}

/**
 * @brief 低频实测源(功率计/裁判系统)入口: 带样本序号门控
 *
 * 只有 seq 与上一次不同(确实是新样本)才置位 measured_window_reset, 由 Calc() 在下一拍
 * 用"上一个采样间隔的平均 φ̄"做**一次** RLS 更新, 然后清标志。这样无论实测源是 10Hz
 * 还是 50Hz, RLS 的迭代频率都等于实测频率, 不会用陈旧实测值拟合新鲜的 φ。
 */
void ChassisPowerManagerSetMeasuredPowerWithSeq(ChassisPowerManager_s *cpm, float power,
                                                uint8_t valid, uint32_t seq)
{
    if (cpm == NULL)
        return;

    cpm->measured_power = power;
    cpm->measured_valid = valid;

    if (!cpm->measured_seq_mode || seq != cpm->rls_seq_ack)
    {
        cpm->measured_seq = seq;
        cpm->measured_window_reset = 1; /* Calc() 消费: 关闭上一个窗口, 开始新窗口 */

        /* 首次进入门控模式时切换到低频源专用的慢遗忘因子(每样本只更新一次,
         * 若仍用 0.9999 有效记忆会拉到十几秒)。此前该宏从未在代码中生效。 */
        if (!cpm->measured_seq_mode)
        {
            cpm->measured_seq_mode = 1; /* 关闭 4.3 的兼容路径 */
            cpm->rls.lambda = PM_RLS_LAMBDA_SLOW;
        }
    }
}

void ChassisPowerManagerSetRLSEnable(ChassisPowerManager_s *cpm, uint8_t enable)
{
    if (cpm == NULL)
        return;

    cpm->rls_enable = enable;
}

void ChassisPowerManagerUpdateMotor(ChassisPowerManager_s *cpm, uint8_t idx,
                                    float pid_output, float max_output,
                                    float set_speed_rpm, float cur_speed_rpm,
                                    float feedback_current, uint8_t connected)
{
    PowerMotorObj_s *obj;

    if (cpm == NULL || idx >= PM_MOTOR_CNT)
        return;

    obj = &cpm->motor[idx];
    obj->pid_output = pid_output;
    obj->max_output = max_output;
    obj->set_speed = set_speed_rpm;
    obj->cur_speed = cur_speed_rpm;
    obj->feedback_torque = feedback_current * cpm->model.torque_const;
    obj->connected = connected;

    /* 只在线时刷新"最后有效反馈": 掉线后的保持期内 Calc() 用它继续估算功率
     * (电调可能仍在执行最后一条指令, 不计入会低估总功率)。 */
    if (connected)
    {
        cpm->last_fb_torque[idx] = obj->feedback_torque;
        cpm->last_fb_omega[idx] = cur_speed_rpm * RPM_2_RAD_PER_SEC / REDUCTION_RATIO_WHEEL;
    }
}

/**
 * @brief 把电调反馈的转子转速(rpm)折算为输出轴角速度(rad/s)
 *
 * @note  模型的力矩 τ 由 torque_const 换算, 而 torque_const 是**输出轴**力矩常数
 *        (M3508+C620: 20A × 0.29 N·m/A ÷ 16384 = 3.54e-4 N·m/原始电流)。
 *        因此 P = τ·ω 必须使用输出轴角速度; 若误用转子角速度, 力矩项与 k1|ω| 项
 *        都会被放大约 REDUCTION_RATIO_WHEEL 倍 → 预测功率虚高 → 限幅把电流削没。
 *        k1 同样按输出轴角速度标定(与开源 RM2024 实现一致)。
 */
static inline float MotorOmegaRadPerSec(float rotor_rpm)
{
    return rotor_rpm * RPM_2_RAD_PER_SEC / REDUCTION_RATIO_WHEEL;
}

/**
 * @brief 单个电机在给定力矩下预测消耗的功率
 */
static inline float MotorCmdPower(const PowerModel_s *m, float torque, float omega)
{
    return torque * omega + m->k1 * fabsf(omega) + m->k2 * torque * torque +
           m->k3 / (float)PM_MOTOR_CNT;
}

/**
 * @brief 根据分配到的功率与当前转速, 解一元二次方程求允许输出的最大力矩
 *        k2·τ² + ω·τ + (k1|ω| + k3/n - P) = 0
 * @note  取符号与 PID 输出一致的根; 判别式小于 0(无实数解)时取抛物线顶点 -ω/(2k2) 作为近似解
 */
static inline float MotorMaxTorque(const PowerModel_s *m, float omega, float pid_output, float allocated_power)
{
    float k3_per_motor = m->k3 / (float)PM_MOTOR_CNT;
    float delta = omega * omega - 4.0f * m->k2 * (m->k1 * fabsf(omega) + k3_per_motor - allocated_power);
    float torque;

    if (m->k2 < 1e-9f)
        return 0.0f;

    if (delta > 0.0f)
    {
        float sqrt_delta = sqrtf(delta);
        torque = (pid_output > 0.0f) ? (-omega + sqrt_delta) / (2.0f * m->k2)
                                    : (-omega - sqrt_delta) / (2.0f * m->k2);
    }
    else
    {
        /* 无实数解(或重根): 当前转速下没有力矩能刚好输出指定功率, 取顶点作为近似最优 */
        torque = -omega / (2.0f * m->k2);
    }

    /* 保护: 当分配到的功率连 k1|ω| + k3/n 的损耗都覆盖不了时, 方程两根同号,
     * 解出的力矩会与 PID 输出**反号** —— 那相当于主动刹车/反转, 绝不能下发。
     * 此时正确的做法是输出 0: 不助力, 但也不拖后腿。 */
    if (pid_output == 0.0f || (torque > 0.0f) != (pid_output > 0.0f))
        return 0.0f;

    return torque;
}

/**
 * @brief 把功率模型与 RLS 状态恢复到出厂默认 k1/k2
 * @note  保留遗忘因子 lambda 与累计更新次数(供观测), 只重置参数与协方差矩阵。
 */
static void PowerModelResetDefault(ChassisPowerManager_s *cpm)
{
    cpm->model.k1 = PM_DEFAULT_K1;
    cpm->model.k2 = PM_DEFAULT_K2;

    cpm->rls.theta[0] = PM_DEFAULT_K1;
    cpm->rls.theta[1] = PM_DEFAULT_K2;

    memset(cpm->rls.p, 0, sizeof(cpm->rls.p));
    cpm->rls.p[0][0] = PM_RLS_DELTA;
    cpm->rls.p[1][1] = PM_RLS_DELTA;
}

void ChassisPowerManagerCalc(ChassisPowerManager_s *cpm)
{
    PowerModel_s *m;
    float sum_cmd_power = 0.0f;      /* 限幅前预测总功率 */
    float power_limit;               /* 带安全裕度的实际功率上限 */
    float allocatable_power;         /* 可分配的功率池(含负功电机让出的部分) */
    float sum_error = 0.0f;          /* Σ|目标转速 - 反馈转速| */
    float sum_power_required = 0.0f; /* 需要正功率的电机预测功率之和 */
    float effective_power = 0.0f;    /* Σ(τ_fb·ω), 实际输出功率 */
    float sample[2] = {0.0f, 0.0f};  /* RLS 样本: [Σ|ω|, Στ²] */
    uint8_t i;

    if (cpm == NULL)
        return;

    m = &cpm->model;

    /* ---- 无有效实测功率: 回退到最初的 k1、k2 ----
     * 没有可信真值时, 保留上一次 RLS 辨识结果可能已经漂移(尤其在数据源切换、
     * 掉线前的最后几个样本里), 用默认 k1/k2 更可预测; 实测恢复后 RLS 从默认值
     * 重新开始。只在参数确实被改动过时重置一次, 避免每拍 memset。 */
    if (!cpm->measured_valid &&
        (cpm->model.k1 != PM_DEFAULT_K1 || cpm->model.k2 != PM_DEFAULT_K2))
    {
        PowerModelResetDefault(cpm);

        /* 丢弃半个窗口, 避免恢复实测后把旧工况的 φ 配到新样本上 */
        cpm->measured_window_reset = 0;
        cpm->measured_window_cnt = 0;
        cpm->measured_window_sum_omega = 0.0f;
        cpm->measured_window_sum_tau2 = 0.0f;
        cpm->measured_window_sum_eff_power = 0.0f;
        cpm->measured_window_sum_predict = 0.0f;
    }

    /* ---- 0. 能量环: 先根据能量反馈算出本周期实际生效的功率上限 ---- */
    EnergyLoopUpdate(cpm);

    /* ---- 0.5 超级电容能量环: 电容在线且无故障时全权接管功率上限 ----
     * 需求用上一控制周期的预测总功率(cpm->sum_cmd_power): 本周期还没算出来,
     * 而 max_power 必须在本周期就用掉, 所以只能滞后一拍(1ms, 可忽略)。 */
    PowerCapUpdate(cpm, cpm->sum_cmd_power);

    /* 预留安全裕度, 降低超功率风险; 超限判定与功率分配都使用该限值 */
    power_limit = cpm->max_power * (1.0f - PM_POWER_COMPENSATION_ALPHA);
    allocatable_power = power_limit;

    /* ---- 1. 用模型预测各电机即将消耗的功率 ---- */
    for (i = 0; i < PM_MOTOR_CNT; ++i)
    {
        PowerMotorObj_s *obj = &cpm->motor[i];
        float omega = MotorOmegaRadPerSec(obj->cur_speed); /* 转子 rpm → 输出轴 rad/s */

        if (obj->connected)
        {
            float torque_cmd, cmd_power;
            cpm->motor_disconnect_cnt[i] = 0;

            torque_cmd = obj->pid_output * m->torque_const; /* 电流指令 → 输出轴力矩(N·m) */
            cmd_power = MotorCmdPower(m, torque_cmd, omega);
            obj->cmd_power = cmd_power;
            sum_cmd_power += cmd_power;

            if (cmd_power <= 0.0f)
            {
                /* 负功(制动/发电)不为限幅所限, 且把功率让给其它电机 */
                allocatable_power += -cmd_power;
            }
            else
            {
                /* 误差用输出轴角速度(rad/s)统计, 与参考实现的阈值 15/20 同量纲。
                 * set_speed/cur_speed 是转子 rpm, 直接相减会大 133.7 倍。 */
                sum_error += fabsf(MotorOmegaRadPerSec(obj->set_speed) - omega);
                sum_power_required += cmd_power;
            }
        }
        else
        {
            /* 掉线: 不参与本周期功率分配, 输出置零。
             * 但保持期内(1s)电调可能仍在执行最后一条指令, 因此仍按最后有效反馈
             * 估算其消耗功率并计入 sum_cmd_power(参考 RM2024 实现), 否则会低估
             * 总功率, 在掉线瞬间超限。注意它不计入 sum_power_required, 不参与分配。 */
            cpm->output[i] = 0.0f;

            if (cpm->motor_disconnect_cnt[i] < PM_MOTOR_DISCONNECT_HOLD)
                cpm->motor_disconnect_cnt[i]++;

            if (cpm->motor_disconnect_cnt[i] < PM_MOTOR_DISCONNECT_HOLD)
            {
                obj->cmd_power = MotorCmdPower(m, cpm->last_fb_torque[i], cpm->last_fb_omega[i]);
                sum_cmd_power += obj->cmd_power;

                /* 这部分功率无法通过限幅削减(该电机已经不参与分配), 必须从可分配池里
                 * 预先扣除, 否则其余电机会分走全部 power_limit, 实际总功率仍会超限。 */
                if (obj->cmd_power > 0.0f)
                    allocatable_power -= obj->cmd_power;
            }
            else
            {
                obj->cmd_power = 0.0f;
            }
        }

        /* 反馈量: 用于实测功率对比与 RLS 样本。
         * 掉线 PM_MOTOR_DISCONNECT_HOLD 周期(1kHz 下 1s)内仍按最后反馈计入, 保守
         * (参考开源实现: 刚掉线的电机仍视作在消耗功率)。
         * 统一用 last_fb_*: 在线拍由 UpdateMotor 刷新, 掉线后保持最后一次有效值。 */
        if (cpm->motor_disconnect_cnt[i] < PM_MOTOR_DISCONNECT_HOLD)
        {
            float fb_torque = cpm->last_fb_torque[i];
            float fb_omega = cpm->last_fb_omega[i];

            effective_power += fb_torque * fb_omega;
            sample[0] += fabsf(fb_omega);
            sample[1] += fb_torque * fb_torque;
        }
    }

    /* 固定消耗(掉线电机等)可能已经超过总预算, 此时可分配池置 0 */
    if (allocatable_power < 0.0f)
        allocatable_power = 0.0f;

    cpm->sum_cmd_power = sum_cmd_power;
    cpm->effective_power = effective_power;
    cpm->estimated_power = m->k1 * sample[0] + m->k2 * sample[1] + effective_power + m->k3;

    /* ---- 2. 预测未超限: 直接沿用 PID 输出 ---- */
    if (sum_cmd_power <= power_limit)
    {
        for (i = 0; i < PM_MOTOR_CNT; ++i)
            cpm->output[i] = (cpm->motor[i].connected != 0) ? cpm->motor[i].pid_output : 0.0f;
    }
    else
    {
        /* ---- 3. 超限: 分配功率 + 解算最大力矩 ---- */
        float conf; /* 误差置信度: 0 表示按功率等比分配, 1 表示完全按误差分配 */

        if (sum_error > PM_ERROR_CONF_UPPER)
            conf = 1.0f;
        else if (sum_error > PM_ERROR_CONF_LOWER)
            conf = (sum_error - PM_ERROR_CONF_LOWER) / (PM_ERROR_CONF_UPPER - PM_ERROR_CONF_LOWER);
        else
            conf = 0.0f;

        for (i = 0; i < PM_MOTOR_CNT; ++i)
        {
            PowerMotorObj_s *obj = &cpm->motor[i];
            float weight_error, weight_prop, weight, allocated_power;
            float omega, torque, out;

            if (obj->connected == 0)
            {
                cpm->output[i] = 0.0f;
                continue;
            }

            /* 负功/零功电机不受限幅影响 */
            if (obj->cmd_power <= 0.0f)
            {
                cpm->output[i] = obj->pid_output;
                continue;
            }

            omega = MotorOmegaRadPerSec(obj->cur_speed);

            /* 与 sum_error 同量纲: 输出轴角速度(rad/s) */
            weight_error = (sum_error > 1e-6f) ? (fabsf(MotorOmegaRadPerSec(obj->set_speed) - omega) / sum_error) : 0.0f;
            weight_prop = (sum_power_required > 1e-6f) ? (obj->cmd_power / sum_power_required) : 0.0f;
            weight = conf * weight_error + (1.0f - conf) * weight_prop;
            allocated_power = weight * allocatable_power;

            torque = MotorMaxTorque(m, omega, obj->pid_output, allocated_power);

            out = (m->torque_const > 1e-9f) ? (torque / m->torque_const) : 0.0f;
            if (out > obj->max_output)
                out = obj->max_output;
            else if (out < -obj->max_output)
                out = -obj->max_output;

            // 功率分配只能削减已有的电流需求，不能额外增加单轮电流。
            cpm->output[i] = copysignf(fminf(fabsf(out), fabsf(obj->pid_output)), obj->pid_output);
        }
    }

    /* ================= 4. 低频实测源的门控 + 窗口匹配 RLS =================
     *
     * 背景: 功率计/裁判系统(0x0202)是 10~50Hz 的低频源, 而本函数以 1kHz 被调用。
     * 若照原始实现"每拍都用当前 φ 和当前 P_meas 迭代一次", 同一个 P_meas 会被用来
     * 拟合上千个不同的 φ, 参数必然发散(这就是 PM_RLS_ENABLE 曾被迫置 0 的原因)。
     *
     * 现在的做法把时间严格对齐:
     *   1) 每个控制拍都把当前 φ=[Σ|ω|, Στ²]、Στ·ω、P̂ 累加进当前窗口;
     *   2) 收到新样本(measured_window_reset)时, 把"上一个完整窗口的平均值"记下来,
     *      并开始新的窗口;
     *   3) 用这个平均 φ̄ 与该样本做**一次** RLS 更新。
     * 于是每次更新都是"一个采样间隔内的平均工况 ↔ 该间隔内的平均实测功率", 量纲与
     * 时间窗都匹配。迭代频率 = 实测频率(10~50Hz), 因此遗忘因子要用 PM_RLS_LAMBDA_SLOW。
     */
    {
        /* 4.1 关闭上一个窗口: 得到与 P_meas 对齐的平均值 */
        if (cpm->measured_window_reset)
        {
            if (cpm->measured_window_cnt > 0)
            {
                float inv = 1.0f / (float)cpm->measured_window_cnt;

                cpm->measured_window_phi[0] = cpm->measured_window_sum_omega * inv;
                cpm->measured_window_phi[1] = cpm->measured_window_sum_tau2 * inv;
                cpm->measured_window_eff_power = cpm->measured_window_sum_eff_power * inv;
                cpm->measured_window_predict = cpm->measured_window_sum_predict * inv;
                cpm->measured_window_cycles = cpm->measured_window_cnt;

                /* 用这个新窗口对应的样本做一次更新 */
                if (cpm->rls_enable && cpm->measured_valid &&
                    fabsf(cpm->measured_power) > PM_RLS_POWER_DEADZONE &&
                    cpm->measured_window_phi[0] > PM_RLS_MIN_EXCITATION)
                {
                    float y = cpm->measured_power - cpm->measured_window_eff_power - m->k3;

                    PowerRLSUpdate(&cpm->rls, cpm->measured_window_phi, y);

                    /* 限幅, 防止参数收敛到非法值或发散 */
                    if (cpm->rls.theta[0] < PM_RLS_MIN_PARAM)
                        cpm->rls.theta[0] = PM_RLS_MIN_PARAM;
                    else if (cpm->rls.theta[0] > PM_RLS_MAX_K1)
                        cpm->rls.theta[0] = PM_RLS_MAX_K1;

                    if (cpm->rls.theta[1] < PM_RLS_MIN_PARAM)
                        cpm->rls.theta[1] = PM_RLS_MIN_PARAM;
                    else if (cpm->rls.theta[1] > PM_RLS_MAX_K2)
                        cpm->rls.theta[1] = PM_RLS_MAX_K2;

                    m->k1 = cpm->rls.theta[0];
                    m->k2 = cpm->rls.theta[1];
                }

            }

            /* 无论本次门控是否通过, 该样本都已被消费, 必须推进 ack。
             * 否则低功率/低激励时 ack 永远追不上 seq, 上层每次调用 WithSeq
             * 都会重置窗口(窗口退化成 ~5ms), 与实测采样间隔严重错位。 */
            cpm->rls_seq_ack = cpm->measured_seq;
            cpm->last_rls_power = cpm->measured_power;

            /* 开始新窗口 */
            cpm->measured_window_reset = 0;
            cpm->measured_window_cnt = 0;
            cpm->measured_window_sum_omega = 0.0f;
            cpm->measured_window_sum_tau2 = 0.0f;
            cpm->measured_window_sum_eff_power = 0.0f;
            cpm->measured_window_sum_predict = 0.0f;
        }

        /* 4.2 本拍继续累加当前窗口(用本拍真实的 φ、Στ·ω 与 P̂) */
        if (cpm->measured_valid)
        {
            cpm->measured_window_sum_omega += sample[0];
            cpm->measured_window_sum_tau2 += sample[1];
            cpm->measured_window_sum_eff_power += effective_power;
            cpm->measured_window_sum_predict += cpm->estimated_power;
            if (cpm->measured_window_cnt < 0xFFFFU)
                cpm->measured_window_cnt++;
        }
    }

    /* 4.3 兼容路径: 高频源(≥500Hz, 如超级电容 CAN)走不带门控的原逻辑 —— 但这只在
     *     "实测值每拍确实在变" 时才安全。裁判系统 0x0202 是 10Hz 报文, 在 1kHz 里会被
     *     读到上千次相同的数值, 若仍逐拍迭代就退化成原来那个导致参数发散的 bug。
     *     因此这里加一道"数值未变化则不更新"的保护:
     *       - 电容等高频源: 每拍数值几乎都不同, 行为与原来一致;
     *       - 裁判系统等低频源: 同一个值只迭代一次, 天然等价于新样本门控。
     *     只要调用过 WithSeq 接口(功率计), measured_seq_mode 就会置位, 本路径整体关闭,
     *     避免两条路径同时迭代导致参数被更新两次。 */
    if (cpm->rls_enable && cpm->measured_valid && !cpm->measured_seq_mode &&
        fabsf(cpm->measured_power) > PM_RLS_POWER_DEADZONE &&
        sample[0] > PM_RLS_MIN_EXCITATION &&
        fabsf(cpm->measured_power - cpm->last_rls_power) > 0.01f)
    {
        float y = cpm->measured_power - effective_power - m->k3; /* 去掉输出功率与静态损耗后的损耗项 */

        cpm->last_rls_power = cpm->measured_power;

        PowerRLSUpdate(&cpm->rls, sample, y);

        if (cpm->rls.theta[0] < PM_RLS_MIN_PARAM)
            cpm->rls.theta[0] = PM_RLS_MIN_PARAM;
        else if (cpm->rls.theta[0] > PM_RLS_MAX_K1)
            cpm->rls.theta[0] = PM_RLS_MAX_K1;

        if (cpm->rls.theta[1] < PM_RLS_MIN_PARAM)
            cpm->rls.theta[1] = PM_RLS_MIN_PARAM;
        else if (cpm->rls.theta[1] > PM_RLS_MAX_K2)
            cpm->rls.theta[1] = PM_RLS_MAX_K2;

        m->k1 = cpm->rls.theta[0];
        m->k2 = cpm->rls.theta[1];
    }
}
