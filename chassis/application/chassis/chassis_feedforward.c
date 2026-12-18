/**
 * @file chassis_feedforward.c
 * @brief 底盘物理效应前馈:第一阶段(惯性)
 *
 * 本文件包含两部分:
 *   一、二阶设定值规划器(重写版) —— 替换开源 SecondOrder_Set_Follow_Cal
 *   二、底盘层封装             —— 把规划加速度变成力矩前馈
 */

#include "chassis_feedforward.h"
#include "robot_def.h"

#include "stdint.h"
#include "bsp_dwt.h"
#include <math.h>

/* ==================================================================
 *  一、二阶设定值规划器(重写版)
 *
 *  与原版相比:
 *   1. 方向由 Δs = ps - p 的符号【显式】决定,不再用"公式是否可解"猜方向;
 *   2. 统一归一化到"正向"求解,再乘回方向 —— 取消原版的"镜像 + 回滚";
 *   3. ★★ 2026-10-13: "四阶段状态机"已【删除】, 改为【钳位后的比例律】。
 *      原因见 SecondOrder_Set_Follow_Cal() 里的长篇说明(简言之:
 *      移动目标法让轨迹时长恒等于一个控制周期, 于是判据永远卡在临界点上,
 *      而可选值全是满幅 → 相邻两拍选到不同的段就产生一次满幅反号跳变);
 *   4. ★★ 2026-10-13: Finish() 里加了"不允许本拍越过目标速度"的区间夹子。
 *      原来那句 `v_old != 0.0f` 的守卫恰好在规划速度刚好到 0 时失效,
 *      导致加加速度限幅的残量把速度推过零点反向(实测 -0.39 rad/s ≈ -72rpm),
 *      随后前馈要 40ms 才翻回来 → 就是"刹完车又顿一下";
 *   5. 加速、减速限幅直接用【归一化速度】算(amax·(1∓v/vmax)),
 *      修正原版"用 a_p 当减速度"导致高速制动被削弱、以及换向(dir=-1)
 *      时加减速限幅互换的问题;
 *   6. 无 sqrt(负数)、无除零(含 v→vmax 时限幅→0 的边界)。
 * ================================================================== */

typedef struct
{
    float amax; // 最大加速度
    float vmax; // 最大速度
    float jerk; // ★加加速度上限 (2026-10-10 从宏改为【实例成员】,
                //   这样"轮子规划器"和"自转规划器"可以各用各的参数)
    float dt;   // 控制周期

    float p; // 当前规划位置 (输出)
    float v; // 当前规划速度 (输出)
    float a; // 当前规划加速度 (输出)

    float k1, k2; // 保留:与原版字段兼容(未使用)

} SecondOrder_Set_Follow_t;

/**
 * @brief 初始化规划器
 */
static char SecondOrder_Set_Follow_init(SecondOrder_Set_Follow_t *obj,
                                        float vmax, float amax, float dt, float jerk)
{
    if (vmax <= 0.0f || amax <= 0.0f || dt <= 0.0f)
        return -1;

    obj->amax = amax;
    obj->vmax = vmax;
    obj->jerk = jerk;
    obj->dt = dt;

    obj->p = 0.0f;
    obj->v = 0.0f;
    obj->a = 0.0f; // 原版漏了这一句,补上

    obj->k1 = amax / 24.0f;
    obj->k2 = 24.0f / vmax;

    return 0;
}

/**
 * @brief 统一收尾: 加加速度(jerk)限幅 + 更新 p / v / a
 *
 * ★ 为什么需要它 ★
 * 原规划器直接输出"理想加速度", 它在 加速↔减速 切换时是【阶跃】的:
 *     加速度阶跃 → 前馈力矩阶跃(实际瞬间跳变 5800 counts) → 齿轮猛受力 → "咯噣"
 *
 * 之前我们试过"在输出端加一阶低通"来磨圆它, 但那样会让
 *   前馈 与 规划轨迹 脱节 (前馈不再等于"这条轨迹所需的力矩"),
 *   且低通留下 50~100ms 的"尾巴" —— 车已经停了, 前馈还在刹车 → 车体抖动。
 *
 * ✅ 正确做法: 让【规划轨迹本身】平滑 —— 限制加速度的变化率(jerk)。
 *    关键: 用限幅后的加速度【重新积分】出速度, 保证 v 与 a 数学自洽,
 *          于是 前馈 = 惯量×a 永远忠实于轨迹 —— 既不脱节, 也没尾巴 ✓
 *
 * @param a_ideal_world 规划器"理想"想给的本周期加速度(世界坐标)
 * @param v_target_world 本周期【目标速度】(世界坐标)
 *        ★ 2026-10-13 新增。用于"不允许本拍越过目标速度"的区间夹子。 */
static void SecondOrder_Set_Follow_Finish(SecondOrder_Set_Follow_t *obj,
                                          float a_ideal_world,
                                          float v_target_world)
{
    const float dt = obj->dt;
    const float v_old = obj->v;

    /* ---- ① 加加速度限幅: 把加速度的"台阶"变成"斜坡" ----
     * 用 obj->jerk(实例成员) 而非全局宏 —— 轮子/自转规划器各配各的。
     * 加力与撤力【同等】限幅。
     * (2026-10-14 试过"撤力快 4 倍"的不对称版: 台阶变少但变大, 上车手感
     *  更差, 已回退 —— 不要再走这条路) */
    if (obj->jerk > 0.0f)
    {
        const float da_max = obj->jerk * dt; // 本周期允许的最大变化量
        if (a_ideal_world > obj->a + da_max)
            a_ideal_world = obj->a + da_max;
        else if (a_ideal_world < obj->a - da_max)
            a_ideal_world = obj->a - da_max;
    }

    /* ---- ② 速度由【限幅后】的加速度积分得到(保证 v 与 a 自洽) ---- */
    float v_new = v_old + a_ideal_world * dt;

    /* ---- ③ ★★ 2026-10-13 重写: 不允许本拍【越过目标速度】 ★★
     *
     * 【旧写法】
     *     if (v_old != 0.0f && v_new * v_old < 0.0f) { v_new = 0; a = -v_old/dt; }
     *   —— 唯一目的是"不让速度反号冲过头"。但那个 `v_old != 0.0f` 守卫,
     *   恰好在规划速度【刚好到达 0】的那一拍把保护关掉了 ——
     *   而那正是最需要它的一拍!
     *
     * 【后果 —— 实测可复现, 就是"剔完车又顿一下"】
     *   刹停过程(无杆回中)逐拍:
     *       t     规划v       a      前馈扭矩
     *    0.680   0.0000   -23.18   -3361   <- 速度到 0, 守卫失效
     *    0.685  -0.1009   -20.18   -2926   <- 冲过零点, 变反向了!
     *    0.715  -0.3912    -2.18    -316   <- 反向峰值 -0.39 rad/s = -71.7rpm
     *    0.720  -0.3871    +0.82    +119   <- 前馈才回正
     *    0.750  -0.0475    +0.82   +2729   <- 又出了一坨正向力矩 → 车往前窜
     *   原因: 加加速度限幅留下的【残留刹车加速度】继续作用在速度为 0 的
     *   规划器上, 把它推过零点。而前馈增益只有 600 rad/s^3,
     *   从 -30 翻到 +30 要 100ms → 这三连击就是手感上的"一顿"。
     *
     * 【新写法】
     *   规划器每拍只能【从 v_old 单调地走向 v_target】, 不允许越过。
     *   等价于把 v_new 夹在 [min(v_old,v_target), max(v_old,v_target)] 里。
     *   这个写法:
     *     ✔ 对 v_old == 0 也生效(旧写法的漏洞就在这)
     *     ✔ 换向时仍然正常(目标在反方向 → 区间就盖住零点, 允许穿零)
     *     ✔ 彻底取代了原来那个零穿越保护
     *   实测: 反向峰值 -0.3912 -> ±0.0000 rad/s; 停稳后前馈拖尾 55ms -> 0.
     *
     * ⚠️ 2026-10-15 修正: 下面【同时把加速度归位】(见 ③.5)。
     *   旧版只夹速度不动加速度, 于是 d(v)/dt ≠ a, 前馈看到的契约断裂了。 */
    const float lo = (v_old < v_target_world) ? v_old : v_target_world;
    const float hi = (v_old < v_target_world) ? v_target_world : v_old;
    uint8_t clamp_hit = 0;
    if (v_new < lo)
    {
        v_new = lo;
        clamp_hit = 1;
    }
    else if (v_new > hi)
    {
        v_new = hi;
        clamp_hit = 1;
    }

    /* ---- ③.5 ★ 夹住时【加速度一并归位】(2026-10-15) ★
     * 前馈吃的是 d(v)/dt: 只夹 v 而 a 停在满幅 → 契约 v ≡ ∫a 断裂。
     * 夹住期间 d(v)/dt = 0 → 惯性前馈整拍消失(只剩摩擦项), 而 a 还要
     * |a|/JERK ≈ 50ms 才爬回 0 → 一拍内力矩阶跃 GAIN×AMAX = 4350 counts,
     * 实测 2.4 次/秒 —— 这就是"刹停顿一下"+"云台被震到没法射击"。
     * 夹子吃掉的本拍位移, 对应的"实际生效加速度"正是 (v_new-v_old)/dt, 于是:
     *   ① v ≡ ∫a 立即恢复 → 前馈看不到断裂
     *   ② 下一拍 v_new = v_old + a·dt 恰好落在边界上 → 夹子自动失效
     * 仿真: 冻结 9 拍(45ms) → 2 拍(10ms)。
     * ⚠️ 台阶【幅度】不变(它诞生于夹上那一拍); 要削它必须让 a 在【被夹之前】
     *    就离开满幅 —— 那是另一个改动。 */
    if (clamp_hit)
    {
        a_ideal_world = (v_new - v_old) / dt;
    }

    /* ---- ④ 位置积分: 用【夹后】的速度做梯形积分(与实际走过的速度一致) ----
     * (旧版用 v_old*dt + 0.5*a*dt^2 —— 夹速度后那个式子就不再自洽了) */
    obj->p += 0.5f * (v_old + v_new) * dt;

    obj->v = v_new;
    obj->a = a_ideal_world; // 记录本周期的实际加速度, 供下周期限幅使用
}

/**
 * @brief 二阶设定值规划计算(核心算法)
 *
 * @param obj 规划器实例
 * @param ps  目标位置
 * @param vs  目标末速度(通常为 0)
 *
 * 算法:先算"可行峰值速度" vp,据此分四种运动状态,再按所处阶段前进一个 dt
 */
static void SecondOrder_Set_Follow_Cal(SecondOrder_Set_Follow_t *obj, float ps, float vs)
{
    const float dt = obj->dt;

    /* ---------- 1. 方向:由剩余位移的符号显式决定 ---------- */
    const float delta = ps - obj->p;                      // 剩余位移(带符号)
    const float dir = (delta >= 0.0f) ? 1.0f : -1.0f;     // +1 前进 / -1 后退

    /* ---------- 2. 归一化到"正向" ---------- */
    const float v = obj->v * dir; // 规划速度(归一化)
    const float ve = vs * dir;    // 目标末速度(归一化)

    /* 加速/减速幅值,均取正数。
     * ★ 2026-11-21 修复: 原来用 AccUpdate 按【世界坐标 obj->v】算出的 a_p/a_n
     *   当作"朝目标加速/背离目标加速"的限幅, 但 a_cmd 是在【归一化坐标系】
     *   (dir 方向)里算的 —— 当 dir=-1(倒车/换向)时两个限幅正好互换:
     *   高速前进中急打反向, 刹车只用了 a_p(=amax·(1-v/vmax), 高速下很小),
     *   而不是 a_n(=amax·(1+v/vmax), 高速下很大) -> 刹力被削到只剩几分之一。
     *   现在直接改用【归一化速度 v】(目标方向上的速度)算限幅:
     *     朝目标加速上限   = amax·(1 - v/vmax)  (v 接近 vmax 收敛到 0, 防超调)
     *     背离目标加速上限 = amax·(1 + v/vmax)  (v 越背离目标, 刹车限越大)
     *   正反两个方向都正确, 不再依赖 a_p/a_n(AccUpdate 已删除)。 */
    float aa = obj->amax * (1.0f - v / obj->vmax);
    if (aa < 1e-6f)
        aa = 1e-6f;
    float ad = obj->amax * (1.0f + v / obj->vmax);
    if (ad < 1e-6f)
        ad = 1e-6f;


    /* 【★ 2026-10-13 删除】原来这里有一个 "v < 0 就全力刹停" 的提前返回。
     *   它会引入另一个临界点: 换向瞬间 v 跨过 0 时, 输出从"按比例"跳到
     *   "满幅刹车", 又是一个台阶。新的比例律本身已经能连续、正确地处理
     *   换向(误差 = 新方向目标 − 旧方向速度, 会被钳到满幅), 所以删掉。
     *   删掉后换向过程: 满幅出力 -> 穿过 0 -> 继续加速, 连续无跳变。 */

    /* ---------- 3. 本周期加速度: 【钳位后的比例律】 ----------
     *
     * ★★ 2026-10-13 重写: 旧的"四阶段状态机"已删除, 原因如下 ★★
     *
     * 【旧版的 Bug —— 实测可复现】
     *   旧版按 vp 的大小分四种状态(三段/纯减速/纯加速/两段), 再按
     *   "dt 落在加速段/匀速段/减速段/已完成" 选一个加速度 ——
     *   而可选的值只有 +aa / 0 / -ad 三个, 【全是满幅】。
     *   Bug 出在两个因素叠加:
     *     ① 本工程用的是"移动目标法"(ps = p + ve·dt),
     *        于是剩余位移 ds ≡ ve·dt, 整条轨迹的时长 t1+tv+t2
     *        【恒等于一个控制周期】(实测一直是 4.97~5.01ms, 而周期是 5.00ms)
     *        → 状态机永远坐在判据的临界点上
     *     ② 可选值全是满幅, 不输出任何中间值
     *   ⇒ 只要轻微扰动让判据翻过去, 输出就从"按比例的一点点"变成"满幅",
     *     而且是往【反方向】满幅。
     *   实测(v 固定在 14 rad/s, 只把给定从 14.05 挪到 14.10 = 0.4%):
     *        ve      输出加速度      阶段       t1+t2
     *     14.050     +10.80       已完成      5.00 ms
     *     14.100     -34.67       减速段      5.01 ms   ← 悬崖!
     *   即【操作员只要稍微想要快一点, 规划器就满幅刹车】——
     *   符号是反的, 而且是 45 rad/s² 的台阶(力矩上 ≈ 6600 counts 的单周期跳变)。
     *   随后轮子被刹一下、误差反向、又跳回加速段 → 前馈在 ±5000 counts
     *   之间来回打满 —— 这就是"小幅度/中幅度都在抖"的来源。
     *   抖的不是测量噪声, 是规划器自己的状态机在临界点上左右横跳。
     *
     * 【为什么"分四段"本来就是多余的】
     *   位置规划器是为"跑一段固定距离"设计的(要算加速/匀速/减速段)。
     *   但底盘这里是"跟着摇杆一直走", 目标位置永远只在【一个周期之外】,
     *   状态机永远处在"马上就到位"的退化状态, 判据全在 5.00ms 上下翻。
     *
     * 【新写法的依据】
     *   这里只需要一个"速度剖面生成器": 加速度与速度误差成正比, 再钳位:
     *       a = clamp( (ve - v) / TAU,  -ad, +aa )
     *   · 误差大 -> 直接被钳到 ±aa/±ad, 与旧版"加速段/减速段"完全一致
     *     ★ 起步性能一分不减(实测 0->14 rad/s 阶跃: 旧 525ms / 新 535ms,
     *       而且旧版有 0.369 rad/s 的超调, 新版为 0)
     *   · 误差小 -> 连续的线性响应, 没有悬崖, 也不会符号反转
     *   · 增益必须【有限】: 旧版"已完成"那一支用的是 (ve-v)/dt,
     *     增益 = 1/dt = 200/s, 配上后面的加加速度限幅就是 8~10Hz 的极限环:
     *     实测 0.1 rad/s@8Hz 抖动 -> 规划加速度峰峰值 42 rad/s²
     *     (理想微分器只该给 10) ; 取 TAU=25ms 后降到 6.7, 降 6 倍
     *
     * ⚠️ 形参 ps 保留(方向 dir 仍由它决定), 但新算法不再需要位置目标。
     */
    float a_cmd = (ve - v) / CHASSIS_FF_PLAN_TAU;
    if (a_cmd > aa)
        a_cmd = aa;
    else if (a_cmd < -ad)
        a_cmd = -ad;

    /* ---------- 4. jerk 限幅 + 更新状态 ----------
     * 注意: 不能直接用 a_cmd 积分, 而是让 Finish() 用【限幅后】的加速度
     *       重新积分出 v 和 p —— 这是"前馈与轨迹保持一致"的关键。
     * ⚠️ 必须把【目标速度 vs】也传进去: Finish 里要拿它做
     *    "不允许本拍越过目标速度"的区间夹子(见 Finish 的说明)。 */
    (void)dt;
    SecondOrder_Set_Follow_Finish(obj, dir * a_cmd, vs);
}

/* ==================================================================
 *  二、底盘层:四轮惯性前馈
 * ================================================================== */

#define CHASSIS_FF_MOTOR_NUM (4)

/* 力矩前馈输出值(ChassisInit 里绑定到 current_feedforward_ptr) */
float chassis_ff_lf, chassis_ff_rf, chassis_ff_lb, chassis_ff_rb;


/* 四个轮子各一个规划器 */
static SecondOrder_Set_Follow_t planner[CHASSIS_FF_MOTOR_NUM];

/* 快速平滑饱和函数: 值域 (-1,1), 过零斜率 1
 * 用途: 库仑摩擦的 tanh(ω/ωs)。
 *
 * ⚠️ 标定与运行时必须用【同一个】函数, 保证"标定的是什么, 用的就是什么"
 *
 * --- 2026-10-08 更换实现 ---
 * 【旧】x / (1 + |x|)   —— 代数分式, 便宜(1 除) 但【饱和太慢】:
 *        x=1 → 0.500,  x=2 → 0.667,  x=3 → 0.750,  x=9 → 0.900
 *        要 9 倍才到 90% → 若 ωs 照"1~3"取值, 工作速度下补偿永远补不满 ✗
 *
 * 【新】Padé 有理近似  x(27+x²)/(27+9x²)
 *        x=0.5 → 0.466   (真 tanh 0.462)
 *        x=1   → 0.778   (真 tanh 0.762)
 *        x=2   → 0.984   (真 tanh 0.964)
 *        x=3   → 1.000   (真 tanh 0.995)   误差全程 < 2.6%
 *      ★ 且在 x=±3 处【导数正好为 0】, 所以外面直接钳位到 ±1 是一阶连续的
 *        —— 切换点没有折角, 不会在力矩上"拐一下" ✓
 *      ★ 成本: 4 乘 + 2 加 + 1 除(硬件 VDIV.F32 ~14 周期) ≈ 20 周期,
 *        比 sqrtf 版本(~30 周期)还快, 比 tanhf()(~100+)快得多
 *      ★ 饱和快: ω = 2ωs 就给到 98.4% (旧分式只有 66.7%)
 *
 * 选 ωs 的参考(新函数):
 *        |x| = 1ωs → 77.8%      |x| = 2ωs → 98.4%      |x| = 3ωs → 100%
 *        → 想让 3 rad/s 就基本给满, 取 ωs ≈ 1.0 即可 */
static inline float ff_fast_tanh(float x)
{
    if (x >= 3.0f)
        return 1.0f;
    if (x <= -3.0f)
        return -1.0f;

    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

void ChassisFeedforwardInit(void)
{
    for (uint8_t i = 0; i < CHASSIS_FF_MOTOR_NUM; i++)
        SecondOrder_Set_Follow_init(&planner[i], CHASSIS_FF_VMAX, CHASSIS_FF_AMAX,
                                    0.005f, CHASSIS_FF_JERK);
}

void ChassisFeedforward(float vt[CHASSIS_FF_MOTOR_NUM],
                        const float v_meas[CHASSIS_FF_MOTOR_NUM])
{
    float *ff_out[CHASSIS_FF_MOTOR_NUM] = {
        &chassis_ff_lf, &chassis_ff_rf, &chassis_ff_lb, &chassis_ff_rb,
    };

    /* 用 DWT 获取真实控制周期(秒)
     * 注:本工具链下 uint32_t 等价于 unsigned long(不是 unsigned int),
     *     这里直接用 unsigned long,才能和 DWT_GetDeltaT 的形参类型一致(否则报警告) */
    static unsigned long ff_dwt_cnt;
    float dt = DWT_GetDeltaT(&ff_dwt_cnt);
    if (dt <= 0.0f || dt > 0.05f) // 异常保护(首次调用 / 任务被抢占)
        dt = 0.005f;

    /* 惯性前馈用的"参考加速度" = 【规划速度】的差分
     *
     * ⚠️⚠️ 历史教训(两轮):
     *   ① 不能用 planner[i].a —— 那是"规划器的控制加速度", 不是 v 的导数,
     *      平滑加减速时恒为 0, 前馈会退化成脉冲 ✗
     *   ② 也不能用 d(vt_ref)/dt(原始期望) —— 当 USE_PLANNED_REF=1 时,
     *      速度给定是 planner.v(被 AMAX 平滑); 而操作员"推杆到位后保持不动"
     *      时 d(vt_ref)/dt = 0 → **整个平滑爬升段前馈都是 0** ✗
     *      同时摇杆微动又让 d(vt_ref)/dt 变成冲激 → 前馈 ±2900 饱和尖峰 ✗
     *      (2026-10-06 实测: 爬升样本中 77% 前馈为 0, 非零样本中 92.8% 是饱和尖峰)
     *
     * ✅ 正确做法: 前馈必须与速度给定"同源" —— 给定是 planner.v,
     *    前馈就用 d(planner.v)/dt。这样推杆后 planner.v 以 AMAX 稳定爬升,
     *    前馈 = GAIN × AMAX 恒定输出, 恰好补偿这段惯性 ✓ */
    static float v_prev[CHASSIS_FF_MOTOR_NUM] = {0.0f};

    /* 前馈低通: 把"摇杆微抖 -> 前馈满幅方波"摊平(积分守恒, 总冲量不变)
     * TAU=0 时不滤波(alpha=1, 直通) */
    static float a_filt[CHASSIS_FF_MOTOR_NUM] = {0.0f};
    const float lpf_alpha = (CHASSIS_FF_FF_TAU > 0.0f)
                                ? (dt / (CHASSIS_FF_FF_TAU + dt))
                                : 1.0f;

    /* 实测轮速一阶低通: 测速有 ±1.5 rad/s 尖刺, 直接当"刹车预算"会让限幅跟着抖 */
    static float v_meas_filt[CHASSIS_FF_MOTOR_NUM] = {0.0f};
    const float meas_alpha = dt / (CHASSIS_FF_V_MEAS_TAU + dt);

    for (uint8_t i = 0; i < CHASSIS_FF_MOTOR_NUM; i++)
    {
        /* 期望速度死区: 摇杆回中后仍有几十 mrad/s 的残余/噪声,
         * 规划器会去"追"它, 并在其符号翻转时反复进入"全力刹停"分支
         * → 前馈在 ±2900 之间振荡 → 车停住后还被"推一下"。
         * 归零后规划器就稳定收敛到 0, 不再振荡。 */
        float vt_ref = vt[i]; // 先存起来: 下面 vt[i] 会被改写
        if (vt_ref > -CHASSIS_FF_V_DEADZONE && vt_ref < CHASSIS_FF_V_DEADZONE)
            vt_ref = 0.0f;

        /* 实测轮速(低通后), 供"刹车软着陆"限幅使用 */
        v_meas_filt[i] += meas_alpha * (v_meas[i] - v_meas_filt[i]);

        planner[i].dt = dt;

        /* 规划器仍然跑(它提供平滑的速度给定 planner.v) */
        const float ps = planner[i].p + vt_ref * dt;
        const float vs = vt_ref;
        SecondOrder_Set_Follow_Cal(&planner[i], ps, vs);

        /* 参考加速度 = 规划速度的差分(与速度给定同源)
         * 先限幅再加低通: 方向急翻转时规划器可能一步跳变(实测有 -252),
         * 先削掉冲激再平滑, 避免冲激能量被摊到后续周期形成饱和"尾巴" */
        float a_raw = (planner[i].v - v_prev[i]) / dt;
        v_prev[i] = planner[i].v;
        if (a_raw > CHASSIS_FF_AMAX)
            a_raw = CHASSIS_FF_AMAX;
        else if (a_raw < -CHASSIS_FF_AMAX)
            a_raw = -CHASSIS_FF_AMAX;

        /* 一阶低通(滤波后自然仍在 ±AMAX 内) */
        a_filt[i] += lpf_alpha * (a_raw - a_filt[i]);
        float a_ref = a_filt[i]; // ⚠️非 const: 下面会被"刹车软着陆"限幅改写

        const float v_plan = planner[i].v; // 期望速度(平滑、无噪声)

        /* ---------- 刹车"软着陆"限幅 (2026-10-07) ----------
         * 详见 chassis_feedforward.h 里 CHASSIS_FF_T_SOFT 的说明。
         * 只在【参考处于减速段】时生效(v_plan 与 a_ref 反向),
         * 加速段完全不动 —— 保证"起步有劲"不受影响。 */
        if (v_plan * a_ref < 0.0f)
        {
            float v_bud = fabsf(v_plan);
            const float vm_abs = fabsf(v_meas_filt[i]);
            if (vm_abs < v_bud) // 取【较小】者: 参考和实测
                v_bud = vm_abs; // 谁先到 0, 就以谁为准

            const float a_bud = v_bud / CHASSIS_FF_T_SOFT;
            if (a_ref > a_bud)
                a_ref = a_bud;
            else if (a_ref < -a_bud)
                a_ref = -a_bud;
        }

        /* ============ 物理效应前馈: 逐项【线性叠加】 ============
         * 物理依据(牛顿第二定律, 各项是独立的力矩):
         *   τ_需要 = J·a_ref(惯性) + τc·sgn(ω)(库仑) + b·ω(粘滞)
         * ⚠️ 各项都在【每周期】计算, 不需要时会自然归零, 不做"条件调用"
         *    (条件切换会在边界产生跳变/抖振) */
        float tau_ff = 0.0f;

#if CHASSIS_FF_EN_INERTIA
        tau_ff += CHASSIS_FF_GAIN * a_ref; // 模块1: 惯性
#endif
#if CHASSIS_FF_EN_COULOMB
        /* 库仑项的速度来源: 见 CHASSIS_FF_COULOMB_SRC 的说明
         *   1 = 实测轮速(物理正确, τ_friction 只取决于 ω_actual)
         *   0 = 规划速度(无噪声, 但换档/刹车时会"抢跑") */
#if CHASSIS_FF_COULOMB_SRC
        const float v_fric = v_meas_filt[i];
#else
        const float v_fric = v_plan;
#endif
        tau_ff += CHASSIS_FF_COULOMB * ff_fast_tanh(v_fric / CHASSIS_FF_COULOMB_W); // 模块2: 库仑
#endif
#if CHASSIS_FF_EN_VISC
        tau_ff += CHASSIS_FF_VISC * v_plan; // 模块3: 粘滞
#endif

        /* 总输出限幅: 各模块相加后可能超出电流环上限, 必须 clamp */
        if (tau_ff > CHASSIS_FF_TAU_MAX)
            tau_ff = CHASSIS_FF_TAU_MAX;
        else if (tau_ff < -CHASSIS_FF_TAU_MAX)
            tau_ff = -CHASSIS_FF_TAU_MAX;

        *ff_out[i] = tau_ff;

        /* 回写规划速度(是否用作速度给定由宏决定) */
        vt[i] = planner[i].v;
    }

}

/* ==================================================================
 *  三、层级 3: 整车自转(小陀螺)的规划器  (2026-10-10 加入)
 * ==================================================================
 * 完全复用上面那个二阶规划器 —— 同一个算法, 只是换了单位:
 *     轮子规划器 : 轮速  (rad/s)  → AMAX=30 rad/s^2,  JERK=600 rad/s^3
 *     自转规划器 : 整车角速度(deg/s) → AMAX=400 deg/s^2, JERK=2000 deg/s^3
 *
 * 为什么需要它(而不是用轮子规划器代替):
 *   轮子规划器限制的是"轮子的加速度", 而"自旋"和"平移"对轮子加速度的
 *   贡献比例不同 → 用同一个 AMAX 会把"转"和"走"绑死, 调一个必动另一个。
 *   单独搞一个 → "转的柔和度"可以独立调 ✓
 *
 * 单位约定(重要): 全程用 deg / deg/s / deg/s^2 / deg/s^3,
 *   因为 chassis_cmd_recv.wz 本身就是 deg/s。规划完直接拿去用, 无须换算。
 * ================================================================== */
static SecondOrder_Set_Follow_t spin_planner;

void ChassisSpinPlanInit(void)
{
    SecondOrder_Set_Follow_init(&spin_planner,
                                CHASSIS_SPIN_VMAX,
                                CHASSIS_SPIN_AMAX,
                                0.005f, /* dt 会在每次调用时用 DWT 实测值覆盖 */
                                CHASSIS_SPIN_JERK);
}

float ChassisSpinPlan(float wz_target_deg_s)
{
    /* 与 ChassisTask 实际周期保持一致(它跑在 200Hz, 约 5ms) */
    static unsigned long spin_dwt_cnt;
    float dt = DWT_GetDeltaT(&spin_dwt_cnt);
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    spin_planner.dt = dt;

    /* 与轮子规划器完全相同的"移动目标法":
     *   把"期望保持 wz_target"表达成一个位置目标 ps, 末速度也设成 wz_target,
     *   于是规划器输出的 v 就是"平滑后的角速度" ✓ */
    const float ps = spin_planner.p + wz_target_deg_s * dt;
    SecondOrder_Set_Follow_Cal(&spin_planner, ps, wz_target_deg_s);

    return spin_planner.v; /* 规划后的角速度(deg/s) */
}

float ChassisSpinAcc(void)
{
    return spin_planner.a; /* 规划后的角加速度(deg/s^2) */
}

/* ==================================================================
 *  四、层级 4: 力解算 + 力分配 (整车动力学前馈)  (2026-11-19 加入)
 * ==================================================================
 * 与"层级1/2 的每轮独立前馈"不同, 这里把底盘当成【一个刚体】:
 *   期望加速度 (ax, ay, alpha_z)
 *     → 期望合力/合力矩   Fx = m·ax, Fy = m·ay, Mz = J·alpha_z
 *     → 力雅可比转置分配到四轮   f = J^T·F 的【最小范数解】
 *
 * 关键: 必须和 OmniCalculate()(chassis.c) 的运动学互为【转置】,
 *       这是"功率守恒"决定的, 符号约定不能另起炉灶:
 *
 *   OmniCalculate:  u = J · V
 *     J = [ −√2/2  −√2/2  r_w ]   (行: lf, rf, lb, rb)
 *         [ −√2/2  +√2/2  r_w ]
 *         [ +√2/2  −√2/2  r_w ]
 *         [ +√2/2  +√2/2  r_w ]
 *   J^T J = diag(2, 2, 4·r_w²)  →  最小范数解  f = J·diag(½, ½, 1/(4r_w²))·F
 *
 *   每轮驱动力(N):
 *     f_lf = −√2/4·Fx − √2/4·Fy + Mz/(4·r_w)
 *     f_rf = −√2/4·Fx + √2/4·Fy + Mz/(4·r_w)
 *     f_lb = +√2/4·Fx − √2/4·Fy + Mz/(4·r_w)
 *     f_rb = +√2/4·Fx + √2/4·Fy + Mz/(4·r_w)
 *   轮力矩(N·m) = f × R_wheel
 * ================================================================== */
/* M3508 轮力矩(N·m) → 电流指令(counts) 换算系数
 * 推导:
 *   电流指令量程 ±16384 counts ↔ ±20 A   →  1 count = 20/16384 A
 *   电机转矩系数 Kt = 0.3 N·m/A(转子), 减速比 REDUCTION_RATIO_WHEEL = 14
 *   ⇒ 1 count 对应轮端力矩 = (20/16384) × 0.3 × 14 ≈ 0.005127 N·m
 *   ⇒ 1 N·m 轮端力矩 = 1 / 0.005127 ≈ 195 counts
 * 与 power_control.c 的 TORQUE_COEF(0.0003662109375) 同口径。 */
#define CHASSIS_FF_NM2COUNTS (1.0f / ((20.0f / 16384.0f) * 0.3f * REDUCTION_RATIO_WHEEL))

void ChassisForceResolve(float ax, float ay, float alpha_z, float wheel_current_ff[4])
{
    /* 几何参数: mm → m */
    const float R       = RADIUS_WHEEL / 1000.0f;         // 轮半径 0.06 m
    const float r_w     = WHEEL_DIST_TO_CENTER / 1000.0f; // 中心到轮 0.18 m
    const float root2_4 = sqrt(2.0f) / 4.0f;              // √2/4 ≈ 0.3536

    /* 1) 期望合力/合力矩 (N / N·m) */
    const float Fx = CHASSIS_MASS * ax;
    const float Fy = CHASSIS_MASS * ay;
    const float Mz = CHASSIS_ROT_INERTIA * alpha_z;

    /* 2) 力雅可比转置分配 → 每轮驱动力(N)
     *    顺序 {lf, rf, lb, rb}, 与 OmniCalculate 的 vt_* 一致 */
    float f[4];
    f[0] = -root2_4 * Fx - root2_4 * Fy + Mz / (4.0f * r_w); // LF
    f[1] = -root2_4 * Fx + root2_4 * Fy + Mz / (4.0f * r_w); // RF
    f[2] =  root2_4 * Fx - root2_4 * Fy + Mz / (4.0f * r_w); // LB
    f[3] =  root2_4 * Fx + root2_4 * Fy + Mz / (4.0f * r_w); // RB

    /* 3) 轮力矩(N·m) → 电流指令(counts), 并做附着/电流限幅
     *    (限幅与 CHASSIS_FF_TAU_MAX 同口径, 给 PID 反馈项留余量) */
    for (uint8_t i = 0; i < 4; i++)
    {
        float cur = f[i] * R * CHASSIS_FF_NM2COUNTS;
        if (cur > CHASSIS_FF_TAU_MAX)
            cur = CHASSIS_FF_TAU_MAX;
        else if (cur < -CHASSIS_FF_TAU_MAX)
            cur = -CHASSIS_FF_TAU_MAX;
        wheel_current_ff[i] = cur;
    }
}