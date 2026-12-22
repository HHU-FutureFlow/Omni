#include "shoot.h"
#include "motor_def.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "can_comm.h"
#include "heat_control.h"
#include "rm_referee.h"

//#define HEAT_TEST_MODE /* [TODO] 接裁判系统后注释掉此行, 切回真实数据 */

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖
static CANCommInstance *shoot_can_comm;
static Shoot_Ctrl_Cmd_s last_shoot_cmd;
static uint8_t shoot_cmd_inited = 0;

/* 发射门控状态(全局可见, 供 gimbal 的 yaw 开火偏置前馈读取): 定义在此, 声明见 robot_def.h */
Shoot_Gate_s shoot_gate = {0};

/* 拨盘"确实在转"的转速门限, 单位 deg/s(电机轴)
 * 取值依据: LOAD_BURSTFIRE 连发分支速度参考为 shoot_rate*360*REDUCTION_RATIO_LOADER/8,
 *          当前 shoot_rate 固定 1Hz -> 1*360*19.0/8 ≈ 855 deg/s; 取其 20%(≈171 deg/s)作为门限,
 *          同时满足"不低于 100 deg/s"的兜底要求, 兼顾起转识别率与静止噪声抑制. */
#define LOADER_SPEED_GATE_MIN 171.0f

// ------------------- 拨盘转速在线覆盖通道(VarScope 经 SWD 改写 elf 符号, 免改宏重编译) -------------------
// 用途: 调拨盘转速(射频/连发速度)时无需改代码重编译烧录, 在 VarScope 里写覆盖值即可生效。
// 使用示例(按顺序操作):
//   1) 先写 loader_speed_ovr_dps = 1200 (电机轴 deg/s, 正=拨出方向, 需要反转退弹时写负值);
//   2) 再置 loader_speed_ovr_en = 1 -> 只在 LOAD_BURSTFIRE / LOAD_REVERSE 分支生效;
//   3) 通过 dbg_loader_speed_ovr_applied 确认实际生效值(0 表示未覆盖或已跳过);
//   4) 恢复默认: 置 loader_speed_ovr_en = 0, 目标值重新由分支内公式(连发)决定, 无需断电重启。
// 注意: LOAD_STOP 停火与 LOAD_1_BULLET / LOAD_3_BULLET 单发三发定位不受覆盖影响(见 ShootTask 内说明)。
// 声明为非 static 的 volatile 全局: 保证符号进入 elf 供 VarScope 按名字定位, 且不会被编译器优化掉。
volatile uint8_t loader_speed_ovr_en = 0;             // 1=启用在线转速覆盖; 0=按分支内原设定运行
volatile float   loader_speed_ovr_dps = 0.0f;         // 覆盖转速, 电机轴 deg/s(正=拨出方向)
volatile float   dbg_loader_speed_ovr_applied = 0.0f; // 实际生效的拨盘转速(0 表示未覆盖/本周期未生效)

/* 拨盘在线覆盖转速上限, 单位 deg/s(电机轴)
 * 取值依据: 拨盘电机为 M3508, 空载最高约 9000 rpm ≈ 54000 deg/s, 速度环 MaxOut=10000(电流计数);
 *          LOAD_BURSTFIRE 连发标称值 shoot_rate*360*REDUCTION_RATIO_LOADER/8 ≈ 855 deg/s,
 *          实际可用拨弹速度在千级 deg/s 量级, 故取 20000 deg/s 作为限幅上限:
 *          约 333 rpm(电机轴), 经 REDUCTION_RATIO_LOADER=19 减速后输出轴约 17.5 rpm,
 *          既给足调试余量, 又能拦下误写的天文数字, 避免速度环饱和导致拨盘飞转/卡弹损坏。 */
#define LOADER_SPEED_OVR_MAX 20000.0f


static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

// 热量控制模块
static HeatControl_Config_s heat_ctrl_cfg;
static HeatControl_Input_s  heat_ctrl_in;

volatile float dbg_burst_rate;

void ShootInit()
{
    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 5, // 10
                .Ki = 0,
                .Kd = 0.5,
                .MaxOut = 200,
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 0.5, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 6000,
                .MaxOut = 10000,
            },
            .current_PID = {
                .Kp = 0.5, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 10000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M3508 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);
    CANComm_Init_Config_s shoot_comm_conf = 
    {

        .can_config = 
        {
            .can_handle = &hcan1,
            .tx_id = 0x313,
            .rx_id = 0x314,
        },
        .recv_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        .send_data_len = sizeof(Shoot_Upload_Data_s),
        .daemon_count = 10,
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);

    // 热量控制模块配置初始化
    heat_ctrl_cfg = HeatControl_GetDefaultConfig();
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    if (CANCommIsOnline(shoot_can_comm))
    {
        shoot_cmd_recv = *(Shoot_Ctrl_Cmd_s *)CANCommGet(shoot_can_comm);
    }
    else
    {
        shoot_cmd_recv.shoot_mode = SHOOT_OFF;
        shoot_cmd_recv.load_mode = LOAD_STOP;
    }

    // ---- 发射门控状态更新(shoot_gate): 供底盘 yaw 开火偏置前馈判断"摩擦轮是否真的在开火" ----
    // 位置: 紧跟 CAN 接收分支之后、休眠提前返回之前, 保证单发/三发不应期内门控状态也每周期刷新;
    //       loader->measure 由 CAN 回调持续更新, 此处读数即当前拨盘反馈, 不改变原有控制流与时序.
    shoot_gate.can_online = CANCommIsOnline(shoot_can_comm) ? 1 : 0;
    shoot_gate.fric_on = (shoot_cmd_recv.friction_mode == FRICTION_ON) ? 1 : 0;
    shoot_gate.loading = ((shoot_cmd_recv.load_mode != LOAD_STOP) &&
                          (fabsf(loader->measure.speed_aps) > LOADER_SPEED_GATE_MIN))
                             ? 1
                             : 0;
    shoot_gate.fire_active = (shoot_gate.can_online && shoot_gate.fric_on && shoot_gate.loading) ? 1 : 0;
    shoot_gate.loader_speed = loader->measure.speed_aps;


    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(loader);
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
        if (hibernate_time + dead_time > DWT_GetTimeline_ms())
    {
        CANCommSend(shoot_can_comm, (uint8_t *)&shoot_feedback_data);
        dbg_loader_speed_ovr_applied = 0.0f; // 休眠不应期内不设定目标, 本周期未应用覆盖, 记录清零保持语义一致
        return;
    }

    /* 射击前统一填充热量数据 (每5ms一次) */
    {
        static uint32_t last_heat_update = 0;
        float dt = (DWT_GetTimeline_ms() - last_heat_update) / 1000.0f;
        last_heat_update = DWT_GetTimeline_ms();

        /* 拨盘电机本周期转过的角度 (°) */
        static float prev_loader_angle = 0.0f;
        float angle_delta = (loader->measure.total_angle - prev_loader_angle)/ (REDUCTION_RATIO_LOADER * 2.0f);
        prev_loader_angle = loader->measure.total_angle;

#ifdef HEAT_TEST_MODE
        HeatControl_FillTestInput(&heat_ctrl_in, angle_delta , dt);
#else
        heat_ctrl_in.heat_limit   = (float)RefereeGetData()->GameRobotState.shooter_barrel_heat_limit;
        heat_ctrl_in.barrel_heat  = (float)RefereeGetData()->PowerHeatData.shooter_17mm_barrel_heat;
        heat_ctrl_in.cooling_rate = (float)RefereeGetData()->GameRobotState.shooter_barrel_cooling_value;
#endif
    }

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    case LOAD_1_BULLET:                                                                     // 激活能量机关/干扰对方用,英雄用.
        //if (!HeatControl_CanShoot(&heat_ctrl_in, 1, 10.0f)) /* 剩余热量不够打1发+10余量, 阻止 */
            //break;
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                              // 切换到角度环
        DJIMotorSetRef(loader, loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER*2); // 控制量增加一发弹丸的角度(电机轴, 乘减速比换算)
        hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
        dead_time = 150;                                                                    // 完成1发弹丸发射的时间
        break;
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        //if (!HeatControl_CanShoot(&heat_ctrl_in, 3, 10.0f)) /* 3发×10 + 10热余量 = 40, 不够就拦 */
            //break;
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到角度环
        DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER*2); // 增加3发(电机轴, 乘减速比换算)
        hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
        dead_time = 300;                                                                        // 完成3发弹丸发射的时间
        break;
    // 连发模式,对速度闭环,通过热量控制模块限制射速
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        {   
            float safe_rate =8.0f;
            //float safe_rate = HeatControl_GetBurstMotorSpeed(&heat_ctrl_in, &heat_ctrl_cfg);
            dbg_burst_rate = safe_rate;
            DJIMotorSetRef(loader, safe_rate * 360 * REDUCTION_RATIO_LOADER / 8*2);
        }
        break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // ...
        break;
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    // ---- 拨盘转速在线覆盖(只作用于"速度语义"分支, 见下) ----
    // 各分支的 DJIMotorSetRef 语义核对:
    //   LOAD_STOP        -> SPEED_LOOP, 目标=0(速度),
    //   LOAD_BURSTFIRE   -> SPEED_LOOP, 目标=shoot_rate*360*REDUCTION_RATIO_LOADER/8(速度),
    //   LOAD_REVERSE     -> SPEED_LOOP, 目标=速度,
    //   LOAD_1_BULLET / LOAD_3_BULLET -> ANGLE_LOOP, 目标=total_angle + N*ONE_BULLET_DELTA_ANGLE(角度增量),
    //   后两者若被速度值覆盖会直接破坏发弹定位(角度目标被替换成 deg/s 数值), 因此必须跳过, 只允许连发/反转分支被覆盖。
    // 生效条件: en=1 且处于速度语义分支 且 写入值非 NaN(NaN 自比较为假则跳过, 避免把 NaN 注入速度环; 不依赖 math.h);
    //          ±Inf 会被下面的 clamp 收敛到 ±LOADER_SPEED_OVR_MAX。
    // 注: LOAD_REVERSE 的覆盖值按"正=拨出方向"解释, 需要反转退弹请写负值。
    if (loader_speed_ovr_en &&
        ((shoot_cmd_recv.load_mode == LOAD_BURSTFIRE) || (shoot_cmd_recv.load_mode == LOAD_REVERSE)) &&
        (loader_speed_ovr_dps == loader_speed_ovr_dps))
    {
        float ovr_dps = loader_speed_ovr_dps;
        if (ovr_dps > LOADER_SPEED_OVR_MAX)
        {
            ovr_dps = LOADER_SPEED_OVR_MAX;
        }
        if (ovr_dps < -LOADER_SPEED_OVR_MAX)
        {
            ovr_dps = -LOADER_SPEED_OVR_MAX;
        }
        DJIMotorSetRef(loader, ovr_dps);
        dbg_loader_speed_ovr_applied = ovr_dps; // 记录实际生效值(已限幅)
    }
    else
    {
        dbg_loader_speed_ovr_applied = 0.0f; // 未覆盖, 沿用分支自身设定的目标(含单发/三发的角度目标)
    }

    // ---- 停火优先: 位于覆盖之后再次强制置 0 ----
    // 无论 loader_speed_ovr_en 取何值、写入值为何, LOAD_STOP 都必须把目标压回 0 并停留在速度环,
    // 保证覆盖通道不会让停火指令失效。
    if (shoot_cmd_recv.load_mode == LOAD_STOP)
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
        dbg_loader_speed_ovr_applied = 0.0f;
    }

   
    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }
    shoot_feedback_data.loader_angle = loader->measure.total_angle;
    shoot_feedback_data.loader_speed = loader->measure.speed_aps;
    shoot_feedback_data.loader_current = loader->measure.real_current;
    // 拨盘给定电流 ref: 速度环输出经 DJIMotorControl 写入 current_PID.Ref
    shoot_feedback_data.loader_current_ref = loader->motor_controller.current_PID.Ref;
    CANCommSend(shoot_can_comm, (uint8_t *)&shoot_feedback_data);



    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}