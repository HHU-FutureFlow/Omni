#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "power_meter.h"
#if PM_METER_USE_I2C
#include "power_meter_ina228.h"
#include "i2c.h"
#endif
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include "n630.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "chassis_feedforward.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)

#if CHASSIS_USE_N630_VESC
static N630MotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#else
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb;
#endif

#ifdef CHASSIS_BOARD
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm;
attitude_t *Chassis_IMU_data;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static Chassis_Upload_Data_s chassis_feedback_data;
static referee_info_t *referee_data;
static Referee_Interactive_info_t ui_data;
static SuperCapInstance *cap;
static float chassis_vx, chassis_vy;
static float vt_lf, vt_rf, vt_lb, vt_rb;

/* 轮速正解(编码器 -> 整车速度): 用于 VarScope 观测实车真实速度.
 * 单位与底盘速度命令口径一致: vx/vy [mm/s], wz [deg/s].
 * body  = 车体坐标系(x前 y左), 由四轮输出轴角速度反算;
 * gimbal= 云台枪口坐标系(y 轴 = 枪口朝向), body 经 offset_angle 反向旋转得到. */
volatile float chassis_dbg_spd_vx_body;
volatile float chassis_dbg_spd_vy_body;
volatile float chassis_dbg_spd_wz;
volatile float chassis_dbg_spd_vx_gimbal;
volatile float chassis_dbg_spd_vy_gimbal;

/* float -> int16 饱和转换: 板间只传 3 个 int16 速度字段(见 Chassis_Upload_Data_s),
 * 防止异常值(传感器跳变/除零)超出 int16 范围后被截断成反号 */
static inline int16_t ChassisSpdToI16(float v)
{
    if (v > 32767.0f) { return 32767; }
    if (v < -32768.0f) { return -32768; }
    return (int16_t)v;
}
static float OutputShaftSpeedToMotorRef(float output_shaft_speed)
{
#if CHASSIS_USE_N630_VESC
    return output_shaft_speed * REDUCTION_RATIO_WHEEL * RAD_2_DEGREE;
#else
    return output_shaft_speed * REDUCTION_RATIO_WHEEL / RPM_2_RAD_PER_SEC;
#endif
}

static float MotorSpeedToOutputShaftSpeed(float motor_speed_deg_per_sec)
{
    return motor_speed_deg_per_sec * DEGREE_2_RAD / REDUCTION_RATIO_WHEEL;
}

void ChassisInit()
{
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 1.5f,
                .Kd = 0.0f,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3f,
            },
            .current_feedforward_ptr = &chassis_ff_lf,
        },
        .controller_setting_init_config = {
#if CHASSIS_USE_N630_VESC
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
#else
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
#endif
        },
#if CHASSIS_USE_N630_VESC
        .motor_type = N630,
#else
        .motor_type = M3508,
#endif
    };

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_lf;

#if CHASSIS_USE_N630_VESC
    motor_lf = N630MotorInit(&chassis_motor_config);
#else
    motor_lf = PowerControlInit(&chassis_motor_config);

#endif

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_rf;
#if CHASSIS_USE_N630_VESC
    motor_rf = N630MotorInit(&chassis_motor_config);
#else
    motor_rf = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_lb;
#if CHASSIS_USE_N630_VESC
    motor_lb = N630MotorInit(&chassis_motor_config);
#else
    motor_lb = PowerControlInit(&chassis_motor_config);
#endif

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.controller_param_init_config.current_feedforward_ptr = &chassis_ff_rb;
#if CHASSIS_USE_N630_VESC
    motor_rb = N630MotorInit(&chassis_motor_config);
#else
    motor_rb = PowerControlInit(&chassis_motor_config);
#endif

    /* 力控底盘: 前馈模块初始化(二阶设定值规划器 + 整车自转规划器) */
    ChassisFeedforwardInit();
    ChassisSpinPlanInit();

    referee_data = UITaskInit(&huart6, &ui_data);

    PowerMeterInit();
#if PM_METER_USE_I2C
    INA228_Init_Config_s ina_cfg = {
        .hi2c = &hi2c2, .addr = INA228_ADDR_DEFAULT,
        .r_shunt = 0.0005f, .i_max = 100.0f, .adc_config = INA228_ADC_CFG_AVG16,
    };
    (void)INA228Init(&ina_cfg);
#endif
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x111,
            .rx_id = 0x112,
        },
    };
    cap = SuperCapInit(&cap_conf);

#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init();
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .daemon_count = 5, // 约 50 ms 无完整控制帧，撤销驱动及放电许可
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf);
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

static void MecanumCalculate()
{
    vt_lf = (-chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER) / RADIUS_WHEEL;
    vt_rf = (-chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER) / RADIUS_WHEEL;
    vt_lb = (chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER) / RADIUS_WHEEL;
    vt_rb = (chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER) / RADIUS_WHEEL;
}


static void OmniCalculate()
{
    vt_lf = (-sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_rf = (-sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_lb = (sqrt(2.0f) / 2.0f * chassis_vx - sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
    vt_rb = (sqrt(2.0f) / 2.0f * chassis_vx + sqrt(2.0f) / 2.0f * chassis_vy + chassis_cmd_recv.wz * DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) / RADIUS_WHEEL;
}


static void LimitChassisOutput()
{
#if CHASSIS_USE_N630_VESC
    N630MotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    N630MotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    N630MotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    N630MotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#else
    DJIMotorSetRef(motor_lf, OutputShaftSpeedToMotorRef(vt_lf));
    DJIMotorSetRef(motor_rf, OutputShaftSpeedToMotorRef(vt_rf));
    DJIMotorSetRef(motor_lb, OutputShaftSpeedToMotorRef(vt_lb));
    DJIMotorSetRef(motor_rb, OutputShaftSpeedToMotorRef(vt_rb));
#endif
}

/* 四轮正解公式依据 OmniCalculate() 的逆解(全向轮, CHASSIS_TYPE=0):
 *   vt_lf = (-c*vx - c*vy + wz*WZ_WHEEL)/R, vt_rf = (-c*vx + c*vy + wz*WZ_WHEEL)/R
 *   vt_lb = ( c*vx - c*vy + wz*WZ_WHEEL)/R, vt_rb = ( c*vx + c*vy + wz*WZ_WHEEL)/R
 * 其中 c = sqrt(2)/2. 四式加减可消去 w 项, 所以 vx/vy 只依赖左右轮速差, 不受原地旋转串扰.
 * 局限: 本实现对应全向轮. 若切麦轮(CHASSIS_TYPE=1)需按 MecanumCalculate() 另行推导.
 */
#define OMNI_HALF_SQRT2 0.70710678f
#define WZ_WHEEL_MM     (DEGREE_2_RAD * WHEEL_DIST_TO_CENTER) /* deg/s -> 轮子线速度 mm/s */

static void EstimateSpeed()
{
    /* 转子 deg/s -> 输出轴 rad/s, 单位与 vt_lf 等目标量一致 */
    float w_lf = MotorSpeedToOutputShaftSpeed(motor_lf->measure.speed_aps);
    float w_rf = MotorSpeedToOutputShaftSpeed(motor_rf->measure.speed_aps);
    float w_lb = MotorSpeedToOutputShaftSpeed(motor_lb->measure.speed_aps);
    float w_rb = MotorSpeedToOutputShaftSpeed(motor_rb->measure.speed_aps);

    /* 车体坐标系速度(x前 y左), 单位 mm/s 与 deg/s
     * 由逆解反推: (vt_lb+vt_rb)-(vt_lf+vt_rf) = 4c*vx/R, (vt_rf+vt_rb)-(vt_lf+vt_lb) = 4c*vy/R
     * 四轮求和消去 wz 项, 同时用四轮平均, 单轮打滑/噪声不会直接进最终值. */
    chassis_dbg_spd_vx_body = RADIUS_WHEEL * ((w_lb + w_rb) - (w_lf + w_rf)) / (4.0f * OMNI_HALF_SQRT2);
    chassis_dbg_spd_vy_body = RADIUS_WHEEL * ((w_rf + w_rb) - (w_lf + w_lb)) / (4.0f * OMNI_HALF_SQRT2);
    chassis_dbg_spd_wz      = RADIUS_WHEEL * (w_lf + w_rf + w_lb + w_rb) / (4.0f * WZ_WHEEL_MM);

    /* 车体系 -> 云台枪口系, 即 chassis_vx = vx*cos + vy*sin; chassis_vy = -vx*sin + vy*cos 的逆变换.
     * 注意断链守门未冻结 offset_angle, 链路超时期间该旋转仍用最后一帧的角度. */
    float cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    float sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_dbg_spd_vx_gimbal = chassis_dbg_spd_vx_body * cos_theta - chassis_dbg_spd_vy_body * sin_theta;
    chassis_dbg_spd_vy_gimbal = chassis_dbg_spd_vx_body * sin_theta + chassis_dbg_spd_vy_body * cos_theta;
}

static PowerDivision_e PowerDivision(uint8_t id)
{
    if (id >= 101U)
        id -= 100U;
    if (id == 1U)
        return PM_DIVISION_HERO;
    return id == 7U ? PM_DIVISION_SENTRY : PM_DIVISION_INFANTRY;
}

// 1 kHz 电机任务计算功率，200 Hz 底盘任务更新反馈，每五拍提交一帧 0x111。
static void UpdatePowerFeedback(void)
{
    static uint8_t divider, last_source, last_level = 1U;
    static PowerDivision_e last_division = PM_DIVISION_INFANTRY;
    enum { NONE, METER, CAP, REFEREE };
    uint8_t source = NONE;
    float measured = 0.0f;
    uint32_t seq = 0;
    SuperCap_Msg_s msg = {0};
    SuperCap_Ctrl_Msg_s tx = {0};
    ext_game_robot_state_t robot = {0};
    ext_power_heat_data_t heat = {0};

    // 中断中更新的报文及样本号需要成对读取。临界区内不做 CAN 发送。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    RefereePowerStatus status = RefereeGetPowerStatus();
    uint8_t link = referee_data && RefereeIsOnline();
    if (link)
    {
        robot = referee_data->GameRobotState;
        heat = referee_data->PowerHeatData;
    }
    uint8_t cap_online = SuperCapIsOnline(cap, SUPER_CAP_TIMEOUT_MS);
    uint32_t cap_seq = 0;
    if (cap_online)
    {
        msg = SuperCapGet(cap);
        cap_seq = cap->rx_seq;
    }
    PowerMeterFrame_s meter = PowerMeterGet();
    uint8_t meter_ok = PowerMeterIsOnline();
    __set_PRIMASK(mask);

    uint8_t state_ok = link && status.state_valid &&
                       robot.chassis_power_limit > 0 && robot.chassis_power_limit <= 200;
    uint8_t heat_ok = link && status.power_valid;
    if (state_ok)
    {
        last_level = robot.robot_level;
        last_division = PowerDivision(robot.robot_id);
        tx.hp = robot.current_HP;
    }
    if (heat_ok)
    {
        tx.buff_energy = heat.buffer_energy;
        if (isfinite(heat.chassis_power) && heat.chassis_power > 0.0f)
            tx.chassis_power_x100 = (uint16_t)(fminf(655.0f, heat.chassis_power) * 100.0f);
    }

    const uint8_t cap_ok = cap_online && msg.fault == 0U &&
                           msg.state >= SUPER_CAP_STATE_HOLD && msg.state <= SUPER_CAP_STATE_DISCHARGE &&
                           msg.remain_pct <= 10000U && msg.vol <= PM_CAP_V_FULL * 100.0f;
    const uint8_t running = chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE;
    const uint8_t discharge = running && chassis_cmd_recv.cap_discharge == 1U && cap_ok &&
                              msg.vol > PM_CAP_V_DISCHARGE * 100.0f;

    if (meter_ok && isfinite(meter.power))
    {
        source = METER;
        measured = meter.power;
        seq = meter.seq;
    }
    else if (cap_ok)
    {
        source = CAP;
        measured = msg.power * 0.1f;
        seq = cap_seq;
    }
    else if (heat_ok && isfinite(heat.chassis_power) && heat.chassis_power > 0.1f)
    {
        source = REFEREE;
        measured = heat.chassis_power;
        seq = status.power_seq;
    }

    // 不跨测量源拼接 RLS 窗口，也不重复使用同一帧更新参数。
    taskENTER_CRITICAL();
    if (source != last_source)
    {
        PowerControlSetMeasuredPower(0.0f, 0U);
        last_source = source;
    }
    if (source != NONE)
        PowerControlSetMeasuredPowerWithSeq(measured, 1U, seq);
    PowerControlSetRefereeFeedback(state_ok ? robot.chassis_power_limit : 0.0f,
                                   last_level, last_division, tx.buff_energy, state_ok);
    PowerControlSetCapFeedback(msg.level, msg.vol * 0.01f, msg.state, msg.fault, cap_ok);
    PowerControlAllowDischarge(discharge);
    float cmd = PowerControlGetCapCmd();
    taskEXIT_CRITICAL();

    if (++divider < 5U)
        return;
    divider = 0U;
    // 无效、零力或急停仍按周期发送待机帧，避免保留旧放电指令。
    if (running && cap_ok && isfinite(cmd) && (cmd >= 0.0f || discharge))
        tx.cap_cmd = (int16_t)fmaxf(-PM_CAP_DIS_MAX, fminf(PM_CAP_CHG_MAX, cmd));
    uint8_t sent = SuperCapSend(cap, &tx);
    taskENTER_CRITICAL();
    PowerControlCapSent(tx.cap_cmd, sent);
    taskEXIT_CRITICAL();
}

void ChassisTask()
{
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    // 0x312 分包接收完成时由中断更新，整帧快照避免速度和放电许可来自不同周期。
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (CANCommIsOnline(chasiss_can_comm))
        chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
    else
        chassis_cmd_recv = (Chassis_Ctrl_Cmd_s){.chassis_mode = CHASSIS_ZERO_FORCE};
    __set_PRIMASK(irq_mask);
#endif

    UpdatePowerFeedback();

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        // 零力: 停四轮 + 清指令与速度环积分
        chassis_cmd_recv.vx = 0.0f;
        chassis_cmd_recv.vy = 0.0f;
        chassis_cmd_recv.wz = 0.0f;
        motor_lf->motor_controller.speed_PID.Iout  = 0.0f;
        motor_lf->motor_controller.speed_PID.ITerm = 0.0f;
        motor_rf->motor_controller.speed_PID.Iout  = 0.0f;
        motor_rf->motor_controller.speed_PID.ITerm = 0.0f;
        motor_lb->motor_controller.speed_PID.Iout  = 0.0f;
        motor_lb->motor_controller.speed_PID.ITerm = 0.0f;
        motor_rb->motor_controller.speed_PID.Iout  = 0.0f;
        motor_rb->motor_controller.speed_PID.ITerm = 0.0f;
#if CHASSIS_USE_N630_VESC
        N630MotorStop(motor_lf);
        N630MotorStop(motor_rf);
        N630MotorStop(motor_lb);
        N630MotorStop(motor_rb);
#else
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
#endif
    }
    else
    {
#if CHASSIS_USE_N630_VESC
        N630MotorEnable(motor_lf);
        N630MotorEnable(motor_rf);
        N630MotorEnable(motor_lb);
        N630MotorEnable(motor_rb);
#else
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
#endif
    }

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_cmd_recv.wz = -1.5f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        break;
    case CHASSIS_ROTATE:
        chassis_cmd_recv.wz = 400;
        break;
    default:
        break;
    }

    chassis_cmd_recv.wz = ChassisSpinPlan(chassis_cmd_recv.wz);

    // 底盘速度指令由非零跳变到零时, 边沿清零四轮速度环积分, 消除停车积分拖尾
    static uint8_t chassis_cmd_zero_last = 0;
    uint8_t chassis_cmd_zero_now = (chassis_cmd_recv.vx > -0.5f && chassis_cmd_recv.vx < 0.5f) &&
                                   (chassis_cmd_recv.vy > -0.5f && chassis_cmd_recv.vy < 0.5f) &&
                                   (chassis_cmd_recv.wz > -0.5f && chassis_cmd_recv.wz < 0.5f);
    if (chassis_cmd_zero_last && !chassis_cmd_zero_now)
    {
        motor_lf->motor_controller.speed_PID.Iout  = 0.0f;
        motor_lf->motor_controller.speed_PID.ITerm = 0.0f;
        motor_rf->motor_controller.speed_PID.Iout  = 0.0f;
        motor_rf->motor_controller.speed_PID.ITerm = 0.0f;
        motor_lb->motor_controller.speed_PID.Iout  = 0.0f;
        motor_lb->motor_controller.speed_PID.ITerm = 0.0f;
        motor_rb->motor_controller.speed_PID.Iout  = 0.0f;
        motor_rb->motor_controller.speed_PID.ITerm = 0.0f;
    }
    chassis_cmd_zero_last = chassis_cmd_zero_now;

    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
    chassis_vy = -chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
   

#if CHASSIS_TYPE
    MecanumCalculate();
#else
    OmniCalculate();
#endif

    /* 力控底盘: 四轮期望/实测轮速 → 前馈模块(算出 chassis_ff_* 电流前馈)
     * 期望轮速用规划后的 vt_ff(若启用 CHASSIS_FF_USE_PLANNED_REF 则回写) */
    {
        float vt_ff[4] = {vt_lf, vt_rf, vt_lb, vt_rb};
        float v_meas_ff[4] = {
            MotorSpeedToOutputShaftSpeed(motor_lf->measure.speed_aps),
            MotorSpeedToOutputShaftSpeed(motor_rf->measure.speed_aps),
            MotorSpeedToOutputShaftSpeed(motor_lb->measure.speed_aps),
            MotorSpeedToOutputShaftSpeed(motor_rb->measure.speed_aps),
        };
        ChassisFeedforward(vt_ff, v_meas_ff);
#if CHASSIS_FF_USE_PLANNED_REF
        vt_lf = vt_ff[0];
        vt_rf = vt_ff[1];
        vt_lb = vt_ff[2];
        vt_rb = vt_ff[3];
#endif
    }

    {
        float wheel_current_ff[4];
        ChassisForceResolve(0.0f, 0.0f, ChassisSpinAcc() * DEGREE_2_RAD, wheel_current_ff);
        chassis_ff_lf += wheel_current_ff[0];
        chassis_ff_rf += wheel_current_ff[1];
        chassis_ff_lb += wheel_current_ff[2];
        chassis_ff_rb += wheel_current_ff[3];
    }

    LimitChassisOutput();
    EstimateSpeed();

    // 四轮正解整车速度回传云台板(云台板再经 SP 协议上报视觉):
    // 枪口系 vx/vy [mm/s] + wz [deg/s], 底盘命令口径, 已由 EstimateSpeed() 用 offset_angle 反旋转
    chassis_feedback_data.real_vx = ChassisSpdToI16(chassis_dbg_spd_vx_gimbal);
    chassis_feedback_data.real_vy = ChassisSpdToI16(chassis_dbg_spd_vy_gimbal);
    chassis_feedback_data.real_wz = ChassisSpdToI16(chassis_dbg_spd_wz);

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif
}