#include "power_control.h"
#include "power_manager.h"
#include "general_def.h"
#include "robot_def.h" // 取 REDUCTION_RATIO_WHEEL, 转子转速 → 输出轴角速度的折算
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算

/* ---------------- 功率控制相关(RM2024-PowerModule: 三参数模型 + RLS 在线辨识) ---------------- */
/* 注意: 下面几个数组要按 idx(最大 DJI_MOTOR_CNT) 遍历, 不能只开 4 个;
 * 功率管理器本身只使用前 PM_MOTOR_CNT 个。 */
static float power_control_out[DJI_MOTOR_CNT];           // 各电机PID输出的电流值(限幅前)
static float motor_target_speed[PM_MOTOR_CNT];           // 各电机目标转速(rpm),用于误差分配
static float motor_speed_rpm[PM_MOTOR_CNT];              // 各电机反馈转速(rpm)
static float motor_max_output[PM_MOTOR_CNT];             // 各电机电流指令限幅值
static ChassisPowerManager_s chassis_power_manager;      // 底盘功率管理器(模型 + RLS + 分配 + 限幅)
static uint8_t chassis_motor_cnt = 0;                    // 已注册的底盘电机数量
static uint8_t chassis_power_manager_ready = 0;          // 四电机全部注册后置1

/**
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_instance专门负责发送
 *        该变量将在 DJIMotorControl() 中使用,分组在 MotorSenderGrouping()中进行
 *
 * @note  因为只用于发送,所以不需要在bsp_can中注册
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF
 */
static CANInstance sender_assignment[6] = {
    [0] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
};

/**
 * @brief 6个用于确认是否有电机注册到sender_assignment中的标志位,防止发送空帧,此变量将在DJIMotorControl()使用
 *        flag的初始化在 MotorSenderGrouping()中进行
 */
static uint8_t sender_enable_flag[6] = {0};

/**
 * @brief 设置底盘的最大功率限制
 *
 * @param power_limit 限制的功率值
 */
void SetPowerLimit(float power_limit)
{
    ChassisPowerManagerSetMaxPower(&chassis_power_manager, power_limit);
}

float GetPowerLimit(void)
{
    return ChassisPowerManagerGetMaxPower(&chassis_power_manager);
}

void PowerControlAllowDischarge(uint8_t allowed)
{
    PowerCap_s *cap = &chassis_power_manager.cap;
    cap->discharge_allowed = allowed;
    if (!allowed || cap->volt <= PM_CAP_V_DISCHARGE)
    {
        if (cap->cmd_w < 0.0f)
            cap->cmd_w = 0.0f;
        if (cap->sent_w < 0)
            cap->sent_w = 0;
    }
}

void PowerControlCapSent(int16_t cmd_w, uint8_t sent)
{
    // 发送失败不能使用新放电额度，也不能假设上一次的充电已停止。
    if (sent)
        chassis_power_manager.cap.sent_w = cmd_w;
    else if (chassis_power_manager.cap.sent_w < 0)
        chassis_power_manager.cap.sent_w = 0;
}

void PowerControlSetCapFeedback(float level, float volt, uint8_t state, uint8_t fault, uint8_t online)
{
    ChassisPowerManagerSetCapFeedback(&chassis_power_manager, level, volt, state, fault, online);
}

float PowerControlGetCapCmd(void)
{
    return ChassisPowerManagerGetCapCmd(&chassis_power_manager);
}

void PowerControlSetCapEnable(uint8_t enable)
{
    ChassisPowerManagerSetCapEnable(&chassis_power_manager, enable);
}


/**
 * @brief 向功率模块提供底盘实测总功率(由 chassis.c 从超级电容/裁判系统获取)
 *
 * @param power 实测功率(W)
 * @param valid 1 表示数据可信(可用于 RLS 在线辨识), 0 表示无有效反馈
 */
void PowerControlSetMeasuredPower(float power, uint8_t valid)
{
    ChassisPowerManagerSetMeasuredPower(&chassis_power_manager, power, valid);
}

/**
 * @brief 低频实测源(功率计/裁判系统)入口, 带样本序号门控
 *
 * @param power 实测功率(W)
 * @param valid 1 表示数据可信
 * @param seq   样本序号(数据源每收到一个新样本 +1)
 *
 * @note 与本文件其他接口不同, 这个接口内部会让 RLS 只在 seq 变化时迭代一次,
 *       并用采样间隔内的平均 φ 与之对齐, 从而让 10~50Hz 的功率计也能安全驱动 RLS。
 */
void PowerControlSetMeasuredPowerWithSeq(float power, uint8_t valid, uint32_t seq)
{
    ChassisPowerManagerSetMeasuredPowerWithSeq(&chassis_power_manager, power, valid, seq);
}

/**
 * @brief 向功率模块提供裁判系统反馈(功率上限/等级/兵种/缓冲能量)
 *
 * @param power_limit   裁判下发的底盘功率上限(W)
 * @param robot_level   机器人等级(1..PM_REFEREE_MAX_LEVEL)
 * @param division      兵种(PM_DIVISION_INFANTRY/HERO/SENTRY)
 * @param buffer_energy 缓冲能量(J)
 * @param online        1 = 裁判系统在线且数据有效; 0 = 断连(按档位表回退)
 */
void PowerControlSetRefereeFeedback(float power_limit, uint8_t robot_level, PowerDivision_e division,
                                    float buffer_energy, uint8_t online)
{
    ChassisPowerManagerSetRefereeFeedback(&chassis_power_manager, power_limit, robot_level,
                                          division, buffer_energy, online);
}

/**
 * @brief 根据电调/拨码开关上的ID,根据说明书的默认id分配方式计算发送ID和接收ID,
 *        并对电机进行分组以便处理多电机控制命令
 */
static void MotorSenderGrouping(DJIMotorInstance *motor, CAN_Init_Config_s *config)
{
    uint8_t motor_id = config->tx_id - 1; // 下标从零开始,先减一方便赋值
    uint8_t motor_send_num;
    uint8_t motor_grouping;

    switch (motor->motor_type)
    {
    case M2006:
    case M3508:
        if (motor_id < 4) // 根据ID分组
        {
            motor_send_num = motor_id;
            motor_grouping = config->can_handle == &hcan1 ? 1 : 4;
        }

        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = config->can_handle == &hcan1 ? 0 : 3;
        }

        // 计算接收id并设置分组发送id
        config->rx_id = 0x200 + motor_id + 1;   // 把ID+1,进行分组设置
        sender_enable_flag[motor_grouping] = 1; // 设置发送标志位,防止发送空帧
        motor->message_num = motor_send_num;
        motor->sender_group = motor_grouping;

        // 检查是否发生id冲突
        for (size_t i = 0; i < idx; ++i)
        {
            if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle && dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            {
                LOGERROR("[dji_motor] ID crash. Check in debug mode, add dji_motor_instance to watch to get more information.");
                uint16_t can_bus = config->can_handle == &hcan1 ? 1 : 2;
                while (1) // 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8) (1!5!,LTC! (((不是)
                    LOGERROR("[dji_motor] id [%d], can_bus [%d]", config->rx_id, can_bus);
            }
        }
        break;

    case GM6020:
        if (motor_id < 4)
        {
            motor_send_num = motor_id;
            motor_grouping = config->can_handle == &hcan1 ? 0 : 3;
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = config->can_handle == &hcan1 ? 2 : 5;
        }

        config->rx_id = 0x204 + motor_id + 1;   // 把ID+1,进行分组设置
        sender_enable_flag[motor_grouping] = 1; // 只要有电机注册到这个分组,置为1;在发送函数中会通过此标志判断是否有电机注册
        motor->message_num = motor_send_num;
        motor->sender_group = motor_grouping;

        for (size_t i = 0; i < idx; ++i)
        {
            if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle && dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            {
                LOGERROR("[dji_motor] ID crash. Check in debug mode, add dji_motor_instance to watch to get more information.");
                uint16_t can_bus = config->can_handle == &hcan1 ? 1 : 2;
                while (1) // 6020的id 1-4和2006/3508的id 5-8会发生冲突(若有注册,即1!5,2!6,3!7,4!8) (1!5!,LTC! (((不是)
                    LOGERROR("[dji_motor] id [%d], can_bus [%d]", config->rx_id, can_bus);
            }
        }
        break;

    default: // other motors should not be registered here
        while (1)
            LOGERROR("[dji_motor]You must not register other motors using the API of DJI motor."); // 其他电机不应该在这里注册
    }
}

/**
 * @todo  是否可以简化多圈角度的计算？
 * @brief 根据返回的can_instance对反馈报文进行解析
 *
 * @param _instance 收到数据的instance,通过遍历与所有电机进行对比以选择正确的实例
 */
static void DecodeDJIMotor(CANInstance *_instance)
{
    // 这里对can instance的id进行了强制转换,从而获得电机的instance实例地址
    // _instance指针指向的id是对应电机instance的地址,通过强制转换为电机instance的指针,再通过->运算符访问电机的成员motor_measure,最后取地址获得指针
    uint8_t *rxbuff = _instance->rx_buff;
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

static void DJIMotorLostCallback(void *motor_ptr)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)motor_ptr;
    uint16_t can_bus = motor->motor_can_instance->can_handle == &hcan1 ? 1 : 2;
    LOGWARNING("[dji_motor] Motor lost, can bus [%d] , id [%d]", can_bus, motor->motor_can_instance->tx_id);
}

// 电机初始化,返回一个电机实例
DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config)
{

    DJIMotorInstance *instance = (DJIMotorInstance *)malloc(sizeof(DJIMotorInstance));
    memset(instance, 0, sizeof(DJIMotorInstance));

    // motor basic setting 电机基本设置
    instance->motor_type = config->motor_type;                         // 6020 or 2006 or 3508
    instance->motor_settings = config->controller_setting_init_config; // 正反转,闭环类型等

    // motor controller init 电机控制器初始化
    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    // 后续增加电机前馈控制器(速度和电流)

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    MotorSenderGrouping(instance, &config->can_init_config);

    // 注册电机到CAN总线
    config->can_init_config.can_module_callback = DecodeDJIMotor; // set callback
    config->can_init_config.id = instance;                        // set id,eq to address(it is identity)
    instance->motor_can_instance = CANRegister(&config->can_init_config);

    // 注册守护线程
    Daemon_Init_Config_s daemon_config = {
        .callback = DJIMotorLostCallback,
        .owner_id = instance,
        .reload_count = 2, // 20ms未收到数据则丢失
    };
    instance->daemon = DaemonRegister(&daemon_config);

    DJIMotorEnable(instance);

    if (chassis_motor_cnt < PM_MOTOR_CNT)
        chassis_motor_cnt++;

    /* 防御: 超过 DJI_MOTOR_CNT 时不再写入, 避免数组越界写 */
    if (idx < DJI_MOTOR_CNT)
        dji_motor_instance[idx++] = instance;
    else
        LOGERROR("[power_control] too many motors, increase DJI_MOTOR_CNT");

    // 四个底盘电机全部注册后,初始化底盘功率管理器(模型 + RLS + 功率分配,固定四电机)
    if (chassis_motor_cnt == PM_MOTOR_CNT && !chassis_power_manager_ready)
    {
        ChassisPowerManagerInit(&chassis_power_manager, CHASSIS_TOTAL_POWER_LIMIT);
        chassis_power_manager_ready = 1;
    }

    return instance;
}

// 为所有电机实例计算串级PID并发送控制报文
// 功率控制思路移植自 RM2024-PowerModule: 用电机反馈建立功率模型(RLS 在线辨识 k1、k2),
// 预测超限时按误差置信度分配功率并对每个电机解算最大力矩, 同时不破坏底盘运动学解算
void PowerControl()
{
    // 直接保存一次指针引用从而减小访存的开销,同样可以提高可读性
    uint8_t group, num; // 电机组号和组内编号
    int16_t set;        // 电机控制CAN发送设定值
    DJIMotorInstance *motor;
    Motor_Control_Setting_s *motor_setting; // 电机控制参数
    Motor_Controller_s *motor_controller;   // 电机控制器
    DJI_Motor_Measure_s *measure;           // 电机测量值
    float pid_measure, pid_ref;             // 电机PID测量值和设定值

    // ---- 1. 遍历所有电机实例进行串级PID计算,记录速度误差与电流设定值 ----
    for (size_t i = 0; i < idx; ++i) // idx实际上是4个
    {                                // 减小访存开销,先保存指针引用
        motor = dji_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;

        // 预置默认值(未启用速度环时也能安全用于误差分配)
        if (i < PM_MOTOR_CNT)
        {
            motor_target_speed[i] = 0.0f;
            motor_speed_rpm[i] = measure->speed_aps / 6.0f;
            motor_max_output[i] = motor_controller->speed_PID.MaxOut;
        }

        pid_ref = motor_controller->pid_ref; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改
        if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1; // 设置反转

        // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
        if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor_controller->speed_feedforward_ptr;

            if (motor_setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_speed_feedback_ptr;
            else // MOTOR_FEED
                pid_measure = measure->speed_aps / 6.0f; // 电机的速度单位是度每秒,转换为rpm

            if (i < PM_MOTOR_CNT)
            {
                motor_target_speed[i] = pid_ref;  // 速度环目标(rpm),用于功率误差分配
                motor_speed_rpm[i] = pid_measure; // 速度反馈(rpm)
            }

            // 更新pid_ref进入下一个环,速度环输出即为电流设定值
            pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
            // 四轮动力学电流前馈必须先参与功率预测，再统一分配和限幅。
            if ((motor_setting->feedforward_flag & CURRENT_FEEDFORWARD) &&
                motor_controller->current_feedforward_ptr)
                pid_ref += *motor_controller->current_feedforward_ptr;
            if (!isfinite(pid_ref) || motor->stop_flag == MOTOR_STOP)
                pid_ref = 0.0f;
            const float bound = motor_controller->speed_PID.MaxOut;
            pid_ref = fminf(bound, fmaxf(-bound, pid_ref));
        }

        if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1;

        // 获取最终输出(电流设定值)
        power_control_out[i] = pid_ref;
    }

    // ---- 2. 把四个电机的运行数据交给功率管理器 ----
    if (chassis_power_manager_ready)
    {
        for (uint8_t i = 0; i < PM_MOTOR_CNT; ++i)
        {
            DJIMotorInstance *m = dji_motor_instance[i];
            // DaemonIsOnline 返回 1 表示电调在线(20ms 内收到了反馈报文)
            uint8_t connected = DaemonIsOnline(m->daemon);
            ChassisPowerManagerUpdateMotor(&chassis_power_manager, i,
                                           power_control_out[i], motor_max_output[i],
                                           motor_target_speed[i], motor_speed_rpm[i],
                                           (float)m->measure.real_current, connected);
        }

        // ---- 3. 功率控制: 预测功率 -> 超限则按误差分配功率并解算最大力矩 -> 输出限幅 ----
        //         内部同时用实测功率(超级电容/裁判系统)对 k1、k2 做 RLS 在线辨识
        ChassisPowerManagerCalc(&chassis_power_manager);

        for (uint8_t i = 0; i < PM_MOTOR_CNT; ++i)
        {
            const float before = power_control_out[i];                  // 速度环与电流前馈之和
            const float after = chassis_power_manager.output[i];        // 功率限幅后

            // 按实际放行比例收缩速度环积分，避免持续限功率时积分饱和。
            if (fabsf(after) < fabsf(before) && fabsf(before) > 1e-6f)
            {
                DJIMotorInstance *mtr = dji_motor_instance[i];

                if (mtr != NULL &&
                    (mtr->motor_settings.close_loop_type & SPEED_LOOP) != 0)
                {
                    mtr->motor_controller.speed_PID.Iout *= fabsf(after) / fabsf(before);
                }
            }

            power_control_out[i] = after;
        }

    }

    // ---- 5. 填充CAN发送缓冲并发帧 ----
    for (uint8_t i = 0; i < idx; i++)
    {
        motor = dji_motor_instance[i];
        const float current = power_control_out[i];
        set = isfinite(current) ? (int16_t)fminf(15000.0f, fmaxf(-15000.0f, current)) : 0;
        group = motor->sender_group;
        num = motor->message_num;
        sender_assignment[group].tx_buff[2 * num] = (uint8_t)(set >> 8);         // 低八位
        sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)(set & 0x00ff); // 高八位

        // 若该电机处于停止状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP)
            memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
    }

    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 6; ++i)
    {
        if (sender_enable_flag[i])
        {
            CANTransmit(&sender_assignment[i], 1);
        }
    }
}
