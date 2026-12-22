#include "dji_motor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h> // [yaw 电流观测] fabsf

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* DJI电机的实例,此处仅保存指针,内存的分配将通过电机实例初始化时通过malloc()进行 */
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算

/**
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_instance专门负责发送
 *        该变量将在 DJIMotorControl() 中使用,分组在 MotorSenderGrouping()中进行
 *
 * @note  因为只用于发送,所以不需要在bsp_can中注册
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020 电压控制:0x1ff,0x2ff  (值域 ±30000)
 * GM6020 电流控制:0x1fe,0x2fe  (值域 ±16384, 需固件>=1.0.11.2 并在 RoboMaster Assistant 中打开电流环开关)
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF,[6]:0x1FE,[8]:0x2FE
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF,[7]:0x1FE,[9]:0x2FE
 */
static CANInstance sender_assignment[10] = {
    [0] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [6] = {.can_handle = &hcan1, .txconf.StdId = 0x1fe, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [7] = {.can_handle = &hcan2, .txconf.StdId = 0x1fe, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [8] = {.can_handle = &hcan1, .txconf.StdId = 0x2fe, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [9] = {.can_handle = &hcan2, .txconf.StdId = 0x2fe, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
};

/**
 * @brief 10个用于确认是否有电机注册到sender_assignment中的标志位,防止发送空帧,此变量将在DJIMotorControl()使用
 *        flag的初始化在 MotorSenderGrouping()中进行
 */
static uint8_t sender_enable_flag[10] = {0};

// [yaw 电流观测] VarScope 观测: 仅 GM6020(yaw) 电机写入, 不影响其他电机分支
volatile float dbg_yaw_current_ref = 0.0f;  // yaw 最终电流指令(限幅后 int16 set 转 float)
volatile float dbg_yaw_current_peak = 0.0f; // yaw 电流指令峰值(逐周期 fabsf 捕获, 保留历史最大值)

// [yaw CAN 发送观测] 发给 yaw 电机(GM6020)的 CAN 帧发送统计
// dbg_yaw_can_tx_cnt  发送成功计数(每周期 +1, 200Hz 下应 ~200/s), 停增=帧未发出
// dbg_yaw_can_tx_fail 发送失败计数(CANTransmit 返回 0: mailbox 满/bus busy, bsp_can 已 LOGWARNING)
// dbg_yaw_tx_group    yaw 电机所在发送组号(每周期由 GM6020 分支刷新, 仅内部统计用)
volatile uint32_t dbg_yaw_can_tx_cnt = 0;
volatile uint32_t dbg_yaw_can_tx_fail = 0;
volatile uint8_t  dbg_yaw_tx_group = 0xFF;
// [yaw 限幅观测] 当前 yaw 控制帧允许的最大码值: 30000=电压帧(0x1FF/0x2FF), 16384=电流帧(0x1FE/0x2FE)
volatile float    dbg_yaw_tx_cap = 0.0f;
// [yaw 帧观测] yaw 实际写入的控制帧标准ID, VarScope 应看到 0x1FF(511); 若是 0x1FE(510) 说明仍在电流帧分支
volatile uint16_t dbg_yaw_frame_id = 0;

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
            if (config->can_handle == &hcan1)
            {
                // hcan1 GM6020(ID 2/3/4, motor_id=1/2/3) 走槽位0(hcan1+0x1FF 电压控制帧)
                motor_grouping = 0;
            }
            else // hcan2
            {
                // hcan2: yaw(GM6020 ID=1, motor_id=0) 走槽位7(hcan2+0x1FE 电流控制帧 ±16384↔±3A)
                // 【前置条件·必须满足】该电机须已用 RoboMaster Assistant(>=2.7) + 固件(>=1.0.11.2) 打开"电流环"开关,
                // 否则驱动器直接丢弃 0x1FE 整帧: 帧照发(tx_cnt 增长, fail=0)、电流指令打满 16384, 但电机零转矩、
                // speed_aps=0、real_current 仅几十 mA(约 -40~-60). 换电机/刷固件/恢复出厂后须重新确认该开关.
                // 其余 hcan2 GM6020(ID 2/3/4) 走槽位3(hcan2+0x1FF 电压控制帧)
                motor_grouping = (motor_id == 0) ? 7 : 6;
            }
        }
        else
        {
            motor_send_num = motor_id - 4;
            motor_grouping = config->can_handle == &hcan1 ? 8 : 9;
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
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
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
    dji_motor_instance[idx++] = instance;
    return instance;
}

/* 电流只能通过电机自带传感器监测,后续考虑加入力矩传感器应变片等 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type)
{
    if (loop == ANGLE_LOOP)
        motor->motor_settings.angle_feedback_source = type;
    else if (loop == SPEED_LOOP)
        motor->motor_settings.speed_feedback_source = type;
    else
        LOGERROR("[dji_motor] loop type error, check memory access and func param"); // 检查是否传入了正确的LOOP类型,或发生了指针越界
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

/* 修改电机的实际闭环对象 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    motor->motor_settings.outer_loop_type = outer_loop;
}

// 设置参考值
void DJIMotorSetRef(DJIMotorInstance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
}

// 为所有电机实例计算三环PID,发送控制报文
void DJIMotorControl()
{
    // 直接保存一次指针引用从而减小访存的开销,同样可以提高可读性
    uint8_t group, num; // 电机组号和组内编号
    int16_t set;        // 电机控制CAN发送设定值
    DJIMotorInstance *motor;
    Motor_Control_Setting_s *motor_setting; // 电机控制参数
    Motor_Controller_s *motor_controller;   // 电机控制器
    DJI_Motor_Measure_s *measure;           // 电机测量值
    float pid_measure, pid_ref;             // 电机PID测量值和设定值

    // 遍历所有电机实例,进行串级PID的计算并设置发送报文的值
    for (size_t i = 0; i < idx; ++i)
    { // 减小访存开销,先保存指针引用
        motor = dji_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;
        pid_ref = motor_controller->pid_ref; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改
        if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1; // 设置反转

        // ---- PID 冻结保持(通信中断保护) ----
        // 链路短暂丢帧时, IMU 角度/陀螺反馈被冻结成常数, 但本函数仍以 1kHz 运行:
        // 若继续计算, 速度环会拿冻结反馈持续积分直至 MaxOut 饱和, 恢复瞬间大电流阶跃即超调.
        // 冻结期间直接发送中断前最后一拍电流码: 力矩保持(不掉力)、积分不增长、恢复无冲击.
        if (motor->pid_freeze)
        {
            set = (int16_t)motor->pid_freeze_out;
            if (motor->motor_type == GM6020)
                dbg_yaw_current_ref = (float)set; // [yaw 电流观测] 冻结期间同样记录实际发送电流

            group = motor->sender_group;
            num = motor->message_num;
            sender_assignment[group].tx_buff[2 * num] = (uint8_t)(set >> 8);
            sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)(set & 0x00ff);

            if (motor->stop_flag == MOTOR_STOP)
                memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
            continue;
        }

        // pid_ref会顺次通过被启用的闭环充当数据的载体
        // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
        if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
        {
            if (motor_setting->angle_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_angle_feedback_ptr;
            else
                pid_measure = measure->total_angle; // MOTOR_FEED,对total angle闭环,防止在边界处出现突跃
            // 更新pid_ref进入下一个环
            pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
        }

        // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
        if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor_controller->speed_feedforward_ptr;

            if (motor_setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_speed_feedback_ptr;
            else // MOTOR_FEED
                pid_measure = measure->speed_aps;
            // 更新pid_ref进入下一个环
            pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
        }

        // 计算电流环,目前只要启用了电流环就计算,不管外层闭环是什么,并且电流只有电机自身传感器的反馈
        if (motor_setting->feedforward_flag & CURRENT_FEEDFORWARD)
            pid_ref += *motor_controller->current_feedforward_ptr;
        if (motor_setting->close_loop_type & CURRENT_LOOP)
        {
            pid_ref = PIDCalculate(&motor_controller->current_PID, measure->real_current, pid_ref);
        }

        if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1;

        // 获取最终输出
        set = (int16_t)pid_ref;
         if (motor->motor_type == GM6020)
        {
            // 限幅按实际控制帧类型决定: 电压帧(0x1FF/0x2FF)±30000, 电流帧(0x1FE/0x2FE)±16384
            int16_t gm_cap = (motor->sender_group == 6 || motor->sender_group == 7 ||
                              motor->sender_group == 8 || motor->sender_group == 9)
                                 ? 16384
                                 : 30000;
            dbg_yaw_tx_group = motor->sender_group;                  // [yaw CAN 发送观测] 记录 yaw 所在发送组
            dbg_yaw_tx_cap = (float)gm_cap;                          // [yaw 限幅观测] 当前帧类型对应上限
            dbg_yaw_frame_id = sender_assignment[motor->sender_group].txconf.StdId; // [yaw 帧观测] 实际控制帧 ID
            dbg_yaw_current_ref = pid_ref; // [yaw 电流观测] 限幅前电流指令(float)
            LIMIT_MIN_MAX(set, -gm_cap, gm_cap);
            dbg_yaw_current_ref = (float)set; // [yaw 电流观测] 限幅后最终发送电流指令(int16 set)
            dbg_yaw_current_peak = fabsf(dbg_yaw_current_ref) > dbg_yaw_current_peak
                                       ? fabsf(dbg_yaw_current_ref)
                                       : dbg_yaw_current_peak; // [yaw 电流观测] 逐周期峰值捕获
        }

        // 保存本拍有效输出: 通信中断(pid_freeze)时用它保持最后一拍电流, 力矩不掉
        motor->pid_freeze_out = (float)set;

        // 分组填入发送数据
        group = motor->sender_group;
        num = motor->message_num;
        sender_assignment[group].tx_buff[2 * num] = (uint8_t)(set >> 8);         // 低八位
        sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)(set & 0x00ff); // 高八位

        // 若该电机处于停止状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP)
            memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
    }

    // 遍历flag,检查是否要发送这一帧报文
    for (size_t i = 0; i < 10; ++i)
    {
        if (sender_enable_flag[i])
        {
            uint8_t tx_ok = CANTransmit(&sender_assignment[i], 1);
            // [yaw CAN 发送观测] 只统计 yaw 电机所在发送组的成败
            if (i == (size_t)dbg_yaw_tx_group)
            {
                if (tx_ok)
                    dbg_yaw_can_tx_cnt++;   // 发送成功(帧已进 mailbox)
                else
                    dbg_yaw_can_tx_fail++;  // 发送失败(mailbox 满/bus busy)
            }
        }
    }
}

/**
 * @brief 设置 PID 冻结保持标志(通信中断保护)
 *        freeze=1: DJIMotorControl() 跳过三环计算, 直接发送 pid_freeze_out(中断前最后一拍电流码),
 *                  积分不再累加, 力矩保持不掉力; freeze=0: 恢复正常三环计算.
 *        解除冻结前建议先 DJIMotorResetPidState() 清积分, 避免残留饱和输出.
 */
void DJIMotorSetPidFreeze(DJIMotorInstance *motor, uint8_t freeze)
{
    if (motor == NULL)
        return;
    motor->pid_freeze = freeze ? 1 : 0;
}

/**
 * @brief 复位三环 PID 内部状态(积分 Iout/ITerm、微分历史、上拍输出)
 *        通信恢复后软回接前调用: 清掉断链期间残留的积分, 使恢复第一拍输出只由当前误差决定,
 *        消除"恢复瞬间大电流阶跃"造成的超调.
 */
void DJIMotorResetPidState(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return;

    PIDInstance *pids[3];
    pids[0] = &motor->motor_controller.angle_PID;
    pids[1] = &motor->motor_controller.speed_PID;
    pids[2] = &motor->motor_controller.current_PID;

    for (uint8_t i = 0; i < 3; i++)
    {
        pids[i]->Iout = 0.0f;
        pids[i]->ITerm = 0.0f;
        pids[i]->Last_ITerm = 0.0f;
        pids[i]->Last_Err = 0.0f;
        pids[i]->Last_Output = 0.0f;
        pids[i]->Last_Dout = 0.0f;
        pids[i]->Output = 0.0f;
        pids[i]->Pout = 0.0f;
        pids[i]->Dout = 0.0f;
    }
}
