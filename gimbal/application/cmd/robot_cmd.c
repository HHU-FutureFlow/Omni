// app
#include "robot_def.h"

// Temporary yaw step test. Set to 0 to remove this test behavior.
#define YAW_STEP_TEST_ENABLE 0 // 改动清单B: 关闭云台 yaw 扫描测试(自走), 恢复视觉正常交回控制权
#define YAW_STEP_TEST_ANGLE 90.0f

#if YAW_STEP_TEST_ENABLE
volatile float yaw_test_key_rise;
volatile float yaw_test_target;
static uint8_t yaw_test_last_key_count;
#endif

#include "robot_cmd.h"
// module
#include "remote_control.h"
#if REMOTE_SRC == 2
#include "vt_link.h" // VT02 图传键鼠(0x0304)解析
#endif
#include "ins_task.h"
#include "master_process.h"
#include "sp_protocol.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <stdlib.h>

// 裁判系统真实弹速反馈(m/s), 定义于 referee_task.c, 取值自裁判 0x0207 ShootData.bullet_speed
extern volatile float dbg_bullet_speed;

// VarScope 观测变量: 视觉SP下发 yaw 命令(deg)
volatile float dbg_vision_yaw_cmd = 0.0f;
// VarScope 观测变量: 视觉SP mode(-1离线/NULL, 0待机, 1/2有效跟踪) / 原始yaw(rad)
volatile float dbg_vision_mode = -1.0f;
volatile float dbg_vision_yaw_raw = 0.0f;
// VarScope 观测变量: 视觉SP下发 pitch 原始值(rad) / 按 VISION_PITCH_SIGN 变换后转deg的命令(deg)
volatile float dbg_vision_pitch = 0.0f;
volatile float dbg_vision_pitch_cmd = 0.0f;
// VarScope 帧龄观测: 距上一帧有效视觉SP帧的毫秒数(正常在线 <=25ms, 持续增长=断链/卡帧)
extern volatile uint32_t sp_rx_tick_ms;
extern uint32_t HAL_GetTick(void);
volatile float dbg_vision_frame_age_ms = 0.0f;
// VarScope 实测接收频率桥接: 上位机→云台 SP 帧的实际到达频率 / 帧间隔 / 最坏间隔
//  sp_rx_freq_hz     1s 窗口平均频率(Hz), 直接读这个就是"实际下发频率"
//  sp_rx_dt_ms       相邻有效帧间隔(ms), 抖动/粘帧观察
//  sp_rx_dt_max_ms   窗口内最大帧间隔(ms), 最坏丢帧观察
extern volatile float sp_rx_freq_hz;
extern volatile float sp_rx_dt_ms;
extern volatile float sp_rx_dt_max_ms;
extern volatile uint32_t sp_rx_frame_cnt;
volatile float dbg_vision_rx_freq_hz = 0.0f;
volatile float dbg_vision_rx_dt_ms = 0.0f;
volatile float dbg_vision_rx_dt_max_ms = 0.0f;
volatile uint32_t dbg_vision_rx_frame_cnt = 0;
// VarScope 观测变量: 视觉SP下发 yaw 速度前馈(deg/s, 已按 VISION_YAW_SIGN 取反) / 加速度前馈(rad/s^2, 已取反)
volatile float dbg_vision_yaw_vel = 0.0f;
volatile float dbg_vision_yaw_acc = 0.0f;
// Pitch 速度单位 deg/s，加速度单位 rad/s^2。
volatile float dbg_vision_pitch_vel = 0.0f;
volatile float dbg_vision_pitch_acc = 0.0f;

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

static float LimitPitchTarget(float pitch_target)
{
    if (pitch_target > PITCH_MAX_ANGLE)
        return PITCH_MAX_ANGLE;
    if (pitch_target < PITCH_MIN_ANGLE)
        return PITCH_MIN_ANGLE;
    return pitch_target;
}

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
#if REMOTE_SRC == 2
static RC_ctrl_t *vt_data;              // VT02 图传键鼠数据(VTLinkInit 返回)
static uint8_t vt_estop_last_key_count; // VT02 B 键锁存急停: 按键计数变化即切换急停/恢复
#endif
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
static uint8_t keyboard_shoot_allowed;
static uint8_t keyboard_shoot_last_key_count;
volatile uint8_t keyboard_shoot_fire_active;
#if YAW_STEP_TEST_ENABLE
static void YawStepTestSet(uint8_t keyboard_mode)
{
    uint8_t key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_X];

    yaw_test_key_rise = 0.0f;
    if (keyboard_mode && key_count != yaw_test_last_key_count)
    {
        gimbal_cmd_send.yaw += YAW_STEP_TEST_ANGLE;
        yaw_test_key_rise = 1.0f;
    }

    yaw_test_last_key_count = key_count;
    yaw_test_target = gimbal_cmd_send.yaw;
}
#endif

void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
#if REMOTE_SRC == 2
    // VT02 图传串口: 手册标 921600, 实测 115200 8N1, 故在启用 VT02 时把 USART6 重新初始化为 115200
    huart6.Init.BaudRate = 115200;
    if (HAL_UART_Init(&huart6) != HAL_OK)
        LOGERROR("[CMD] USART6 re-init to 115200 for VT02 failed");
    vt_data = VTLinkInit(&huart6); // VT02 键鼠帧(0x0304), 只提供鼠标/键盘, 无拨杆和开关
    rc_data = vt_data;
#elif REMOTE_SRC == 1
    rc_data = RemoteDataInit(&huart6);   // 图传链路(VT13/VT03)数据帧, huart6 921600 8N1
#else
    rc_data = RemoteControlInit(&huart3); // SBUS, 需反相器(自研板 dbus 协议串口)
#endif
    // vision_recv_data = VisionInit(&huart1); // 已停用(改动清单C): 旧VCP协议停用, USB由SP协议(sp_protocol)独占; vision_recv_data保持NULL仅供旧分支兼容

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch =
        (PITCH_MAX_ANGLE + PITCH_MIN_ANGLE) * 0.5f;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }
#if REMOTE_SRC == 1
    else if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
#endif

    // 云台参数,确定云台控制数据
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],视觉模式
    {
        // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // ...
    }
    // 左侧开关状态为[下],纯遥控器拨杆控制(视觉模式左[中]已由VisionAimSet独占, 此处不再引用vision_recv_data避免空指针)
    if (switch_is_down(rc_data[TEMP].rc.switch_left))
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        if (abs(rc_data[TEMP].rc.rocker_l_) > 20) // 左摇杆水平中位死区: 残留绝对值超过20才累加yaw,消除中位漂移
            gimbal_cmd_send.yaw -= 0.001f * (float)rc_data[TEMP].rc.rocker_l_; // 遥控yaw方向取反: 左摇杆水平推杆方向需与云台实际转向一致
        gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
    }
    // 云台软件限位

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vx = 30.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
    chassis_cmd_send.vy = 30.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1数值方向

    // 发射参数
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
        ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
    else
        ; // 弹舱舵机控制,待添加servo_motor模块,关闭

    // 摩擦轮控制,拨轮向上打为负,向下为正
    if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
        shoot_cmd_send.friction_mode = FRICTION_ON;
    else
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    if (rc_data[TEMP].rc.dial < -500)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 16;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    uint8_t key_count;
    float keyboard_speed;

    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?7
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }
#if REMOTE_SRC == 1
    else if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
#endif
    gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 3; 
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 3;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关小陀螺
    {
    case 0:
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        break;
    default:
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_G]; // 切换发弹许可模式，上电后默认关闭发弹，按G后解锁发弹。

    keyboard_speed = KEYBOARD_CHASSIS_BASE_SPEED *
                     (float)chassis_cmd_send.chassis_speed_buff * 0.01f;
    chassis_cmd_send.cap_discharge = rc_data[TEMP].key[KEY_PRESS].shift ? 1U : 0U;
    if (chassis_cmd_send.cap_discharge)
        keyboard_speed *= KEYBOARD_SHIFT_SPEED_SCALE;

    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].d * keyboard_speed -
                          rc_data[TEMP].key[KEY_PRESS].a * keyboard_speed;
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].w * keyboard_speed -
                          rc_data[TEMP].key[KEY_PRESS].s * keyboard_speed;

    if (key_count != keyboard_shoot_last_key_count)
        keyboard_shoot_allowed = !keyboard_shoot_allowed;
    keyboard_shoot_last_key_count = key_count;

    keyboard_shoot_fire_active = 0;
    if (!keyboard_shoot_allowed)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else if (rc_data[TEMP].mouse.press_l)
    {
        // The left mouse button reuses the friction-wheel start action and adds feeding.
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 8;
        keyboard_shoot_fire_active = 1;
    }
    else
    {
        // F controls pre-spin; feeding is only enabled by the left mouse button.
        shoot_cmd_send.shoot_mode = shoot_cmd_send.friction_mode == FRICTION_ON
                                         ? SHOOT_ON
                                         : SHOOT_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/**
 * @brief 左开关[中]视觉自瞄(改动清单C-绝对角直导). 视觉端(tongjiceshi)经 SP 下发
 *        yaw/pitch 为【世界系绝对角度】(含目标角与机械偏差补偿, 视觉端已用云台四元数
 *        旋转融合当前姿态), 故直接作为云台/底盘目标下发, 禁止再叠加自身 INS 基准
 *        (绝对角 + INS 会双倍偏). 符号仍在消费口取反(见 VISION_YAW_SIGN).
 *        yaw 得到云台绝对目标后经 CAN1 0x350 发底盘板执行(底盘 yaw 环跟随该角度);
 *        pitch 云台板本地闭环(经 gimbal_cmd_send.pitch 送至云台角度环).
 *        gimbal_mode 仅由右开关决定(GYRO/FREE), 视觉 mode 仅由左开关[中]门控, 两路不可混淆.
 */
static void VisionAimSet(void)
{
    const SP_VisionToGimbal_t *rx_sp = SPProtocolGetRecv();

    // VarScope 门控观测: 先记录 mode 与原始 yaw, 再走分支, 便于定位视觉"能收到但云台不动"
    dbg_vision_mode = (rx_sp == NULL) ? -1.0f : (float)rx_sp->mode;
    dbg_vision_yaw_raw = (rx_sp == NULL) ? 0.0f : rx_sp->yaw;
    // VarScope 帧龄观测: 距上一帧有效视觉帧的毫秒数(HAL_GetTick - 帧到达时刻)
    dbg_vision_frame_age_ms = (float)(HAL_GetTick() - sp_rx_tick_ms);

    // 待机、离线或非法模式保持上一角度，但不得沿用旧发射命令。
    if (!rx_sp || !SPProtocolIsOnline() || (rx_sp->mode != 1 && rx_sp->mode != 2))
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        return;
    }

    // mode==1(控制云台不开火) / mode==2(控制云台且开火): 云台均跟随视觉目标.
    // 开火完全由上位机(视觉端) mode 决定, 不再由遥控器拨轮触发:
    //   mode==1: 云台跟随 + 显式停射击(摩擦轮/拨弹全关);
    //   mode==2: 云台跟随 + 开火(摩擦轮预转 + 拨弹连发, 射频 8 发/s);
    //   拨轮 dial 不再参与本分支(开火权移交上位机), 急停仍由 EmergencyHandler 保留.
    // 桌面版的 yaw 角度方向和速度、加速度方向分别定义。
    static const float VISION_YAW_SIGN = -1.0f;
    static const float VISION_PITCH_SIGN = 1.0f;
    // yaw 角度命令符号: 由 -1(取反) 翻为 +1(不取反).
    //   仅作用于 gimbal_cmd_send.yaw 角度项; yaw_vel/yaw_acc 前馈仍用 VISION_YAW_SIGN,
    //   不随本次改动翻转, 避免影响已标定的前馈方向.
    static const float VISION_YAW_ANGLE_SIGN = 1.0f;

    // yaw: 绝对目标(rad -> deg)直接下发, 由底盘板执行; 视觉已含当前姿态融合, 不再叠 INS
    gimbal_cmd_send.yaw = VISION_YAW_ANGLE_SIGN * rx_sp->yaw * RAD_2_DEGREE;
    dbg_vision_yaw_cmd = VISION_YAW_ANGLE_SIGN * rx_sp->yaw * RAD_2_DEGREE; // VarScope: 视觉SP下发yaw命令(deg)
   
    gimbal_cmd_send.yaw_vel = VISION_YAW_SIGN * rx_sp->yaw_vel * RAD_2_DEGREE;
    // yaw 加速度前馈: 视觉下发(rad/s^2) 原样透传, 经 0x350 送底盘电流前馈(K_ACC_YAW 待标定)
    gimbal_cmd_send.yaw_acc = VISION_YAW_SIGN * rx_sp->yaw_acc;
    // VarScope: 记录实际下发的前馈量(与 gimbal_cmd_send 同源, 便于与底盘侧 dbg_yaw_ff_v_ref/dbg_yaw_ff_acc 对齐)
    dbg_vision_yaw_vel = gimbal_cmd_send.yaw_vel; // deg/s(已取反)
    dbg_vision_yaw_acc = gimbal_cmd_send.yaw_acc; // rad/s^2(已取反)
    // pitch: 绝对目标(rad -> deg)直接下发, ; 不再叠 INS.Pitch
    //        软件限幅由云台 app(gyro_fdb PITCH)统一处理; 方向按 VISION_PITCH_SIGN(当前 +1, 不取反)
    gimbal_cmd_send.pitch = VISION_PITCH_SIGN * rx_sp->pitch * RAD_2_DEGREE;
    // 与 pitch_gyro_deg 一致，速度从 rad/s 转为 deg/s。
    gimbal_cmd_send.pitch_vel = VISION_PITCH_SIGN * rx_sp->pitch_vel * RAD_2_DEGREE; 
    // pitch 加速度前馈: 视觉下发(rad/s^2) 原样透传, 由 gimbal app 乘 PITCH_FF_ACC_GAIN 并
    //   门控/限幅后注入末端电流前馈(CURRENT_FEEDFORWARD), 同样不做 rad->deg.
    gimbal_cmd_send.pitch_acc = VISION_PITCH_SIGN * rx_sp->pitch_acc; // rad/s^2, 供末端电流前馈
    // VarScope: 记录实际下发的 pitch 前馈量(与 gimbal_cmd_send 同源, 便于与云台侧
    //   dbg_pitch_ff_v_ref/dbg_pitch_ff_acc/dbg_pitch_speed_ff 对照).
    dbg_vision_pitch_vel = gimbal_cmd_send.pitch_vel; // deg/s(已含 VISION_PITCH_SIGN)
    dbg_vision_pitch_acc = gimbal_cmd_send.pitch_acc; // rad/s^2(已含 VISION_PITCH_SIGN)
    dbg_vision_pitch = rx_sp->pitch;                                                       // VarScope: 视觉SP下发pitch原始值(rad)
    dbg_vision_pitch_cmd = VISION_PITCH_SIGN * rx_sp->pitch * RAD_2_DEGREE;                // VarScope: 视觉SP下发pitch命令(deg)

    // 开火与否由上机位 mode 决定:
    if (rx_sp->mode == 2)
    {
        // 视觉端已判定可开火(tracking 且 plan.fire): 摩擦轮预转 + 拨弹连发
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 8;
        shoot_cmd_send.bullet_speed = SMALL_AMU_30; // 自瞄固定 18m/s 弹速档(摩擦轮 FRICTION_SPEED_REF_18 = 20000 deg/s)
    }
    else
    {
        // mode==1: 云台跟随但显式停射击, 杜绝旧指令残留连发
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/** @brief 软停机: 将云台/底盘/发射全部置零力并停发射, 不改变 robot_state. */
static void SoftStop(void)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    gimbal_cmd_send.yaw_vel = gimbal_cmd_send.yaw_acc = 0.0f;
    gimbal_cmd_send.pitch_vel = gimbal_cmd_send.pitch_acc = 0.0f;
    chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
}

/** @brief 遥控失联或拨轮急停后锁定输出，按当前遥控源的恢复方式解除。 */
static void EmergencyHandler()
{
#if REMOTE_SRC == 2
    // VT02 无拨杆/开关/拨轮: 链路失联只软停机(零力+停发射)不锁存急停, 链路恢复自动可操控;
    // B 键在 RobotCMDTask 中翻转 robot_state 实现手动急停/恢复.
    uint8_t online = VTLinkIsOnline();
    if (!online || robot_state == ROBOT_STOP)
    {
        SoftStop();
        return;
    }
#else
    uint8_t resume;
    uint8_t online;
#if REMOTE_SRC == 1
    static uint8_t last_pause;
    resume = rc_data[TEMP].rc.pause && !last_pause;
    last_pause = rc_data[TEMP].rc.pause;
    online = RemoteDataIsOnline();
#else
    resume = switch_is_up(rc_data[TEMP].rc.switch_right);
    online = RemoteControlIsOnline();
#endif
    // 急停和失联优先，恢复按键不能覆盖同一周期的停机请求。
    if (!online || rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP)
    {
        if (robot_state != ROBOT_STOP)
            LOGERROR("[CMD] emergency stop!");
        robot_state = ROBOT_STOP;
        SoftStop();
        if (online && rc_data[TEMP].rc.dial <= 300 && resume)
        {
            robot_state = ROBOT_READY;
            // 仅保留遥控档原有的许可，恢复当拍摩擦轮和拨弹仍为停止。
            if (switch_is_down(rc_data[TEMP].rc.switch_left))
                shoot_cmd_send.shoot_mode = SHOOT_ON;
            LOGINFO("[CMD] reinstate, robot ready");
        }
        return;
    }
#if REMOTE_SRC == 0
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        if (switch_is_down(rc_data[TEMP].rc.switch_left))
            shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
#endif
#endif
}

/**
 * @brief 判断当前是否处于视觉自瞄模式:
 *        1) 左侧开关[中] -> 视觉自瞄(SBUS/图传链路);
 *        2) 键鼠模式下(左开关[上])按住鼠标右键 -> 临时切入视觉自瞄;
 *        3) VT02: 无拨杆/开关, 链路在线即键鼠模式, 按住鼠标右键即视觉模式.
 *        与 SPProtocolSetMode 上报共用同一判据, 保证云台与视觉端握手一致.
 */
static uint8_t IsVisionMode(void)
{
#if REMOTE_SRC == 2
    return VTLinkIsOnline() && rc_data[TEMP].mouse.press_r;
#else
    if (switch_is_mid(rc_data[TEMP].rc.switch_left))
        return 1;
    if (switch_is_up(rc_data[TEMP].rc.switch_left) && rc_data[TEMP].mouse.press_r)
        return 1;
    return 0;
#endif
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    chassis_cmd_send.cap_discharge = 0U;
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 每拍清空前馈，只有本拍有效的视觉指令可写入新值。
    gimbal_cmd_send.yaw_vel = gimbal_cmd_send.yaw_acc = 0.0f;
    gimbal_cmd_send.pitch_vel = gimbal_cmd_send.pitch_acc = 0.0f;
    dbg_vision_yaw_vel = dbg_vision_yaw_acc = 0.0f;
    dbg_vision_pitch_vel = dbg_vision_pitch_acc = 0.0f;
    // 根据遥控源的档位选择控制模式
#if REMOTE_SRC == 2
    // VT02: B 键计数变化切换急停/恢复;
    // 按住鼠标右键临时切入视觉自瞄(IsVisionMode);
    // 链路离线(无任何合法帧)时全部置零力并停发射, 不沿用上一帧指令;
    // 此处仅软停机不锁存急停, 链路恢复后由 EmergencyHandler 放行自动回到可操控.
    if (!VTLinkIsOnline())
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.vx = 0.0f;
        chassis_cmd_send.vy = 0.0f;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else
    {
        if (rc_data[TEMP].key_count[KEY_PRESS][Key_B] != vt_estop_last_key_count)
            robot_state = robot_state == ROBOT_STOP ? ROBOT_READY : ROBOT_STOP;
        vt_estop_last_key_count = rc_data[TEMP].key_count[KEY_PRESS][Key_B];

        if (robot_state != ROBOT_STOP)
        {
            chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
            // 键鼠始终生效(底盘WASD/按键设置); 按住右键时再由视觉接管云台与开火
            MouseKeySet();
            if (IsVisionMode())
                VisionAimSet();
        }
    }
#else
    if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
        RemoteControlSet();
    else if (IsVisionMode()) // 视觉自瞄: 左开关[中], 或键鼠档(左[上])按住鼠标右键
    {
#if REMOTE_SRC == 1
        gimbal_cmd_send.gimbal_mode = switch_is_mid(rc_data[TEMP].rc.switch_right)
                                          ? GIMBAL_FREE_MODE : GIMBAL_GYRO_MODE;
#endif
        // 键鼠档(左[上])按住右键临时视觉: 先走键鼠(底盘WASD/按键设置), 再由视觉接管云台与开火
        if (switch_is_up(rc_data[TEMP].rc.switch_left))
            MouseKeySet();
        VisionAimSet();
    }
    else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
        MouseKeySet();
    else
        robot_state = ROBOT_STOP;
#endif // REMOTE_SRC == 2

#if YAW_STEP_TEST_ENABLE
    YawStepTestSet(switch_is_up(rc_data[TEMP].rc.switch_left));
#endif

    gimbal_cmd_send.pitch = LimitPitchTarget(gimbal_cmd_send.pitch);

    EmergencyHandler();
    if (robot_state != ROBOT_READY || chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE)
        chassis_cmd_send.cap_discharge = 0U;

    // SP 协议上报模式: 视觉自瞄(左开关[中], 或键鼠档按住右键, 或 VT02 在线且按住右键)时上报 1
    SPProtocolSetMode(IsVisionMode() ? 1 : 0);

    // VarScope 桥接: 实测接收频率(无条件刷新, 与左开关档位无关, 便于任意模式下观测链路)
    dbg_vision_rx_freq_hz = sp_rx_freq_hz;
    dbg_vision_rx_dt_ms = sp_rx_dt_ms;
    dbg_vision_rx_dt_max_ms = sp_rx_dt_max_ms;
    dbg_vision_rx_frame_cnt = sp_rx_frame_cnt;
    // 弹速上报: 裁判系统已反馈真实弹速(>0.5 m/s)时上报真实值, 否则维持占位 15
    if (dbg_bullet_speed > 0.5f)
        SPProtocolSetBullet(dbg_bullet_speed, 0);
    else
        SPProtocolSetBullet(15.0f, 0);

    // 底盘整车速度上报(枪口系): 底盘板四轮正解 -> 板间透传 real_vx/real_vy[mm/s] + real_wz[deg/s]
    // -> 这里换算成 m/s、rad/s 后交给 SP 帧, 供视觉做车体运动补偿; 板间未通时全为 0(视觉按车体静止处理)
    SPProtocolSetChassisSpeed((float)chassis_fetch_data.real_vx * 0.001f,
                              (float)chassis_fetch_data.real_vy * 0.001f,
                              (float)chassis_fetch_data.real_wz * 0.01745329252f);

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}