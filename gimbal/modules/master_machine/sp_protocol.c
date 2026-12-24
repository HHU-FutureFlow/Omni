/**
 ******************************************************************************
 * @file    sp_protocol.c
 * @author  HNU YueLu EC
 * @brief   同济视觉 SP 协议串口模块实现(经 MicroUSB 虚拟串口 VCP)
 *          按《FF步兵SP自瞄移植改动清单》从 HDRM 移植到 FF-s-Framework 云台板
 * @attention
 *  - 帧结构/CRC16 与视觉端 tongjiceshi io::Gimbal 完全对齐(帧头'S''P'+crc16)
 *  - 接收在 USB 中断上下文(CDC_Receive_FS)触发, 回调内完成找帧头/凑帧/校验,
 *    避免数据被下一包覆盖; 帧可能被拆包/粘包, 采用逐字节状态机
 *  - 数据源由 HDRM 的 QEKF_INS 改为 FF 的 INS(ins_task.h 已开放 extern),
 *    反馈源全部来自云台 C 板; pitch 使用 INS.Pitch(FF 角度环反馈同源, 区别于
 *    HDRM 的 Roll 安装适配)
 ******************************************************************************
 */
#include "sp_protocol.h"

#include "bsp_usb.h"
#include "bsp_log.h"
#include "daemon.h"
#include "ins_task.h"

/* ==================== 反馈上报方向符号 ==================== */
/* yaw: 视觉坐标系与云台 yaw 同向, 上报保持原值不翻转(实车已验证 yaw 正常, 勿动) */
#define SP_FB_YAW_SIGN (1.0f)
/* pitch: 按实测需要翻转 */
#define SP_FB_PITCH_SIGN (-1.0f)
/* pitch 角速度单独一个符号: 轴与"云台 pitch"对齐后, 方向应直接与本地 pitch 速度环同源
 * (本地 other_speed_feedback_ptr = Gyro[0], 见 gimbal.c:209), 故默认同向 +1 */
#define SP_FB_PITCH_VEL_SIGN (1.0f)
/* 四元数与 pitch 上报方向对齐:
 * 视觉侧姿态角不是取 tx.yaw/tx.pitch, 而是由 q 重建旋转矩阵后取
 *   gimbal_yaw   = atan2(R(1,0), R(0,0))
 *   gimbal_pitch = atan2(-R(2,0), hypot(R(0,0), R(1,0)))
 * 因此把 q_rel 的 x、y 分量取负(w 与 z 不变): 该变换下 R(0,0)、R(1,0) 不变(yaw 保持原样),
 * 而 R(2,0) 取反(视觉 pitch 反号), 与 tx.pitch = SP_FB_PITCH_SIGN * rel_pitch 保持一致。
 * 置 0 则恢复 q_rel 原样直传(此前视觉 pitch 反向漂的状态) */
#define SP_FB_QUAT_PITCH_FLIP (1)

/* ============================ CRC16(与视觉端一致) ============================ */
/* CRC16/MODBUS 查表法: init=0xffff, 字节流小端存放, 计算范围不含 crc16 字段 */
static const uint16_t SP_CRC16_TABLE[256] = {
  0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
  0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
  0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
  0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
  0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
  0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
  0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
  0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
  0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
  0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
  0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
  0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
  0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
  0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
  0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
  0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
  0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
  0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
  0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
  0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
  0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
  0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

static uint16_t SPGetCRC16(const uint8_t *data, uint32_t len)
{
    uint16_t crc16 = 0xffff;
    uint8_t byte, i;
    while (len--)
    {
        byte = *data++;
        i = (uint8_t)((crc16 ^ byte) & 0x00ff);
        crc16 = (uint16_t)((crc16 >> 8) ^ SP_CRC16_TABLE[i]);
    }
    return crc16;
}

/* 视觉端校验: 帧内 crc16 小端存放(低字节在前) */
static uint8_t SPCheckCRC16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = (uint16_t)((data[len - 1] << 8) | data[len - 2]);
    return SPGetCRC16(data, len - 2) == crc;
}

/* ============================ 发送(GimbalToVision) ============================ */
static uint8_t sp_send_mode = 0;       // 上报模式
static float sp_bullet_speed = 15.0f;  // 弹速 m/s
static uint16_t sp_bullet_count = 0;   // 累计发弹数

/* 底盘整车速度上报值(枪口系, 由底盘板四轮正解 real_vx/real_vy/real_wz 换算而来):
 *  - sp_chassis_vx [m/s] +枪口朝前, sp_chassis_vy [m/s] +向左, sp_chassis_wz [rad/s] +逆时针
 *  - 底盘板未上电/板间断链时保持 0, 视觉端按"车体未动"处理, 不影响弹道解算本身 */
static float sp_chassis_vx = 0.0f;
static float sp_chassis_vy = 0.0f;
static float sp_chassis_wz = 0.0f;

/* ===== 速度上报观测变量(VarScope / CLion Watches, 纯观测) =====
 * 判读: 架空枪口系前推, vx 应为正且与实际速度量级一致; 原地逆时针旋转 wz 为正;
 *       底盘未上电时三个都为 0 => 板间速度链路没通(先看 chassis_fetch_data.real_* 侧) */
volatile float dbg_sp_chassis_vx = 0.0f;
volatile float dbg_sp_chassis_vy = 0.0f;
volatile float dbg_sp_chassis_wz = 0.0f;

void SPProtocolSetMode(uint8_t mode) { sp_send_mode = mode; }
void SPProtocolSetBullet(float speed, uint16_t count)
{
    sp_bullet_speed = speed;
    sp_bullet_count = count;
}

void SPProtocolSetChassisSpeed(float vx, float vy, float wz)
{
    sp_chassis_vx = vx;
    sp_chassis_vy = vy;
    sp_chassis_wz = wz;
    dbg_sp_chassis_vx = vx; // VarScope: 本板最终上报值(m/s)
    dbg_sp_chassis_vy = vy;
    dbg_sp_chassis_wz = wz;
}

void SPProtocolSend(void)
{
    static SP_GimbalToVision_t tx;
    tx.head[0] = 'S';
    tx.head[1] = 'P';
    tx.mode = sp_send_mode;

    /* 四元数零位锚定: 上传相对上电零位的 q_rel = q0^-1 * q,
     * 消除上电初始姿态固定偏角(INS 初始 Yaw=0, 但 Pitch/Roll 由重力对齐可能非零).
     * 仅修正上传数据, 不影响电机控制闭环(gimbal.c 仍用 INS.q 绝对姿态) */
    {
        float q0[4];
        float q0i[4];
        float q_rel[4];
        for (uint8_t i = 0; i < 4; ++i)
            q0[i] = dbg_ins_zero_q[i];
        q0i[0] = q0[0]; q0i[1] = -q0[1]; q0i[2] = -q0[2]; q0i[3] = -q0[3];
        q_rel[0] = q0i[0] * INS.q[0] - q0i[1] * INS.q[1] - q0i[2] * INS.q[2] - q0i[3] * INS.q[3];
        q_rel[1] = q0i[0] * INS.q[1] + q0i[1] * INS.q[0] + q0i[2] * INS.q[3] - q0i[3] * INS.q[2];
        q_rel[2] = q0i[0] * INS.q[2] - q0i[1] * INS.q[3] + q0i[2] * INS.q[0] + q0i[3] * INS.q[1];
        q_rel[3] = q0i[0] * INS.q[3] + q0i[1] * INS.q[2] - q0i[2] * INS.q[1] + q0i[3] * INS.q[0];
        tx.q[0] = q_rel[0];
#if SP_FB_QUAT_PITCH_FLIP
        /* 视觉 pitch 反号、yaw 保持: 仅 x/y 分量取负(见文件头 SP_FB_QUAT_PITCH_FLIP 说明) */
        tx.q[1] = -q_rel[1];
        tx.q[2] = -q_rel[2];
#else
        tx.q[1] = q_rel[1];
        tx.q[2] = q_rel[2];
#endif
        tx.q[3] = q_rel[3];

        /* 欧拉角与 q_rel 保持一致(从相对四元数解算, 度→弧度);
         * 角速度仍取已扣除零偏的 INS.Gyro(驱动层 BMI088_Read 已减 GyroOffset) */
        float rel_yaw, rel_pitch, rel_roll;
        QuaternionToEularAngle(q_rel, &rel_yaw, &rel_pitch, &rel_roll);
        tx.yaw = SP_FB_YAW_SIGN * rel_yaw * 0.01745329252f;
        tx.pitch = SP_FB_PITCH_SIGN * rel_pitch * 0.01745329252f;
    }
    tx.yaw_vel = SP_FB_YAW_SIGN * INS.Gyro[2];
    /* pitch 角速度: 与本地 pitch 速度环同轴同源(Gyro[0]), 原实现取 Gyro[1] 是取错了轴 */
    tx.pitch_vel = SP_FB_PITCH_VEL_SIGN * INS.Gyro[0];

    tx.bullet_speed = sp_bullet_speed;
    tx.bullet_count = sp_bullet_count;
    tx.vx = sp_chassis_vx;
    tx.vy = sp_chassis_vy;
    tx.wz = sp_chassis_wz;

    tx.crc16 = SPGetCRC16((uint8_t *)&tx, sizeof(tx) - sizeof(tx.crc16));
    USBTransmit((uint8_t *)&tx, sizeof(tx));
}

/* ============================ 接收(VisionToGimbal) ============================ */
static SP_VisionToGimbal_t sp_rx;      // 校验通过后更新的最新一帧
static uint8_t sp_rx_valid = 0;        // 是否已收到过有效帧
static DaemonInstance *sp_daemon;      // 视觉离线检测
static uint8_t *sp_usb_rx_buff_src;    // USB 接收缓冲指针(USBInit 返回)

static uint8_t sp_rx_buff[sizeof(SP_VisionToGimbal_t)]; // 帧拼装缓冲
static uint16_t sp_rx_idx = 0;                          // 已拼装字节数

/* ===== VarScope 帧时间戳观测变量(纯观测, 不影响控制逻辑) =====
 * 用途: 在 CLion Watches / VarScope 直接看视觉 SP 下发帧是否断链/卡帧
 *  - sp_rx_tick_ms:    最近一帧有效帧到达时刻(HAL SysTick, 1ms)
 *  - sp_rx_frame_cnt:  有效帧累计计数, 持续增长=有新帧; 停住=断链
 *  - sp_rx_crc_err_cnt: CRC 校验失败计数, 持续增长=链路错帧/卡帧 */
extern uint32_t HAL_GetTick(void);
volatile uint32_t sp_rx_tick_ms    = 0;
volatile uint32_t sp_rx_frame_cnt  = 0;
volatile uint32_t sp_rx_crc_err_cnt = 0;

/* ===== 实测接收频率观测(纯观测, 不影响控制逻辑) =====
 *  - sp_rx_freq_hz: 1s 滑动窗口平均接收频率(Hz), 最直观的"上位机实际下发频率"
 *  - sp_rx_dt_ms:   相邻两帧有效帧的间隔(ms), 瞬时值, 抖动用来看断帧/粘帧
 *  - sp_rx_dt_max_ms: 自上次清零以来最大帧间隔, 用来看最坏丢帧
 * 说明: HAL_GetTick 为 1ms 精度, 帧率 <=500Hz(间隔>=2ms)时读数可信;
 *       若上位机跑到 1kHz 级别, 1ms 量化误差会偏大, 需改用 DWT 计时 */
volatile float sp_rx_freq_hz    = 0.0f;
volatile float sp_rx_dt_ms      = 0.0f;
volatile float sp_rx_dt_max_ms  = 0.0f;
static uint32_t sp_rx_last_tick = 0;      // 上一帧到达时刻
static uint32_t sp_rx_win_start_tick = 0; // 统计窗口起点
static uint32_t sp_rx_win_cnt = 0;        // 窗口内有效帧数

/* USB 中断上下文调用: 逐字节找 'S','P' 帧头, 凑满整帧后校验 */
static void SPParseVision(uint16_t recv_len)
{
    uint8_t *src = sp_usb_rx_buff_src;
    uint16_t i, j;
    for (i = 0; i < recv_len; i++)
    {
        uint8_t b = src[i];
        if (sp_rx_idx < 2)
        {
            /* 找帧头 */
            if (sp_rx_idx == 0)
            {
                if (b == 'S') sp_rx_buff[0] = b, sp_rx_idx = 1;
            }
            else /* sp_rx_idx == 1 */
            {
                if (b == 'P') sp_rx_buff[1] = b, sp_rx_idx = 2;
                else          sp_rx_idx = 0; /* 重新找头 */
            }
        }
        else
        {
            sp_rx_buff[sp_rx_idx++] = b;
            if (sp_rx_idx == sizeof(sp_rx_buff))
            {
                sp_rx_idx = 0;
                if (SPCheckCRC16(sp_rx_buff, sizeof(sp_rx_buff)))
                {
                    /* 校验通过, 更新最新帧(小端机器上 packed 结构字节序天然一致) */
                    for (j = 0; j < sizeof(sp_rx); j++)
                        ((uint8_t *)&sp_rx)[j] = sp_rx_buff[j];
                    sp_rx_valid = 1;

                    /* ---- 实测接收频率统计(中断上下文, 纯观测) ---- */
                    {
                        uint32_t now = HAL_GetTick();
                        if (sp_rx_last_tick != 0u)
                        {
                            float dt = (float)(now - sp_rx_last_tick);
                            sp_rx_dt_ms = dt;
                            if (dt > sp_rx_dt_max_ms)
                                sp_rx_dt_max_ms = dt;
                        }
                        sp_rx_last_tick = now;
                        sp_rx_tick_ms = now;  /* VarScope: 记录本帧到达时刻 */
                        sp_rx_frame_cnt++;    /* VarScope: 有效帧计数 */

                        /* 1s 窗口平均频率: 窗口满才更新, 避免半窗读数偏低 */
                        if (sp_rx_win_start_tick == 0u)
                        {
                            sp_rx_win_start_tick = now;
                            sp_rx_win_cnt = 0;
                        }
                        sp_rx_win_cnt++;
                        {
                            uint32_t win = now - sp_rx_win_start_tick;
                            if (win >= 1000u)
                            {
                                sp_rx_freq_hz = (float)sp_rx_win_cnt * 1000.0f / (float)win;
                                sp_rx_win_start_tick = now;
                                sp_rx_win_cnt = 0;
                                sp_rx_dt_max_ms = sp_rx_dt_ms; /* 窗口滚动后重置最大值 */
                            }
                        }
                    }
                    DaemonReload(sp_daemon);
                }
                else
                {
                    sp_rx_crc_err_cnt++; /* VarScope: CRC 失败帧计数 */
                }
            }
        }
    }
}

const SP_VisionToGimbal_t *SPProtocolGetRecv(void)
{
    return sp_rx_valid ? &sp_rx : NULL;
}

/* 视觉在线状态查询: 距上次有效帧 25ms 内(sp_daemon reload_count=5, 由 DaemonTask 递减)视为在线,
 * 供消费口(VisionAimSet)在视觉掉线后停止按旧帧增量累加.
 * Init 前 sp_daemon 为空指针时保守按"离线"处理, 避免异常时序下消费旧增量导致云台漂移. */
uint8_t SPProtocolIsOnline(void)
{
    return (sp_daemon != NULL) && DaemonIsOnline(sp_daemon);
}

void SPProtocolInit(void)
{
    USB_Init_Config_s conf = {.rx_cbk = SPParseVision};
    sp_usb_rx_buff_src = USBInit(conf); // 获取接收缓冲指针(USBInit 返回 UserRxBufferFS)

    Daemon_Init_Config_s daemon_conf = {
        .callback = NULL,      // USB 接收为硬件自动连续, 无需离线重启
        .owner_id = NULL,
        .reload_count = 5,     // 5ms * 5 = 25ms 未收到有效帧判离线(由 DaemonTask 检查)
    };
    sp_daemon = DaemonRegister(&daemon_conf);
    LOGINFO("[SP] SP protocol init success");
}
