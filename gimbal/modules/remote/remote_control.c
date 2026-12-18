#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#define REMOTE_CONTROL_FRAME_SIZE 18u // 遥控器接收的buffer大小

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

// 图传链路(VT13/VT03)数据帧实例, 独立于 SBUS, 单例
static USARTInstance *remote_data_usart_instance;
static DaemonInstance *remote_data_daemon_instance;
static uint8_t remote_data_init_flag = 0;

// fn_1/fn_2/trigger 上升沿锁存, 默认底盘脱离(右开关中)
static uint8_t remote_data_last_fn_1 = 0;
static uint8_t remote_data_last_fn_2 = 0;
static uint8_t remote_data_last_trigger = 0;
static uint8_t remote_data_right_switch = RC_SW_MID;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
static void RectifyRCjoystick()
{
    for (uint8_t i = 0; i < 5; ++i)
        if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > 660)
            *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;
}

/**
 * @brief 按键上升沿检测 + 保存上一次数据, SBUS 与图传数据帧共用
 *
 * @note 读取 rc_ctrl[TEMP] 的按键/组合键, 与 rc_ctrl[LAST] 比较检测上升沿,
 *       递增 key_count, 最后把 TEMP 整体拷贝到 LAST。
 */
static void RemoteKeyProcess(void)
{
    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      // 当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static void sbus_to_rc(const uint8_t *sbus_buf)
{
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    RectifyRCjoystick();
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = -(sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    *(uint16_t *)&rc_ctrl[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    RemoteKeyProcess(); // 按键上升沿计数 + 保存上一次数据
}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    DaemonReload(rc_daemon_instance);         // 先喂狗
    sbus_to_rc(rc_usart_instance->recv_buff); // 进行协议解析
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}

/* ================== 远程数据帧(CRC16-CCITT)解析 ==================
 * 与 SBUS 不同, 该帧带帧头 + CRC16 校验, 长度 21 字节。
 * CRC 采用 CRC-CCITT(poly 0x1021, LSB-first 0x8408, init 0xFFFF),
 * 与 algorithm/crc16.c 的 Modbus(poly 0xA001) 不同, 故独立实现。
 */
static uint8_t remote_data_crc_tab_init = 0;
static uint16_t remote_data_crc_tab[256];

static void RemoteDataInitCRCTab(void)
{
    uint16_t i, j, crc;
    for (i = 0; i < 256; ++i)
    {
        crc = i;
        for (j = 0; j < 8; ++j)
        {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0x8408; // CRC-CCITT 反向多项式
            else
                crc >>= 1;
        }
        remote_data_crc_tab[i] = crc;
    }
    remote_data_crc_tab_init = 1;
}

uint16_t RemoteDataCRC16(const uint8_t *p_msg, uint16_t len, uint16_t init)
{
    uint16_t crc = init;
    if (!remote_data_crc_tab_init)
        RemoteDataInitCRCTab();
    if (p_msg == NULL)
        return 0xFFFF;
    while (len--)
        crc = (uint16_t)(crc >> 8) ^ remote_data_crc_tab[(crc ^ (uint16_t)*p_msg++) & 0x00FF];
    return crc;
}

uint8_t RemoteDataVerifyCRC16(const uint8_t *p_msg, uint16_t len)
{
    uint16_t expected;
    if (p_msg == NULL || len <= 2)
        return 0;
    expected = RemoteDataCRC16(p_msg, len - 2, 0xFFFF);
    // 帧内 crc16 小端存储: 低字节在前
    return (uint8_t)(expected & 0xFF) == p_msg[len - 2] &&
           (uint8_t)((expected >> 8) & 0xFF) == p_msg[len - 1];
}

/**
 * @brief 解析一帧远程数据帧(带 CRC16)到 RC_ctrl_t
 * @param frame 完整一帧(21 字节)的接收 buffer
 * @param out   解析结果输出, 复用 SBUS 的 RC_ctrl_t
 * @return 1 帧头+CRC 校验通过并完成解析; 0 校验失败
 *
 * @note fn_1/fn_2/trigger 为上升沿锁存, 其余为纯解析;
 *       字段约定与 SBUS 对齐, 下游 robot_cmd 无需改动。
 */
uint8_t RemoteDataParse(const uint8_t *frame, RC_ctrl_t *out)//图传VT13＆VT03遥控器的数据帧解析
{
    RemoteDataFrame_t f; // 拷贝到局部结构体, 避免对非对齐地址直接解引用导致 UB
    int32_t val;

    if (frame == NULL || out == NULL)
        return 0;

    memcpy(&f, frame, sizeof(f)); // __packed 位域, 按小端字节序解算

    // 1. 帧头校验
    if (f.sof_1 != REMOTE_DATA_SOF_1 || f.sof_2 != REMOTE_DATA_SOF_2)
        return 0;

    // 2. CRC 校验
    if (!RemoteDataVerifyCRC16(frame, REMOTE_DATA_FRAME_SIZE))
        return 0;

    // 3. 摇杆/拨轮: 11bit, 减偏移 1024, 超 ±660 置 0(同 SBUS)
    val = (int32_t)f.ch_0 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_r_ = (abs(val) > 660) ? 0 : (int16_t)val; // 右水平
    val = (int32_t)f.ch_1 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_r1 = (abs(val) > 660) ? 0 : (int16_t)val; // 右竖直
    val = (int32_t)f.ch_2 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_l1 = (abs(val) > 660) ? 0 : (int16_t)val; // 左竖直
    val = (int32_t)f.ch_3 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_l_ = (abs(val) > 660) ? 0 : (int16_t)val; // 左水平
    // 拨轮不做死区(与 SBUS 一致), 保留原始值供急停/摩擦轮/拨弹判断
    out->rc.dial = (int16_t)((int32_t)f.wheel - RC_CH_VALUE_OFFSET);

    // 4. 左开关: mode_sw → switch_left(上=1 下=2 中=3)
    //    0=键鼠(上) 1=视觉(中) 2=遥控(下)
    switch (f.mode_sw)
    {
    case 0:
        out->rc.switch_left = RC_SW_UP;
        break;
    case 1:
        out->rc.switch_left = RC_SW_MID;
        break;
    case 2:
        out->rc.switch_left = RC_SW_DOWN;
        break;
    default:
        out->rc.switch_left = RC_SW_UP; // 异常档位, 回退键鼠
        break;
    }

    // 5. 右开关: fn_1/fn_2/trigger 上升沿锁存, 默认脱离(中)
    //    fn_1=跟随(上) fn_2=脱离(中) trigger=小陀螺(下)
    if (f.fn_1 && !remote_data_last_fn_1)
        remote_data_right_switch = RC_SW_UP;
    else if (f.fn_2 && !remote_data_last_fn_2)
        remote_data_right_switch = RC_SW_MID;
    else if (f.trigger && !remote_data_last_trigger)
        remote_data_right_switch = RC_SW_DOWN;
    remote_data_last_fn_1 = f.fn_1;
    remote_data_last_fn_2 = f.fn_2;
    remote_data_last_trigger = f.trigger;
    out->rc.switch_right = remote_data_right_switch;

    // 6. pause: 急停解除, 透传状态, 上升沿判断在 robot_cmd
    out->rc.pause = (uint8_t)f.pause;

    // 7. 鼠标: 左/右键, 中键与滚轮不装(不解析); 方向待实车确认
    out->mouse.x = f.mouse_x;
    out->mouse.y = f.mouse_y;
    out->mouse.press_l = (uint8_t)f.mouse_left;
    out->mouse.press_r = (uint8_t)f.mouse_right;

    // 8. 键盘: key 为 16bit 位图, 位序与 SBUS 的 Key_t 一致(W=0 S=1 A=2 D=3
    //    Shift=4 Ctrl=5 Q=6 E=7 R=8 F=9 G=10 Z=11 X=12 C=13 V=14 B=15)
    out->key[KEY_PRESS].keys = f.key;
    if (out->key[KEY_PRESS].ctrl)
        out->key[KEY_PRESS_WITH_CTRL] = out->key[KEY_PRESS];
    else
        memset(&out->key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (out->key[KEY_PRESS].shift)
        out->key[KEY_PRESS_WITH_SHIFT] = out->key[KEY_PRESS];
    else
        memset(&out->key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    return 1;
}

/**
 * @brief 图传数据帧接收回调, 注册到 bsp_usart 的 DMA 空闲中断中
 *
 * @note 帧头 + CRC 双重校验, 未通过则不喂狗也不更新数据, 沿用上一次有效帧;
 *       避免串口噪声/半包把有效数据清掉。
 */
static void RemoteDataRxCallback(void)
{
    if (RemoteDataParse(remote_data_usart_instance->recv_buff, &rc_ctrl[TEMP]))
    {
        RemoteKeyProcess();                        // 按键上升沿计数 + 保存上一次数据
        DaemonReload(remote_data_daemon_instance); // 校验通过才喂狗
    }
}

/**
 * @brief 图传数据帧离线的回调函数, 注册到守护进程中, 串口掉线时调用
 *
 */
static void RemoteDataLostCallback(void *id)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl));          // 清空遥控器数据
    // 复位模式按键锁存, 重连后回默认脱离模式
    remote_data_last_fn_1 = 0;
    remote_data_last_fn_2 = 0;
    remote_data_last_trigger = 0;
    remote_data_right_switch = RC_SW_MID;
    USARTServiceInit(remote_data_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote data(video link) lost");
}

RC_ctrl_t *RemoteDataInit(UART_HandleTypeDef *remote_data_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteDataRxCallback;
    conf.usart_handle = remote_data_usart_handle;
    conf.recv_buff_size = REMOTE_DATA_FRAME_SIZE;
    remote_data_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册, 用于定时检查图传数据帧是否正常
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线, 与 SBUS 一致
        .callback = RemoteDataLostCallback,
        .owner_id = NULL, // 只有 1 个图传数据源, 不需要 owner_id
    };
    remote_data_daemon_instance = DaemonRegister(&daemon_conf);

    remote_data_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteDataIsOnline(void)
{
    if (remote_data_init_flag)
        return DaemonIsOnline(remote_data_daemon_instance);
    return 0;
}