/**
 * @file remote_control.h
 * @author DJI 2016
 * @author modified by neozng
 * @brief  遥控器模块定义头文件
 * @version beta
 * @date 2022-11-01
 *
 * @copyright Copyright (c) 2016 DJI corp
 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>
#include "main.h"
#include "usart.h"

// 用于遥控器数据读取,遥控器数据是一个大小为2的数组
#define LAST 1
#define TEMP 0

// 获取按键操作
#define KEY_PRESS 0
#define KEY_STATE 1
#define KEY_PRESS_WITH_CTRL 1
#define KEY_PRESS_WITH_SHIFT 2

// 检查接收值是否出错
#define RC_CH_VALUE_MIN ((uint16_t)364)
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#define RC_CH_VALUE_MAX ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP ((uint16_t)1)   // 开关向上时的值
#define RC_SW_MID ((uint16_t)3)  // 开关中间时的值
#define RC_SW_DOWN ((uint16_t)2) // 开关向下时的值
// 三个判断开关状态的宏
#define switch_is_down(s) (s == RC_SW_DOWN)
#define switch_is_mid(s) (s == RC_SW_MID)
#define switch_is_up(s) (s == RC_SW_UP)

/* ----------------------- PC Key Definition-------------------------------- */
// 对应key[x][0~16],获取对应的键;例如通过key[KEY_PRESS][Key_W]获取W键是否按下,后续改为位域后删除
#define Key_W 0
#define Key_S 1
#define Key_A 2
#define Key_D 3
#define Key_Shift 4
#define Key_Ctrl 5
#define Key_Q 6
#define Key_E 7
#define Key_R 8
#define Key_F 9
#define Key_G 10
#define Key_Z 11
#define Key_X 12
#define Key_C 13
#define Key_V 14
#define Key_B 15

/* ----------------------- Data Struct ------------------------------------- */
// 待测试的位域结构体,可以极大提升解析速度
typedef union
{
    struct // 用于访问键盘状态
    {
        uint16_t w : 1;
        uint16_t s : 1;
        uint16_t a : 1;
        uint16_t d : 1;
        uint16_t shift : 1;
        uint16_t ctrl : 1;
        uint16_t q : 1;
        uint16_t e : 1;
        uint16_t r : 1;
        uint16_t f : 1;
        uint16_t g : 1;
        uint16_t z : 1;
        uint16_t x : 1;
        uint16_t c : 1;
        uint16_t v : 1;
        uint16_t b : 1;
    };
    uint16_t keys; // 用于memcpy而不需要进行强制类型转换
} Key_t;

// @todo 当前结构体嵌套过深,需要进行优化
typedef struct
{
    struct
    {
        int16_t rocker_l_; // 左水平
        int16_t rocker_l1; // 左竖直
        int16_t rocker_r_; // 右水平
        int16_t rocker_r1; // 右竖直
        int16_t dial;      // 侧边拨轮

        uint8_t switch_left;  // 左侧开关
        uint8_t switch_right; // 右侧开关
        uint8_t pause;        // 急停解除按键
    } rc;
    struct
    {
        int16_t x;
        int16_t y;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;

    Key_t key[3]; // 改为位域后的键盘索引,空间减少8倍,速度增加16~倍

    uint8_t key_count[3][16];
} RC_ctrl_t;

/* ------------------------- Internal Data ----------------------------------- */

/**
 * @brief 初始化遥控器,该函数会将遥控器注册到串口
 *
 * @attention 注意分配正确的串口硬件,遥控器在C板上使用USART3
 *
 */
RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle);

/**
 * @brief 检查遥控器是否在线,若尚未初始化也视为离线
 *
 * @return uint8_t 1:在线 0:离线
 */
uint8_t RemoteControlIsOnline();

/* ----------------------- 图传数据帧(带 CRC16)解析 -----------------------
 * VT13/VT03 图传链路 21 字节数据帧, 与 SBUS(18 字节) 是两套独立协议,
 * 解析结果复用 RC_ctrl_t, 下游 robot_cmd 无缝切换。
 *
 * 字段映射:
 *   帧头 0xA9 0x53; 通道 ch0=右水平 ch1=右竖直 ch2=左竖直 ch3=左水平
 *   mode_sw: 0=键鼠(上) 1=视觉(中) 2=遥控(下) → 左开关
 *   fn_1=底盘跟随云台(上) fn_2=云台脱离(中) trigger=小陀螺(下) → 右开关
 *   pause=急停解除(上升沿); wheel=拨轮(同 DT7, 向下拨急停)
 */
#define REMOTE_DATA_FRAME_SIZE 21u

// 帧头 0xA9 0x53
#define REMOTE_DATA_SOF_1 0xA9u
#define REMOTE_DATA_SOF_2 0x53u

// __packed + 位域, 小端, 直接映射接收 buffer
// 注意: 必须用 struct __packed(属性紧跟 struct), 否则 GCC 忽略 packed
typedef struct __packed
{
    uint8_t sof_1;         // 帧头1
    uint8_t sof_2;         // 帧头2
    uint64_t ch_0 : 11;    // 右水平
    uint64_t ch_1 : 11;    // 右竖直
    uint64_t ch_2 : 11;    // 左竖直
    uint64_t ch_3 : 11;    // 左水平
    uint64_t mode_sw : 2;  // 0键鼠 1视觉 2遥控
    uint64_t pause : 1;    // 急停解除
    uint64_t fn_1 : 1;     // 底盘跟随云台
    uint64_t fn_2 : 1;     // 云台脱离
    uint64_t wheel : 11;   // 拨轮
    uint64_t trigger : 1;  // 小陀螺
    int16_t mouse_x;       // 鼠标X
    int16_t mouse_y;       // 鼠标Y
    int16_t mouse_z;       // 滚轮(不装)
    uint8_t mouse_left : 2;    // 左键
    uint8_t mouse_right : 2;   // 右键
    uint8_t mouse_middle : 2;  // 中键(不装)
    uint16_t key;          // 键盘按键位图
    uint16_t crc16;        // CRC16 校验
} RemoteDataFrame_t;

// 编译期保证帧结构体紧凑为 21 字节, 若 __packed 失效会在此处直接报错
_Static_assert(sizeof(RemoteDataFrame_t) == REMOTE_DATA_FRAME_SIZE, "RemoteDataFrame_t must be packed to 21 bytes");

uint16_t RemoteDataCRC16(const uint8_t *p_msg, uint16_t len, uint16_t init);
uint8_t RemoteDataVerifyCRC16(const uint8_t *p_msg, uint16_t len);
uint8_t RemoteDataParse(const uint8_t *frame, RC_ctrl_t *out);

/**
 * @brief 初始化图传链路(VT13/VT03)数据帧接收, 将该协议注册到串口。
 *        解析结果复用 RC_ctrl_t, 与 SBUS 的 RemoteControlInit 二选一使用。
 *
 * @param remote_data_usart_handle 图传数据帧所在串口(云台板 huart6, 921600 8N1)
 * @return RC_ctrl_t* 与 SBUS 相同的数据指针, 直接给 robot_cmd 使用
 */
RC_ctrl_t *RemoteDataInit(UART_HandleTypeDef *remote_data_usart_handle);

/**
 * @brief 检查图传链路数据帧是否在线(尚未初始化也视为离线)
 *
 * @return uint8_t 1:在线 0:离线
 */
uint8_t RemoteDataIsOnline(void);

#endif