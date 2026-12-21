/**
 * @file referee_protocol.h
 * @brief RoboMaster 机甲大师高校系列赛 裁判系统通信协议封装
 *
 * 本头文件依据《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0》编写，
 * 主控适用于 RoboMaster 开发板 C 型（C板）。
 *
 * 注意：2027 版协议相较旧版（2022 及更早）有大量调整，本文件已按新版对齐，
 * 请勿直接沿用旧版封装。
 *
 * @version 1.0.0
 * @date 2026-12
 */

#ifndef REFEREE_PROTOCOL_H
#define REFEREE_PROTOCOL_H

#include "stdint.h"

/****************************宏定义部分****************************/

#define REFEREE_SOF 0xA5 // 起始字节，协议固定为 0xA5
#define Robot_Red 0      // 红方
#define Robot_Blue 1     // 蓝方

/* 自定义交互数据长度（机器人间通信 0x0301，内容 ID 0x0200~0x02FF）。
 * 该长度决定了我方发送和他方接收的数据段大小，修改自定义协议时只需改此宏。
 * 注意：内容数据段最大为 112 字节，此值不得超过 112。 */
#define Communicate_Data_LEN 5

#pragma pack(1)

/****************************通信协议格式****************************/

/* 通信协议格式偏移（枚举，代替 #define 声明） */
typedef enum
{
    FRAME_HEADER_Offset = 0, // 帧头
    CMD_ID_Offset = 5,       // 命令码
    DATA_Offset = 7,         // 数据段
} JudgeFrameOffset_e;

/* 通信协议长度 */
typedef enum
{
    LEN_HEADER = 5, // 帧头长
    LEN_CMDID = 2,  // 命令码长度
    LEN_TAIL = 2,   // 帧尾 CRC16
    LEN_CRC8 = 4,   // 帧头 CRC8 校验长度 = 帧头 + 数据长 + 包序号
} JudgeFrameLength_e;

/****************************帧头****************************/

/* 帧头偏移 */
typedef enum
{
    SOF = 0,         // 起始位
    DATA_LENGTH = 1, // 帧内数据长度
    SEQ = 3,         // 包序号
    CRC8 = 4         // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef struct
{
    uint8_t SOF;
    uint16_t DataLength;
    uint8_t Seq;
    uint8_t CRC8;
} xFrameHeader;

/****************************cmd_id 命令码说明****************************/

/* 命令码 ID，用来判断接收的是什么数据（对齐 2027 V1.0.0） */
typedef enum
{
    ID_game_state = 0x0001,            // 比赛状态数据（1Hz，服务器→全体机器人）
    ID_game_result = 0x0002,           // 比赛结果数据（比赛结束触发，服务器→全体机器人）
    ID_game_robot_survivors = 0x0003,  // 机器人血量数据（3Hz，服务器→全体机器人）
    ID_event_data = 0x0101,            // 场地事件数据（1Hz，服务器→己方全体机器人）
    ID_referee_warning = 0x0104,       // 裁判警告数据（判罚/判负触发，其余 1Hz）
    ID_dart_info = 0x0105,             // 飞镖发射相关数据（1Hz）
    ID_game_robot_state = 0x0201,      // 机器人性能体系数据（10Hz，主控→对应机器人）
    ID_power_heat_data = 0x0202,       // 实时底盘缓冲能量和射击热量数据（10Hz）
    ID_game_robot_pos = 0x0203,        // 机器人位置数据（1Hz）
    ID_buff_musk = 0x0204,             // 机器人增益数据（3Hz，服务器→对应机器人）
    ID_robot_hurt = 0x0206,            // 伤害状态数据（伤害发生后发送）
    ID_shoot_data = 0x0207,            // 实时射击数据（弹丸发射后发送）
    ID_projectile_allowance = 0x0208,  // 允许发弹量与剩余金币数（10Hz）
    ID_rfid_status = 0x0209,           // 机器人 RFID 模块状态（3Hz）
    ID_dart_client_cmd = 0x020A,       // 飞镖选手端指令数据（3Hz）
    ID_ground_robot_position = 0x020B, // 地面机器人位置数据（1Hz，服务器→哨兵）
    ID_radar_mark_data = 0x020C,       // 雷达标记进度数据（1Hz）
    ID_sentry_info = 0x020D,           // 哨兵自主决策信息同步（1Hz）
    ID_radar_info = 0x020E,            // 雷达自主决策信息同步（1Hz）
    ID_student_interactive = 0x0301,   // 机器人交互数据（触发发送，上限 30Hz）
    ID_map_command = 0x0303,           // 选手端小地图交互数据（选手端触发发送）
    ID_map_robot_data = 0x0305,        // 选手端小地图接收雷达数据（上限 5Hz）
    ID_map_data = 0x0307,              // 选手端小地图接收路径数据（上限 1Hz）
    ID_custom_info = 0x0308,           // 选手端小地图接收机器人数据（上限 3Hz）
    ID_robot_custom_data = 0x0310,     // 机器人发送给自定义终端的数据（上限 50Hz，图传链路）
    ID_robot_custom_cmd = 0x0311,      // 自定义终端发送给机器人的自定义指令（上限 75Hz，图传链路）
    ID_radar_opponent_position = 0x0A01, // 对方机器人位置坐标（10Hz，雷达无线链路）
    ID_radar_opponent_HP = 0x0A02,     // 对方机器人血量信息（10Hz）
    ID_radar_opponent_allowance = 0x0A03, // 对方机器人剩余发弹量信息（10Hz）
    ID_radar_macro_state = 0x0A04,     // 对方队伍宏观状态信息（10Hz）
    ID_radar_opponent_buff = 0x0A05,   // 对方各机器人当前增益效果（10Hz）
    ID_radar_jamming_key = 0x0A06,     // 对方干扰波密钥（10Hz）
} CmdID_e;

/* 命令码数据段长度（对齐 2027 V1.0.0） */
typedef enum
{
    LEN_game_state = 11,                        // 0x0001
    LEN_game_result = 1,                        // 0x0002
    LEN_game_robot_HP = 24,                     // 0x0003
    LEN_event_data = 8,                         // 0x0101
    LEN_referee_warning = 3,                    // 0x0104
    LEN_dart_info = 3,                          // 0x0105
    LEN_game_robot_state = 17,                  // 0x0201
    LEN_power_heat_data = 14,                   // 0x0202
    LEN_game_robot_pos = 12,                    // 0x0203
    LEN_buff_musk = 7,                          // 0x0204
    LEN_robot_hurt = 7,                         // 0x0206
    LEN_shoot_data = 7,                         // 0x0207
    LEN_projectile_allowance = 8,               // 0x0208
    LEN_rfid_status = 6,                        // 0x0209
    LEN_dart_client_cmd = 6,                    // 0x020A
    LEN_ground_robot_position = 40,             // 0x020B
    LEN_radar_mark_data = 2,                    // 0x020C
    LEN_sentry_info = 14,                       // 0x020D
    LEN_radar_info = 8,                         // 0x020E
    LEN_interactive_header = 6,                 // 0x0301 数据段头
    LEN_map_command = 12,                       // 0x0303
    LEN_map_robot_data = 48,                    // 0x0305
    LEN_map_data = 105,                         // 0x0307
    LEN_custom_info = 34,                       // 0x0308
    LEN_robot_custom_data = 300,                // 0x0310
    LEN_robot_custom_cmd = 60,                  // 0x0311
    LEN_radar_opponent_position = 24,           // 0x0A01
    LEN_radar_opponent_HP = 12,                 // 0x0A02
    LEN_radar_opponent_allowance = 10,          // 0x0A03
    LEN_radar_macro_state = 12,                 // 0x0A04
    LEN_radar_opponent_buff = 47,               // 0x0A05
    LEN_radar_jamming_key = 6,                  // 0x0A06
} JudgeDataLength_e;

/****************************接收数据的详细说明****************************/

/* ID: 0x0001  Byte: 11  比赛状态数据 */
typedef struct
{
    uint8_t game_type : 4;     // bit 0-3：比赛类型
    uint8_t game_progress : 4; // bit 4-7：当前比赛阶段
    uint16_t stage_remain_time; // 当前阶段剩余时间，单位：秒
    uint64_t SyncTimeStamp;     // UNIX 时间（连接 NTP 服务器后生效）
} ext_game_state_t;

/* ID: 0x0002  Byte: 1  比赛结果数据
 * 0：平局；1：红方胜利；2：蓝方胜利 */
typedef struct
{
    uint8_t winner;
} ext_game_result_t;

/* ID: 0x0003  Byte: 24  机器人血量数据（己方视角） */
typedef struct
{
    uint16_t ally_1_robot_HP;   // 己方 1 号重装机器人血量
    uint16_t reserved;          // 保留位
    uint16_t ally_3_robot_HP;   // 己方 3 号步兵机器人血量
    uint16_t ally_4_robot_HP;   // 己方 4 号步兵机器人血量
    int16_t damage_difference;  // 己方全队总伤害与对方全队总伤害之差
    uint16_t ally_7_robot_HP;   // 己方 7 号哨兵机器人血量
    uint16_t outpost_R_HP;      // R 前哨血量
    uint16_t ally_base_HP;      // 己方基地血量
    uint16_t outpost_B_HP;      // B 前哨血量
    uint16_t enemy_base_HP;     // 对方基地血量
    uint16_t ally_control_degree;  // 己方累计控制度
    uint16_t enemy_control_degree; // 对方累计控制度
} ext_game_robot_HP_t;

/* ID: 0x0101  Byte: 8  场地事件数据（60+ 个 bit 位，详见官方协议表 1-9） */
typedef struct
{
    uint32_t event_data;   // 事件数据（低 32 bit）
    uint32_t event_data_2; // 事件数据（高 bit）
} ext_event_data_t;

/* ID: 0x0104  Byte: 3  裁判警告数据 */
typedef struct
{
    uint8_t level;              // 己方最后一次受到判罚的等级（1 双方黄牌/2 黄牌/3 红牌/4 判负）
    uint8_t offending_robot_id; // 己方最后一次受到判罚的违规机器人 ID
    uint8_t count;              // 对应判罚等级的违规次数
} ext_referee_warning_t;

/* ID: 0x0105  Byte: 3  飞镖发射相关数据 */
typedef struct
{
    uint8_t dart_remaining_time; // 己方飞镖发射剩余时间，单位：秒
    uint16_t dart_info;          // 飞镖击中/选定目标等信息（bit 位，详见官方协议表 1-11）
} ext_dart_info_t;

/* ID: 0x0201  Byte: 17  机器人性能体系数据 */
typedef struct
{
    uint8_t robot_id;                      // 本机器人 ID
    uint8_t robot_level;                   // 机器人等级
    uint16_t current_HP;                   // 机器人当前血量
    uint16_t maximum_HP;                   // 机器人血量上限
    uint16_t shooter_barrel_cooling_value; // 射击热量每秒冷却值
    uint16_t shooter_barrel_heat_limit;    // 射击热量上限
    uint16_t chassis_power_limit;          // 底盘功率上限
    float bullet_speed_limit;              // 射击初速度上限
    uint8_t power_management_gimbal_output : 1;  // gimbal 口输出（1 为 24V）
    uint8_t power_management_chassis_output : 1; // chassis 口输出
    uint8_t power_management_shooter_output : 1; // shooter 口输出
} ext_game_robot_state_t;

/* ID: 0x0202  Byte: 14  实时底盘缓冲能量和射击热量数据 */
typedef struct
{
    uint16_t reserved_1;            // 保留位
    uint16_t reserved_2;            // 保留位
    float reserved_3;               // 保留位
    uint16_t buffer_energy;         // 缓冲能量，单位：J
    uint16_t shooter_17mm_barrel_heat; // 17mm 发射机构射击热量
    uint16_t shooter_42mm_barrel_heat; // 42mm 发射机构射击热量
} ext_power_heat_data_t;

/* ID: 0x0203  Byte: 12  机器人位置数据 */
typedef struct
{
    float x;     // 位置 x 坐标，单位：m
    float y;     // 位置 y 坐标，单位：m
    float angle; // 测速模块朝向，单位：度，正北为 0 度
} ext_game_robot_pos_t;

/* ID: 0x0204  Byte: 7  机器人增益数据 */
typedef struct
{
    uint8_t recovery_buff;      // 回血增益（百分比）
    uint16_t cooling_buff;      // 射击热量冷却增益具体值（直接值）
    uint8_t defence_buff;       // 防御增益（百分比）
    uint8_t vulnerability_buff; // 负防御增益（百分比）
    uint16_t attack_buff;       // 攻击增益（百分比）
} ext_buff_musk_t;

/* ID: 0x0206  Byte: 7  伤害状态数据 */
typedef struct
{
    uint8_t armor_id : 4;           // bit 0-3：装甲模块/测速模块 ID（其他原因扣血时为 0）
    uint8_t HP_deduction_reason : 4; // bit 4-7：血量变化类型
    uint16_t hit_sequence;          // 命中事件序号
    int16_t hit_position_x;         // 命中位置 x 坐标，单位：mm
    int16_t hit_position_y;         // 命中位置 y 坐标，单位：mm
} ext_robot_hurt_t;

/* ID: 0x0207  Byte: 7  实时射击数据 */
typedef struct
{
    uint8_t bullet_type;        // 弹丸类型（1：17mm；2：42mm）
    uint8_t shooter_number;     // 发射机构 ID（1：17mm；3：42mm）
    uint8_t launching_frequency; // 弹丸射速，单位：Hz
    float initial_speed;        // 弹丸初速度，单位：m/s
} ext_shoot_data_t;

/* ID: 0x0208  Byte: 8  允许发弹量与剩余金币数 */
typedef struct
{
    uint16_t projectile_allowance_17mm;    // 17mm 弹丸允许发弹量
    uint16_t projectile_allowance_42mm;    // 42mm 弹丸允许发弹量
    uint16_t remaining_gold_coin;          // 剩余金币数量
    uint16_t projectile_allowance_fortress; // 堡垒增益点提供的储备允许发弹量
} ext_projectile_allowance_t;

/* ID: 0x0209  Byte: 6  机器人 RFID 模块状态 */
typedef struct
{
    uint32_t rfid_status;   // bit 0-31：各增益点 RFID 检测状态
    uint16_t rfid_status_2; // bit 0-15：各增益点 RFID 检测状态（续）
} ext_rfid_status_t;

/* ID: 0x020A  Byte: 6  飞镖选手端指令数据 */
typedef struct
{
    uint8_t dart_launch_opening_status; // 当前飞镖发射站状态（1 关闭/2 开关中/0 已开启）
    uint8_t reserved;                   // 保留位
    uint16_t target_change_time;        // 切换击打目标时的比赛剩余时间，单位：秒
    uint16_t latest_launch_cmd_time;    // 最后一次操作手确定发射指令时的比赛剩余时间
} ext_dart_client_cmd_t;

/* ID: 0x020B  Byte: 40  地面机器人位置数据（服务器→己方哨兵） */
typedef struct
{
    float heavyengineer_x;  // 己方重装机器人位置 x，单位：m
    float heavyengineer_y;  // 己方重装机器人位置 y，单位：m
    float reserved_1;       // 保留位
    float reserved_2;       // 保留位
    float standard_3_x;     // 己方 3 号步兵位置 x
    float standard_3_y;     // 己方 3 号步兵位置 y
    float standard_4_x;     // 己方 4 号步兵位置 x
    float standard_4_y;     // 己方 4 号步兵位置 y
    float reserved_3;       // 保留位
    float reserved_4;       // 保留位
} ext_ground_robot_position_t;

/* ID: 0x020C  Byte: 2  雷达标记进度数据 */
typedef struct
{
    uint16_t mark_progress; // bit 位：各机器人易伤/特殊标识情况
} ext_radar_mark_data_t;

/* ID: 0x020D  Byte: 14  哨兵自主决策信息同步 */
typedef struct
{
    uint32_t sentry_info;   // bit 0-31：兑换/复活/姿态等信息
    uint16_t sentry_info_2; // bit 0-15：脱战/可兑换数/姿态等
    uint64_t sentry_info_3; // 各姿态弱化前剩余可持续时长
} ext_sentry_info_t;

/* ID: 0x020E  Byte: 8  雷达自主决策信息同步 */
typedef struct
{
    uint8_t radar_info;       // bit 0-5：双倍易伤/加密等级/密钥修改
    uint8_t radar_info_2;     // bit 0-3：装甲加固区域状态/机会数
    uint16_t fortify_center_x; // 圆形加固区域圆心 x，单位：mm
    uint16_t fortify_center_y; // 圆形加固区域圆心 y，单位：mm
    uint16_t fortify_radius;   // 圆形加固区域半径，单位：mm
} ext_radar_info_t;

/****************************机器人交互数据 0x0301****************************/
/* 机器人交互数据通过常规链路发送，数据段包含统一的数据段头（内容 ID + 发送者 ID + 接收者 ID）。
 * 总长不超过 127 字节，内容数据段最大为 112 字节，发送频率上限 30Hz。 */

/* 交互数据头结构 */
typedef struct
{
    uint16_t data_cmd_id; // 子内容 ID
    uint16_t sender_id;   // 发送者 ID
    uint16_t receiver_id; // 接收者 ID
} ext_student_interactive_header_data_t;

/* 机器人 ID */
typedef enum
{
    // 红方机器人 ID
    RobotID_RHero = 1,
    RobotID_REngineer = 2,
    RobotID_RStandard1 = 3,
    RobotID_RStandard2 = 4,
    RobotID_RStandard3 = 5,
    RobotID_RAerial = 6,
    RobotID_RSentry = 7,
    RobotID_RRadar = 9,
    // 蓝方机器人 ID
    RobotID_BHero = 101,
    RobotID_BEngineer = 102,
    RobotID_BStandard1 = 103,
    RobotID_BStandard2 = 104,
    RobotID_BStandard3 = 105,
    RobotID_BAerial = 106,
    RobotID_BSentry = 107,
    RobotID_BRadar = 109,
} Robot_ID_e;

/* 交互数据子内容 ID */
typedef enum
{
    UI_Data_ID_Del = 0x100,     // 选手端删除图层
    UI_Data_ID_Draw1 = 0x101,   // 选手端绘制一个图形
    UI_Data_ID_Draw2 = 0x102,   // 选手端绘制两个图形
    UI_Data_ID_Draw5 = 0x103,   // 选手端绘制五个图形
    UI_Data_ID_Draw7 = 0x104,   // 选手端绘制七个图形
    UI_Data_ID_DrawChar = 0x110, // 选手端绘制字符图形
    UI_Data_ID_SentryCmd = 0x120, // 哨兵自主决策指令
    UI_Data_ID_RadarCmd = 0x121,  // 雷达自主决策指令

    /* 自定义交互数据部分（机器人间通信 0x0200~0x02FF） */
    Communicate_Data_ID = 0x0200,
} Interactive_Data_ID_e;

/* 交互数据内容数据段长度 */
typedef enum
{
    Interactive_Data_LEN_Head = 6, // 数据段头
    UI_Operate_LEN_Del = 2,        // 0x0100
    UI_Operate_LEN_Draw1 = 15,     // 0x0101
    UI_Operate_LEN_Draw2 = 30,     // 0x0102
    UI_Operate_LEN_Draw5 = 75,     // 0x0103
    UI_Operate_LEN_Draw7 = 105,    // 0x0104
    UI_Operate_LEN_DrawChar = 45,  // 0x0110（15 图形 + 30 字符）
    UI_Operate_LEN_SentryCmd = 4,  // 0x0120
    UI_Operate_LEN_RadarCmd = 13,  // 0x0121
} Interactive_Data_Length_e;

/****************************自定义交互数据****************************/
/*
    学生机器人间通信 cmd_id 0x0301，内容 ID：0x0200~0x02FF
    自定义交互数据 机器人间通信：0x0301，发送频率上限 30Hz。
*/
/* 自定义交互数据协议，可更改，更改后需同步修改最上方宏定义 Communicate_Data_LEN */
typedef struct
{
    uint8_t data[Communicate_Data_LEN]; // 数据段，需小于 112
} robot_interactive_data_t;

/* 机器人交互信息_发送（完整帧） */
typedef struct
{
    xFrameHeader FrameHeader;
    uint16_t CmdID;
    ext_student_interactive_header_data_t datahead;
    robot_interactive_data_t Data; // 数据段
    uint16_t frametail;
} Communicate_SendData_t;

/* 机器人交互信息_接收（仅数据段） */
typedef struct
{
    ext_student_interactive_header_data_t datahead;
    robot_interactive_data_t Data; // 数据段
} Communicate_ReceiveData_t;

/****************************UI 交互数据****************************/

/* 图形数据（15 字节，对齐官方 interaction_figure_t） */
typedef struct
{
    uint8_t graphic_name[3];   // 图形名（删除/修改时作为索引）
    uint32_t operate_type : 3; // bit 0-2：图形操作（0 空/1 增/2 改/3 删）
    uint32_t graphic_type : 3; // bit 3-5：图形类型
    uint32_t layer : 4;        // bit 6-9：图层数（0~9）
    uint32_t color : 4;        // bit 10-13：颜色
    uint32_t details_a : 9;    // bit 14-22：图形细节参数 a
    uint32_t details_b : 9;    // bit 23-31：图形细节参数 b
    uint32_t width : 10;       // 线宽
    uint32_t start_x : 11;     // 起点/圆心 x 坐标
    uint32_t start_y : 11;     // 起点/圆心 y 坐标
    uint32_t details_c : 10;   // 图形细节参数 c
    uint32_t details_d : 11;   // 图形细节参数 d
    uint32_t details_e : 11;   // 图形细节参数 e
} Graph_Data_t;

/* 打印字符串数据（0x0110 字符图形） */
typedef struct
{
    Graph_Data_t Graph_Control;
    uint8_t show_Data[30];
} String_Data_t;

/* 删除操作 */
typedef enum
{
    UI_Data_Del_NoOperate = 0, // 空操作
    UI_Data_Del_Layer = 1,     // 删除图层
    UI_Data_Del_ALL = 2,       // 删除所有
} UI_Delete_Operate_e;

/* 图形操作 */
typedef enum
{
    UI_Graph_NoOperate = 0, // 空操作
    UI_Graph_ADD = 1,       // 增加
    UI_Graph_Change = 2,    // 修改
    UI_Graph_Del = 3,       // 删除
} UI_Graph_Operate_e;

/* 图形类型 */
typedef enum
{
    UI_Graph_Line = 0,      // 直线
    UI_Graph_Rectangle = 1, // 矩形
    UI_Graph_Circle = 2,    // 正圆
    UI_Graph_Ellipse = 3,   // 椭圆
    UI_Graph_Arc = 4,       // 圆弧
    UI_Graph_Float = 5,     // 浮点型
    UI_Graph_Int = 6,       // 整型
    UI_Graph_Char = 7,      // 字符型
} UI_Graph_Type_e;

/* 图形颜色 */
typedef enum
{
    UI_Color_Main = 0,           // 红/蓝主色（己方颜色）
    UI_Color_Yellow = 1,         // 黄色
    UI_Color_Green = 2,          // 绿色
    UI_Color_Orange = 3,         // 橙色
    UI_Color_Purplish_red = 4,   // 紫红色
    UI_Color_Pink = 5,           // 粉色
    UI_Color_Cyan = 6,           // 青色
    UI_Color_Black = 7,          // 黑色
    UI_Color_White = 8,          // 白色
} UI_Graph_Color_e;

/****************************哨兵/雷达自主决策指令****************************/

/* 0x0120 哨兵自主决策指令（4 字节） */
typedef struct
{
    uint32_t sentry_cmd; // bit 位定义详见官方协议表 1-33
} ext_sentry_cmd_t;

/* 0x0121 雷达自主决策指令（13 字节） */
typedef struct
{
    uint8_t radar_cmd;        // 是否确认触发双倍易伤
    uint8_t password_cmd;     // 密钥更新或验证指令（byte1 为指令类型）
    uint8_t password_1;       // 密钥值（ASCII）
    uint8_t password_2;
    uint8_t password_3;
    uint8_t password_4;
    uint8_t password_5;
    uint8_t password_6;
    uint8_t armor_fortify_cmd; // 是否确认使用装甲加固机会
    uint16_t fortify_center_x; // 圆形加固区域圆心 x，单位：mm
    uint16_t fortify_center_y; // 圆形加固区域圆心 y，单位：mm
} ext_radar_cmd_t;

/****************************小地图交互数据 0x0303/0x0305/0x0307/0x0308****************************/

/* ID: 0x0303  Byte: 12  选手端小地图交互数据（选手端→机器人） */
typedef struct
{
    float target_position_x; // 目标位置 x 轴坐标，单位：m（发送目标机器人 ID 时为 0）
    float target_position_y; // 目标位置 y 轴坐标，单位：m
    uint8_t cmd_keyboard;    // 云台手按下的键盘按键通用键值（无按键为 0）
    uint8_t target_robot_id; // 对方机器人 ID（发送坐标数据时为 0）
    uint16_t cmd_source;     // 信息来源 ID
} ext_map_command_t;

/* ID: 0x0305  Byte: 48  选手端小地图接收雷达数据（双方机器人坐标，单位：cm） */
typedef struct
{
    uint16_t opponent_heavyengineer_position_x; // 对方重装机器人 x
    uint16_t opponent_heavyengineer_position_y; // 对方重装机器人 y
    uint16_t reserved_1;
    uint16_t reserved_2;
    uint16_t opponent_infantry_3_position_x;    // 对方 3 号步兵 x
    uint16_t opponent_infantry_3_position_y;    // 对方 3 号步兵 y
    uint16_t opponent_infantry_4_position_x;    // 对方 4 号步兵 x
    uint16_t opponent_infantry_4_position_y;    // 对方 4 号步兵 y
    uint16_t reserved_3;
    uint16_t reserved_4;
    uint16_t opponent_sentry_position_x;        // 对方哨兵 x
    uint16_t opponent_sentry_position_y;        // 对方哨兵 y
    uint16_t ally_heavy_position_x;             // 己方重装 x
    uint16_t ally_heavy_position_y;             // 己方重装 y
    uint16_t reserved_5;
    uint16_t reserved_6;
    uint16_t ally_infantry_3_position_x;        // 己方 3 号步兵 x
    uint16_t ally_infantry_3_position_y;        // 己方 3 号步兵 y
    uint16_t ally_infantry_4_position_x;        // 己方 4 号步兵 x
    uint16_t ally_infantry_4_position_y;        // 己方 4 号步兵 y
    uint16_t reserved_7;
    uint16_t reserved_8;
    uint16_t ally_sentry_position_x;            // 己方哨兵 x
    uint16_t ally_sentry_position_y;            // 己方哨兵 y
} ext_map_robot_data_t;

/* ID: 0x0307  Byte: 105  选手端小地图接收路径数据（哨兵→操作手） */
typedef struct
{
    uint8_t intention;           // 1：到目标点攻击；2：到目标点防守；3：移动到目标点
    uint16_t start_position_x;   // 路径起点 x 轴坐标，单位：dm
    uint16_t start_position_y;   // 路径起点 y 轴坐标，单位：dm
    int8_t delta_x[49];          // 路径点 x 轴增量数组（相较上一个点位），单位：dm
    int8_t delta_y[49];          // 路径点 y 轴增量数组，单位：dm
    uint16_t sender_id;          // 发送者 ID
} ext_map_data_t;

/* ID: 0x0308  Byte: 34  选手端小地图接收机器人自定义消息 */
typedef struct
{
    uint16_t sender_id;      // 发送者 ID
    uint16_t receiver_id;    // 接收者 ID（仅支持己方选手端）
    uint8_t user_data[30];   // 字符，utf-16 编码，支持中文（注意大小端）
} ext_custom_info_t;

/****************************图传链路数据 0x0310/0x0311****************************/

/* ID: 0x0310  Byte: 300  机器人发送给自定义终端的数据（无重传机制） */
typedef struct
{
    uint8_t data[300];
} ext_robot_custom_data_t;

/* ID: 0x0311  Byte: 60  自定义终端发送给机器人的自定义指令 */
typedef struct
{
    uint8_t data[60];
} ext_robot_custom_cmd_t;

/****************************雷达无线链路数据 0x0A01~0x0A06****************************/
/* 以下数据由裁判系统信号发射源发送，雷达接收电磁波并解析，均为 10Hz 持续发送。 */

/* ID: 0x0A01  Byte: 24  对方机器人位置坐标（单位：cm） */
typedef struct
{
    uint16_t opponent_heavyengineer_position_x; // 对方重装 x
    uint16_t opponent_heavyengineer_position_y; // 对方重装 y
    uint16_t reserved_1;
    uint16_t reserved_2;
    uint16_t opponent_infantry_3_position_x;    // 对方 3 号步兵 x
    uint16_t opponent_infantry_3_position_y;    // 对方 3 号步兵 y
    uint16_t opponent_infantry_4_position_x;    // 对方 4 号步兵 x
    uint16_t opponent_infantry_4_position_y;    // 对方 4 号步兵 y
    uint16_t reserved_3;
    uint16_t reserved_4;
    uint16_t opponent_sentry_position_x;        // 对方哨兵 x
    uint16_t opponent_sentry_position_y;        // 对方哨兵 y
} ext_radar_opponent_position_t;

/* ID: 0x0A02  Byte: 12  对方机器人血量信息 */
typedef struct
{
    uint16_t opponent_1_robot_HP;  // 对方 1 号重装机器人血量
    uint16_t reserved_1;           // 保留位
    uint16_t opponent_3_robot_HP;  // 对方 3 号步兵机器人血量
    uint16_t opponent_4_robot_HP;  // 对方 4 号步兵机器人血量
    uint16_t reserved_2;           // 保留位
    uint16_t opponent_7_robot_HP;  // 对方 7 号哨兵机器人血量
} ext_radar_opponent_HP_t;

/* ID: 0x0A03  Byte: 10  对方机器人剩余发弹量信息 */
typedef struct
{
    uint16_t opponent_1_robot_allowance; // 对方 1 号重装允许发弹量
    uint16_t opponent_3_robot_allowance; // 对方 3 号步兵允许发弹量（含堡垒储备）
    uint16_t opponent_4_robot_allowance; // 对方 4 号步兵允许发弹量
    uint16_t reserved;                   // 保留位
    uint16_t opponent_7_robot_allowance; // 对方 7 号哨兵允许发弹量
} ext_radar_opponent_allowance_t;

/* ID: 0x0A04  Byte: 12  对方队伍宏观状态信息 */
typedef struct
{
    uint16_t opponent_remaining_gold; // 对方剩余金币数
    uint16_t opponent_total_gold;     // 对方累计总金币数
    uint32_t buff_activation;         // bit 0-20：对方各增益点激活状态
    uint32_t terrain_detection;       // bit 0-29：地形跨越增益点检测 + 阵地控制状态
} ext_radar_macro_state_t;

/* ID: 0x0A05  Byte: 47  对方各机器人当前增益效果 */
typedef struct
{
    uint8_t heavy_recovery_buff;      // 重装回血增益（百分比）
    uint16_t heavy_cooling_buff;      // 重装射击热量冷却增益具体值
    uint8_t heavy_defence_buff;       // 重装防御增益
    uint8_t heavy_vulnerability_buff; // 重装负防御增益
    uint16_t heavy_attack_buff;       // 重装攻击增益
    uint8_t reserved_1;
    uint16_t reserved_2;
    uint8_t reserved_3;
    uint8_t reserved_4;
    uint16_t reserved_5;
    uint8_t infantry_3_recovery_buff;      // 3 号步兵回血增益
    uint16_t infantry_3_cooling_buff;      // 3 号步兵冷却增益
    uint8_t infantry_3_defence_buff;       // 3 号步兵防御增益
    uint8_t infantry_3_vulnerability_buff; // 3 号步兵负防御增益
    uint16_t infantry_3_attack_buff;       // 3 号步兵攻击增益
    uint8_t infantry_4_recovery_buff;      // 4 号步兵回血增益
    uint16_t infantry_4_cooling_buff;      // 4 号步兵冷却增益
    uint8_t infantry_4_defence_buff;       // 4 号步兵防御增益
    uint8_t infantry_4_vulnerability_buff; // 4 号步兵负防御增益
    uint16_t infantry_4_attack_buff;       // 4 号步兵攻击增益
    uint8_t sentry_recovery_buff;          // 哨兵回血增益
    uint16_t sentry_cooling_buff;          // 哨兵冷却增益
    uint8_t sentry_defence_buff;           // 哨兵防御增益
    uint8_t sentry_vulnerability_buff;     // 哨兵负防御增益
    uint16_t sentry_attack_buff;           // 哨兵攻击增益
    uint8_t sentry_current_pose;           // 哨兵当前姿态（1~6）
    uint8_t heavy_main_state;              // 重装主要状态（0 存活/1 战亡/2 无敌不虚弱/3 无敌且虚弱）
    uint8_t reserved_6;
    uint8_t infantry_3_main_state;         // 3 号步兵主要状态
    uint8_t infantry_4_main_state;         // 4 号步兵主要状态
    uint8_t sentry_main_state;             // 哨兵主要状态
    uint16_t fortify_center_x;             // 对方自定义装甲加固区域圆心 x，单位：mm
    uint16_t fortify_center_y;             // 对方自定义装甲加固区域圆心 y，单位：mm
    uint16_t fortify_radius;               // 加固区域半径，单位：mm（0 为暂无加固）
} ext_radar_opponent_buff_t;

/* ID: 0x0A06  Byte: 6  对方干扰波密钥（每个字节均为 ASCII 字母或数字） */
typedef struct
{
    uint8_t jamming_key[6];
} ext_radar_jamming_key_t;

#pragma pack()

#endif
