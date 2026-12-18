#ifndef GIMBAL_H
#define GIMBAL_H

/**
 * @brief 云台初始化, 由 RobotInit() 调用
 */
void GimbalInit();

/* ======================= Yaw 视觉链路(0x350) 前馈参数 =======================
 * 视觉链路(0x350)下发 yaw_vel(deg/s) 与 yaw_acc(rad/s^2), 底盘侧分两处使用:
 *   1) 电流前馈: I_ff = YAW_FF_ACC_GAIN * (yaw_acc * RAD_2_DEGREE), 限幅 ±12000
 *   2) 速度环给定前馈: yaw_speed_ff = yaw_vel * GAIN (见下方视觉角速度注入)
 * 阈值门控: |yaw_vel| 低于 YAW_FF_V_THRESH 时视为静止/小信号(视觉噪声), 不注入前馈,
 *           避免 sign(0) 误判方向、小信号噪声顶住导致漂移或顶到限幅.
 * 修改本文件任何参数后需重新编译烧录.
 */
#define YAW_FF_V_THRESH  0.0f     // 前馈注入速度阈值, deg/s(|yaw_vel| <= 阈值不注入)

#define YAW_FF_ACC_GAIN  0.0f     // 视觉加速度前馈系数, 单位 电流码/(deg/s^2)

/**
 * @brief yaw 速度环反馈源选择(决定 other_speed_feedback_ptr 指向谁, 改动需重编译)
 * 1: 速度环反馈 = 云台 IMU 反馈速度: other_speed_feedback_ptr -> &yaw_speed_feedback_deg_per_sec,
 *    内容为 0x350 帧 yaw_gyro * RAD_2_DEGREE(云台板 INS yaw 陀螺, deg/s), 直通不加滤波;
 *    与闭环目标速度(angle_PID 输出, deg/s)同域.
 * 0: 速度环反馈 = 电机编码器: other_speed_feedback_ptr -> &yaw_speed_loop_fb_dps,
 *    内容为 measure.speed_aps 经 15Hz 一阶低通(deg/s), 断链时仍可用.
 *    该模式仍走 OTHER_FEED, 不切 MOTOR_FEED —— 切 FEED 类型只能取编码器原值, 无法插入低通.
 * 注: 取 IMU 反馈时必须保留 0x350 断链冻结保护, 否则反馈被冻结成常数而速度环继续积分,
 *     Iout 会一路积到 MaxOut, 恢复瞬间形成大电流阶跃.
 */
#define YAW_SPEED_IMU_FEED_EN   1        // 1: 云台 IMU 陀螺速度反馈; 0: 编码器速度反馈(15Hz 低通)

/**
 * @brief yaw 速度环目标前馈(注入速度环给定), 用于补偿纯 P 速度环的稳态误差
 * 注入点: gimbal.c 中在 DJIMotorSetRef 之前赋值 yaw_speed_ff(deg/s);
 *         dji_motor.c 在速度环 PIDCalculate 之前执行 pid_ref += *speed_feedforward_ptr,
 *         故与速度环目标/反馈同域.
 * 来源: 视觉自瞄链路下由 YAW_SPEED_FF_VISION_EN 控制(见下节), 未使能时恒 0.
 */
#define YAW_SPEED_FF_EN         1        // 1: 启用速度环目标前馈; 0: 关闭(yaw_speed_ff 恒 0)

/* ---------------- 视觉角速度注入速度环给定(yaw_vel -> yaw_speed_ff) ----------------
 * 做法: 把视觉下发的 yaw_vel 按增益叠加进速度环给定, 换板/大角度阶跃时目标转速提前给足;
 *       电流前馈同时保留(电流前馈处理静态偏差, 速度给定提供动态提前量).
 * 门控: 迟滞死区(进入 YAW_FF_V_ENTER_THRESH) + 高速关断(YAW_FF_V_EXIT_THRESH,
 *       |yaw_vel| 高于该值即无条件关门), 抑制视觉静止抖动与小陀螺高速时误注入.
 * 回退: YAW_SPEED_FF_VISION_EN=0 即完全恢复原行为(视觉速度只走电流前馈).
 */
#define YAW_SPEED_FF_VISION_EN      1       // 1: 视觉角速度注入速度环给定; 0: 仅电流前馈(原行为)

#define YAW_SPEED_FF_VISION_GAIN    0.0f    // 注入增益: 1.0 完整注入(= 视觉下发速度原值), 0.5 半补

#define YAW_SPEED_FF_VISION_MAX     3000.0f  // 注入量限幅, deg/s(覆盖小陀螺 600dps 不掉幅)

#define YAW_FF_V_ENTER_THRESH       0.0f   // 前馈进入阈值, deg/s: |yaw_vel| 超过才开门

/* [语义已改] 高速关断阈值: |yaw_vel| 高于该值时无条件关门, 优先级高于迟滞判定.
 * 用途: 速度超过该值视为小陀螺/视觉速度异常跳变, 停止注入加速度前馈;
 *       同一判定同时阻断重新开门, 避免速度持续超限时门控在 200Hz 下反复翻转.
 * 取值: 550 deg/s, 依据 YAW_SPEED_FF_VISION_MAX=600 留 50 余量;
 *       正常 4.4Hz/4.4deg 摆动 yaw_vel 峰值约 122 deg/s, 不会误关.
 */
#define YAW_FF_V_EXIT_THRESH        600.0f  // 高速关断阈值, deg/s: |yaw_vel| 高于则关门

/* ---------------- 加速度前馈门控(v/a 联合) ----------------
 * 背景: 加速度前馈补的是惯量滞后, 而 a 与 v 相位差 90deg —— v 过零点正是 |a| 峰值处.
 *       若门控只看 |yaw_vel|, 就会在最需要惯量补偿的位置(yaw 换向瞬间)把 a 前馈整段掐掉,
 *       既削掉补相位效果, 又在开门瞬间产生电流阶跃.
 * 做法: 进入用 (|v|>V_ENTER || |a_deg|>ACC_ENTER), 退出用 (|v|<=V_EXIT && |a_deg|<=ACC_EXIT).
 *       v 过零时 a 大, gate 保持开启, 但此时 v_ref≈0, 速度环前馈自然≈0, 不会多注入.
 * 阈值取 a 的 "小加速度" 档: 视觉正常摆动 |a| 峰值约 2800~3000 deg/s^2,
 *       静止噪声远低于 200, 故 200/100 可把静止抖动挡在门外.
 */
#define YAW_FF_ACC_ENTER_THRESH     0.0f  // 前馈进入阈值, deg/s^2: |yaw_acc| 超过即开门

#define YAW_FF_ACC_EXIT_THRESH      0.0f  // 前馈退出阈值, deg/s^2: 低于且 |v| 也低才关门

#define YAW_FF_ACC_MAX              12000.0f // 电流前馈限幅, 电流码(原硬编码 12000 提出为宏)

/**
 * @brief yaw 0x350 断链确认拍数(底盘 GimbalTask 200Hz, 1 拍 = 5ms)
 * 连续离线拍数达到该值才判定真实断链(停电或链路断开), 小于该值视为瞬时丢包.
 * 0x350 每周期 4 帧 CAN 分包, 任一包 CRC 被破坏即整帧失败并保持上一拍输出.
 * 3 拍 = 15ms: daemon 本身已做 200ms 掉线判定, 此处只做二次滞回, 只吃瞬时抖动.
 */
#define YAW_LINK_LOST_CONFIRM_TICKS   3

/**
 * @brief yaw 链路中断"PID 冻结保持"与恢复软回接参数
 * 超调机理: DJIMotorControl() 以 1kHz 独立计算三环, 而 GimbalTask 只有 200Hz.
 *   0x350 一旦短暂丢失, IMU 角度与陀螺速度(两者都来自 0x350)被冻结成常数, 目标却不变,
 *   速度环拿着冻结反馈持续积分, 200ms 内 speed_PID 的 Iout 即累积到 MaxOut 饱和,
 *   链路恢复瞬间形成大电流阶跃, 曲线突跳超调.
 * 对策(三层):
 *   1) YAW_LINK_FREEZE_EN: 离线达到确认拍数后 DJIMotorSetPidFreeze(1), 三环停止计算,
 *      输出保持中断前最后一拍电流码: 力矩不掉(优于停机)、积分不涨、恢复无冲击;
 *   2) 恢复在线瞬间 DJIMotorResetPidState() 清三环积分与微分历史, 再解除冻结;
 *   3) YAW_RECON_SLEW_EN: 恢复后若干拍内对 yaw_ref 做斜率限幅, 从恢复瞬间实际角度平滑爬到目标.
 * YAW_LINK_FREEZE_EN=0 即退回旧行为(短断直接 return, 真断链停机).
 */
#define YAW_LINK_FREEZE_EN         1        // 1: 中断冻结 PID 并保持末拍电流(推荐); 0: 旧行为

#define YAW_LINK_STOP_TICKS        400      // 连续离线超过该拍数(200Hz, 400 拍 = 2s)才真停机, 长时间无反馈不盲给力

#define YAW_RECON_SLEW_EN          1        // 1: 恢复后 yaw 目标斜率限幅(软回接); 0: 关闭

#define YAW_RECON_SLEW_DPS         300.0f   // 软回接斜率上限, deg/s(越大恢复越快, 越易冲击)

#define YAW_RECON_SLEW_TICKS       60       // 软回接限幅生效拍数(200Hz, 60 拍 = 300ms), 之后目标直通

/**
 * @brief 云台任务
 */
void GimbalTask();

#endif // GIMBAL_H
