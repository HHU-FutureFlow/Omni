#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

/* 遥控数据源选择(二选一, 编译期切换):
 *   0 = SBUS(huart3, 100000 9位偶校验, DT7 接收机, 需反相器)
 *   1 = 图传链路数据帧(huart6 921600 8N1, VT13/VT03, 含遥控器+键鼠)
 */
#ifndef REMOTE_SRC_VIDEO_LINK
#define REMOTE_SRC_VIDEO_LINK 0
#endif

/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率)
 * 
 */
void RobotCMDTask();

#endif // !ROBOT_CMD_H