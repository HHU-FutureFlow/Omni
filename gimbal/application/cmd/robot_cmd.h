#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

/* 遥控数据源(改这个数字即可一键切换): 
0=SBUS  
1=VT03＆VT13图传 
2=VT02＆VT12图传
/* VT02/VT12图传: 只有键鼠模式 */
#define REMOTE_SRC 2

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