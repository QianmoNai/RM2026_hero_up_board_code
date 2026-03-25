#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

/**
 * @file robot_cmd.h
 * @brief 机器人指令中枢模块对外接口
 */

/**
 * @brief 初始化机器人指令中枢模块
 *
 * 该函数通常在 `RobotInit()` 中调用，负责初始化遥控器、图传、视觉通信
 * 以及各应用模块之间的消息通道。
 */
void RobotCMDInit();

/**
 * @brief 机器人指令中枢周期任务
 *
 * 该任务负责读取输入设备状态、融合视觉数据，并向底盘、云台、发射模块
 * 分发控制命令。设计运行频率为 200Hz。
 */
void RobotCMDTask();

/**
 * @brief 将弧度转换为角度，并归一化到 [-180, 180]
 * @param radian 输入弧度值
 * @return 归一化后的角度值
 */
float radian_to_degree_180(float radian);

#endif // ROBOT_CMD_H
