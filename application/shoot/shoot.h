#ifndef SHOOT_H
#define SHOOT_H

#include "dji_motor.h"

/**
 * @file shoot.h
 * @brief 发射机构模块对外接口
 */

/**
 * @brief 初始化发射机构
 *
 * 包括摩擦轮和拨弹电机的初始化，以及发射模块消息通道的注册。
 */
void ShootInit();

/**
 * @brief 执行一次发射机构控制任务
 */
void ShootTask();

/**
 * @brief 获取左摩擦轮电机实例
 * @return 左摩擦轮电机指针
 */
DJIMotorInstance *GetFrictionLInstance();

/**
 * @brief 获取右摩擦轮电机实例
 * @return 右摩擦轮电机指针
 */
DJIMotorInstance *GetFrictionRInstance();

/**
 * @brief 热量限制检查
 * @return 返回 1 表示允许发射，返回 0 表示当前热量过高，禁止发射
 */
uint8_t HeatLimit();

#endif // SHOOT_H
