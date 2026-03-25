#ifndef GIMBAL_H
#define GIMBAL_H

/**
 * @file gimbal.h
 * @brief 云台模块对外接口声明
 */

/**
 * @brief 初始化云台模块
 *
 * 一般在整机启动阶段调用。
 */
void GimbalInit();

/**
 * @brief 执行一次云台控制任务
 *
 * 该函数应由应用层任务循环周期调用。
 */
void GimbalTask();

#endif // GIMBAL_H
