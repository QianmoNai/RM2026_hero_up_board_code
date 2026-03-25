/**
 * @file dji_motor.h
 * @brief DJI 电机驱动头文件
 *
 * 该模块负责 DJI 系列电机的注册、反馈解析、级联 PID 控制以及
 * CAN 分组发送。
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"

#define DJI_MOTOR_CNT 12

/* 平滑系数设置为 1 时表示完全关闭滤波。 */
#define SPEED_SMOOTH_COEF 0.85f
#define CURRENT_SMOOTH_COEF 0.9f
#define ECD_ANGLE_COEF_DJI 0.043945f

/**
 * @brief DJI 电机反馈测量值
 */
typedef struct
{
    uint16_t last_ecd;        // 上一次读取的编码器值
    uint16_t ecd;             // 当前编码器值，范围 0~8191
    float angle_single_round; // 单圈角度
    float speed_aps;          // 角速度，单位为角度每秒
    int16_t real_current;     // 实际电流
    uint8_t temperature;      // 电机温度

    float total_angle;        // 多圈累计角度
    int32_t total_round;      // 多圈累计圈数
} DJI_Motor_Measure_s;

/**
 * @brief DJI 电机实例
 */
typedef struct
{
    DJI_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    Motor_Controller_s motor_controller;

    CANInstance *motor_can_instance;
    uint8_t sender_group;
    uint8_t message_num;

    Motor_Type_e motor_type;
    Motor_Working_Type_e stop_flag;

    DaemonInstance *daemon;
    uint32_t feed_cnt;
    float dt;
} DJIMotorInstance;

/**
 * @brief 注册一个 DJI 电机实例
 *
 * 推荐先在上层按结构体初始化方式填好 `Motor_Init_Config_s`，
 * 再调用该函数完成注册。
 *
 * @attention M2006/M3508 的反馈 ID 为 `0x200 + id`，
 *            GM6020 的反馈 ID 为 `0x204 + id`，
 *            同一 CAN 总线上请避免冲突。
 *
 * @param config 电机初始化配置
 * @return 电机实例指针
 */
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 设置电机参考值
 * @param motor 电机实例
 * @param ref 参考值
 */
void DJIMotorSetRef(DJIMotorInstance *motor, float ref);

/**
 * @brief 切换反馈来源
 * @param motor 电机实例
 * @param loop 目标闭环类型
 * @param type 反馈来源类型
 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type);

/**
 * @brief 执行 DJI 电机统一控制
 *
 * 该函数通常在电机任务中周期调用，负责遍历所有实例并发送控制报文。
 */
void DJIMotorControl();

/**
 * @brief 设置前馈类型
 * @param motor 电机实例
 * @param feedfoward_loop 前馈类型
 */
void DJIMotorSetFeedfoward(DJIMotorInstance *motor, Feedfoward_Type_e feedfoward_loop);

/**
 * @brief 停止电机输出
 * @param motor 电机实例
 */
void DJIMotorStop(DJIMotorInstance *motor);

/**
 * @brief 使能电机输出
 * @param motor 电机实例
 */
void DJIMotorEnable(DJIMotorInstance *motor);

/**
 * @brief 切换电机外环类型
 * @param motor 电机实例
 * @param outer_loop 外环类型
 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);

#endif // DJI_MOTOR_H
