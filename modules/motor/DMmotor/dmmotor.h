#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

/**
 * @file dmmotor.h
 * @brief 达妙电机驱动接口与数据结构定义
 */

#define DM_MOTOR_CNT 4

/* 达妙电机协议中的位置、速度、力矩范围。 */
#define DM_P_MIN  (-12.5f)
#define DM_P_MAX  12.5f
#define DM_V_MIN  (-45.0f)
#define DM_V_MAX  45.0f
#define DM_T_MIN  (-18.0f)
#define DM_T_MAX   18.0f

/**
 * @brief 达妙电机测量数据
 */
typedef struct
{
    uint8_t id;
    uint8_t state;
    float velocity;
    float last_position;
    float position;
    float torque;
    float T_Mos;
    float T_Rotor;
    int32_t total_round;
} DM_Motor_Measure_s;

/**
 * @brief 达妙电机发送报文打包结构
 */
typedef struct
{
    uint16_t position_des;
    uint16_t velocity_des;
    uint16_t torque_des;
    uint16_t Kp;
    uint16_t Kd;
} DMMotor_Send_s;

/**
 * @brief 达妙电机实例
 */
typedef struct
{
    DM_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    PIDInstance current_PID;
    PIDInstance speed_PID;
    PIDInstance angle_PID;
    float *other_angle_feedback_ptr;
    float *other_speed_feedback_ptr;
    float *speed_feedforward_ptr;
    float *current_feedforward_ptr;
    float pid_ref;
    Motor_Working_Type_e stop_flag;
    CANInstance *motor_can_instace;
    DaemonInstance *motor_daemon;
    uint32_t lost_cnt;
} DMMotorInstance;

/**
 * @brief 达妙电机控制命令
 */
typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,    // 电机模式使能命令
    DM_CMD_RESET_MODE = 0xfd,    // 停止命令
    DM_CMD_ZERO_POSITION = 0xfe, // 将当前位置设为零点
    DM_CMD_CLEAR_ERROR = 0xfb    // 清除电机错误
} DMMotor_Mode_e;

/**
 * @brief 初始化达妙电机实例
 * @param config 电机初始化配置
 * @return 电机实例指针
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 设置电机参考值
 * @param motor 电机实例
 * @param ref 参考值
 */
void DMMotorSetRef(DMMotorInstance *motor, float ref);

/**
 * @brief 切换电机外环类型
 * @param motor 电机实例
 * @param closeloop_type 目标外环类型
 */
void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e closeloop_type);

/**
 * @brief 使能电机输出
 * @param motor 电机实例
 */
void DMMotorEnable(DMMotorInstance *motor);

/**
 * @brief 停止电机输出
 * @param motor 电机实例
 */
void DMMotorStop(DMMotorInstance *motor);

/**
 * @brief 校准电机编码器零点
 * @param motor 电机实例
 */
void DMMotorCaliEncoder(DMMotorInstance *motor);

/**
 * @brief 创建所有达妙电机控制任务
 */
void DMMotorControlInit();

void read_can2_motor_ctrl_fbdata(uint16_t id);
void read_can1_motor_ctrl_fbdata(uint16_t id);

/**
 * @brief 将浮点数映射到无符号整数区间
 */
uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);

/**
 * @brief 将无符号整数映射回浮点数区间
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits);

/**
 * @brief 将角度归一化到 [-180, 180]
 */
float reset_imu_data_range(float data);

#endif // DMMOTOR_H
