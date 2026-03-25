#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"

#include "bmi088.h"
#include "dmmotor.h"
#include "vofa.h"
#include "robot_cmd.h"

#include "xrobot_imu_driver.h"

/*
 * 云台控制模块：
 * 1. 初始化偏航轴和俯仰轴电机
 * 2. 根据上层命令更新云台目标角
 * 3. 向其他模块发布云台姿态和电机反馈
 */

extern INS_t INS;
extern ImuData imu_data;

extern Vision_Recv_s *vision_recv_data; // 视觉接收数据指针
extern Vision_Send_s vision_send_data;  // 视觉发送数据

/* IMU 姿态数据，作为云台控制的主要反馈来源。 */
static attitude_t *gimba_IMU_data;
static DJIMotorInstance *yaw_motor, *pitch_motor;

/* 云台偏航轴与俯仰轴直驱电机实例。 */
DMMotorInstance *dmmotor_yaw1;
DMMotorInstance *dmmotor_yaw2;
DMMotorInstance *dmmotor_pitch;

/* 用于接收控制命令和上报云台状态的消息通道。 */
static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

static Chassis_Upload_Data_s chassis_real_speed;
static Subscriber_t *chassis_speed_sub;
// static float yaw_gyro_feedforward = -0.472267985;

// static float yaw_current_forward_abs = 1600.0f;
// static float pitch_current_forward_abs = 1600.0f;

/* 启动时记录的 IMU 零点偏移，用于将相对控制量转换为绝对目标角。 */
float begin_xrimu_yaw = 0;
float begin_xrimu_pitch = 0;

/* 下发给偏航轴和俯仰轴的绝对目标角。 */
float yaw1_aim_angle = 0;
float pitch_aim_angle = 0;

// float shootData[2] = {0};
// static float yaw_current_feedforward = 0.f;
// static USARTInstance *vofa_usart_instance;

/**
 * @brief 初始化电机参数、消息通道和 IMU 参考零点
 *
 * 云台共使用三个 DM 电机：
 * - `dmmotor_yaw1`：主偏航控制电机
 * - `dmmotor_yaw2`：副偏航电机
 * - `dmmotor_pitch`：俯仰控制电机
 */
void GimbalInit()
{
    /* 先初始化惯导，并缓存姿态数据指针。 */
    gimba_IMU_data = INS_Init();

    /* 俯仰轴电机参数配置。 */
    Motor_Init_Config_s dm4310_pitch = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 6,
            .rx_id = 16
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.30,
                .Ki = 0.055,
                .Kd = 0.006,
                .CoefA = 0.5,
                .CoefB = 0.6,
                .DeadBand = 0.00001,
                .Output_LPF_RC = 0.01,
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate |
                           PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 8,
                .MaxOut = 30,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL
        },
        .motor_type = no_set_zero
    };

    /* 主偏航电机参数配置。 */
    Motor_Init_Config_s dm4310_yaw1 = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 7,
            .rx_id = 17
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.22,
                .Ki = 0.01,
                .Kd = 0.008,
                .CoefA = 0.5,
                .CoefB = 0.6,
                .DeadBand = 0.00001,
                .Output_LPF_RC = 0.01,
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate |
                           PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 3,
                .MaxOut = 30,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = IMU_FEED,
            .speed_feedback_source = IMU_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL
        },
        .motor_type = no_set_zero
    };

    /* 副偏航电机参数配置。 */
    Motor_Init_Config_s dm8006_yaw2 = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 8,
            .rx_id = 18
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.20,
                .Ki = 0.05,
                .Kd = 0.006,
                .CoefA = 0.5,
                .CoefB = 0.6,
                .DeadBand = 0.0001,
                .Output_LPF_RC = 0.01,
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate |
                           PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 1,
                .MaxOut = 45,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = IMU_FEED,
            .speed_feedback_source = IMU_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL
        },
        .motor_type = no_set_zero
    };

    dmmotor_yaw1 = DMMotorInit(&dm4310_yaw1);
    dmmotor_yaw2 = DMMotorInit(&dm8006_yaw2);
    dmmotor_pitch = DMMotorInit(&dm4310_pitch);

    /* 上电后先将参考值置为安全初始位置。 */
    DMMotorSetRef(dmmotor_yaw1, 0.0f);
    DMMotorSetRef(dmmotor_pitch, 0.0f);

    /* 注册控制环使用的消息通道。 */
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    chassis_speed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    /* 记录启动时的 IMU 姿态，作为后续命令参考原点。 */
    begin_xrimu_yaw = imu_data.eulr.yaw;
    begin_xrimu_pitch = imu_data.eulr.roll;
}

float degree;

/**
 * @brief 云台周期控制任务
 *
 * 执行流程：
 * 1. 获取最新的云台控制指令和底盘反馈
 * 2. 根据当前云台模式切换执行逻辑
 * 3. 基于 IMU 参考系更新目标角度
 * 4. 发布最新云台反馈数据
 */
void GimbalTask()
{
    /* 获取最新的控制指令和底盘反馈。 */
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    SubGetMessage(chassis_speed_sub, &chassis_real_speed);

    /* 根据当前云台模式选择电机执行方式。 */
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        /* 关闭输出，同时刷新当前的绝对参考原点。 */
        DMMotorStop(dmmotor_yaw1);
        DMMotorStop(dmmotor_yaw2);
        DMMotorStop(dmmotor_pitch);
        begin_xrimu_yaw = imu_data.eulr.yaw - gimbal_cmd_recv.yaw;
        begin_xrimu_pitch = imu_data.eulr.roll - gimbal_cmd_recv.pitch;
        yaw1_aim_angle = reset_imu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        DMMotorSetRef(dmmotor_yaw1, yaw1_aim_angle);
        pitch_aim_angle = reset_imu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        DMMotorSetRef(dmmotor_pitch, pitch_aim_angle);
        break;

    case GIMBAL_GYRO_MODE:
        /* 使用 IMU 反馈进行闭环稳定控制。 */
        DMMotorEnable(dmmotor_yaw1);
        DMMotorEnable(dmmotor_yaw2);
        DMMotorEnable(dmmotor_pitch);
        yaw1_aim_angle = reset_imu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        DMMotorSetRef(dmmotor_yaw1, yaw1_aim_angle);
        pitch_aim_angle = reset_imu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        DMMotorSetRef(dmmotor_pitch, pitch_aim_angle);
        break;

    case GIMBAL_FREE_MODE:
        /* 保持电机使能，并跟随当前相对目标角。 */
        DMMotorEnable(dmmotor_yaw1);
        DMMotorEnable(dmmotor_yaw2);
        DMMotorEnable(dmmotor_pitch);
        yaw1_aim_angle = reset_imu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        DMMotorSetRef(dmmotor_yaw1, yaw1_aim_angle);
        pitch_aim_angle = reset_imu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        DMMotorSetRef(dmmotor_pitch, pitch_aim_angle);
        break;

    default:
        /* 未知模式下退回安全停机状态。 */
        DMMotorStop(dmmotor_yaw1);
        DMMotorStop(dmmotor_yaw2);
        DMMotorStop(dmmotor_pitch);
        break;
    }

    /* 预留俯仰轴重力补偿扩展位置。 */

    /* 更新反馈数据，供其他模块读取。 */
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle =
        dmmotor_yaw2->measure.position - dmmotor_yaw1->measure.position;

    /* 将偏航差值由弧度转换为角度。 */
    degree = gimbal_feedback_data.yaw_motor_single_round_angle * 180.0f / 3.1415926f;

    /* 将角度归一化到 [-180, 180] 区间，便于下游模块使用。 */
    degree = fmodf(degree + 180.0f, 360.0f);
    if (degree < 0) {
        degree += 360.0f;
    }
    degree -= 180.0f;

    /* 将最新云台状态发布到消息中心。 */
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    // shootData[0] = dmmotor_pitch->measure.position;
    // shootData[1] = dmmotor_pitch->measure.torque;
    // vofa_justfloat_output(shootData, 2, &huart10);
}
