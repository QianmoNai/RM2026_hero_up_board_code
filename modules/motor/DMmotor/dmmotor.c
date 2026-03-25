#include "dmmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "ins_task.h"
#include "robot_cmd.h"
#include "robot_def.h"
#include "vofa.h"

#include "xrobot_imu_driver.h"

/* 达妙电机模块：
 * 1. 完成 CAN 报文编解码
 * 2. 为每个达妙电机实例创建独立控制任务
 * 3. 根据配置执行位置/速度复合控制
 */

extern INS_t INS;
extern ImuData imu_data;

extern Chassis_Upload_Data_s chassis_fetch_data; // 底盘反馈数据
extern Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 底盘控制指令

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];

/* 俯仰轴重力补偿拟合函数。 */
double tau_lower(double theta_rad)
{
    double mL = -0.55443236;
    double theta0 = -1.48681688;
    double C = 0.08980941;
    return mL * sin(theta_rad - theta0) + C;
}

double tau_upper(double theta_rad)
{
    double mL = -0.22157359;
    double theta0 = 4.80738329;
    double C = -0.87167813;
    return mL * sin(theta_rad - theta0) + C;
}

double tau_global(double theta_rad)
{
    double mL = -0.50313777;
    double theta0 = 6.73306800;
    double C = -0.87631187;
    return mL * sin(theta_rad - theta0) + C;
}

uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/**
 * @brief 发送达妙电机模式命令
 * @param cmd 命令类型
 * @param motor 电机实例
 */
static void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd;
    CANTransmit(motor->motor_can_instace, 1);
}

/**
 * @brief 解析达妙电机反馈报文
 * @param motor_can 收到数据的 CAN 实例
 */
static void DMMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp;
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &(motor->measure);

    DaemonReload(motor->motor_daemon);

    measure->last_position = measure->position;
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->position = uint_to_float(tmp, DM_P_MIN, DM_P_MAX, 16);

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = uint_to_float(tmp, DM_V_MIN, DM_V_MAX, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, DM_T_MIN, DM_T_MAX, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
}

/**
 * @brief 电机离线回调
 * @param motor_ptr 电机实例指针
 */
static void DMMotorLostCallback(void *motor_ptr)
{
}

/**
 * @brief 设置当前位置为电机零点
 * @param motor 电机实例
 */
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}

/**
 * @brief 初始化达妙电机实例
 * @param config 电机初始化配置
 * @return 电机实例指针
 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    DWT_Delay(0.1);

    /* 若配置为开机清零，则初始化后执行一次零点标定。 */
    if (config->motor_type == set_zero)
    {
        DMMotorCaliEncoder(motor);
    }

    DWT_Delay(0.1);
    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}

float reset_imu_data_range(float data)
{
    if (data > 180) {
        data = data - 360;
    } else if (data < -180) {
        data = data + 360;
    }
    return data;
}

/**
 * @brief 将俯仰指令从弧度制转换到当前 IMU 参考系角度
 */
float pitch_cmd_data_change(float cmd_pitch_data, float pitch_init_imu_data)
{
    const float RAD_TO_DEG = 180.0f / 3.14159265359f;
    float pitch_data = cmd_pitch_data * RAD_TO_DEG;
    pitch_data = reset_imu_data_range(pitch_init_imu_data - pitch_data);
    return pitch_data;
}

/* 以下变量主要用于达妙云台和拨弹控制调试。 */
float angle_feedback;
float yaw_1_angle_feedback;
float yaw_2_angle_feedback;
float yaw_1_angle_feedback1;
float yaw_2_angle_feedback1;
float loader_angle_feedback;
float pitch_1_angle_feedback;

float speed_ref;
float torque_ref;
float last_set_position = 0;
float now_set_position = 0;
float pitch_init_imu_data = 0;

float set1 = 0, set2 = 0, set = 0, set3 = 0, last_set = 0;
float err_feedback;
float err_feedback1;
uint8_t begain_fack_flag = 0;
float angle_feedback_difference = 0.0f;
uint8_t protect_flag = 0, protect_flag_count = 0;
float loader_set = 0.0f;

float motor_position_angle_err = 0.0f;
float forword_sppeed_feedback = 0.0f;
float err;

/**
 * @brief 达妙电机控制任务
 * @param argument 电机实例指针
 */
void DMMotorTask(void const *argument)
{
    DMMotorInstance *motor = (DMMotorInstance *)argument;
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    DMMotor_Send_s motor_send_mailbox;

    /* 根据不同控制拓扑提前写入一次固定参数。 */
    if (setting->outer_loop_type == SPEED_LOOP && setting->close_loop_type == ANGLE_AND_SPEED_LOOP) {
        motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
        motor_send_mailbox.velocity_des = float_to_uint(0, DM_V_MIN, DM_V_MAX, 12);
        motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
        motor_send_mailbox.Kp = 0x150;
        motor_send_mailbox.Kd = 0x19A;
        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);
        osDelay(1000);
        begain_fack_flag = 1;
    }
    else if (setting->close_loop_type == ANGLE_LOOP && setting->outer_loop_type == ANGLE_LOOP)
    {
        motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
        motor_send_mailbox.velocity_des = float_to_uint(0, DM_V_MIN, DM_V_MAX, 12);
        motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
        motor_send_mailbox.Kp = 0x0F6;
        motor_send_mailbox.Kd = 0x4CD;
        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);
    }

    while (1)
    {
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);

        /* 云台双环控制：位置外环 + 速度内环。 */
        if (setting->close_loop_type == ANGLE_AND_SPEED_LOOP) {
            if (setting->angle_feedback_source == MOTOR_FEED)
            {
                angle_feedback = motor->measure.position;
            }
            else if (setting->angle_feedback_source == BM1088_FEED)
            {
                angle_feedback = INS.Yaw;
            }
            else if (setting->angle_feedback_source == IMU_FEED)
            {
                angle_feedback = imu_data.eulr.yaw;
                if (setting->outer_loop_type == SPEED_LOOP)
                {
                    motor_position_angle_err = radian_to_degree_180(motor->measure.position);
                }
            }

            if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
                angle_feedback *= -1;

            if (setting->outer_loop_type == ANGLE_LOOP) {
                /* yaw2：根据位置偏差生成速度指令，并叠加底盘角速度补偿。 */
                set2 = motor_position_angle_err;
                speed_ref = -PIDCalculate(&motor->angle_PID, 0, set2);
                err_feedback = speed_ref;

                speed_ref += chassis_fetch_data.real_wz;
                chassis_fetch_data.real_wz = 0;
                speed_ref -= err_feedback1;
                err_feedback1 = 0.0f;
                yaw_2_angle_feedback = speed_ref;
                if (begain_fack_flag == 0) {
                    speed_ref = 0;
                }
                yaw_2_angle_feedback1 = speed_ref;
                motor_send_mailbox.Kd = 0x500;
                motor_send_mailbox.Kp = 0;
            }
            else if (setting->outer_loop_type == SPEED_LOOP)
            {
                /* yaw1：以 IMU 角度为主反馈，做主偏航控制。 */
                set1 = reset_imu_data_range(motor->pid_ref);
                speed_ref = PIDCalculate(&motor->angle_PID, angle_feedback, set1);
                speed_ref += 2.5 * err_feedback;
                err_feedback = 0.0f;
                yaw_1_angle_feedback = speed_ref;

                /* 机械限位保护。 */
                if (motor->measure.position > 0.34 && speed_ref > 0)
                {
                    err_feedback1 = speed_ref;
                    speed_ref = 0;
                }
                else if (motor->measure.position < -0.34 && speed_ref < 0)
                {
                    err_feedback1 = speed_ref;
                    speed_ref = 0;
                }
                yaw_1_angle_feedback1 = speed_ref;
                motor_send_mailbox.Kd = 0x500;
                motor_send_mailbox.Kp = 0;
            }

            motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
            motor_send_mailbox.velocity_des = float_to_uint(speed_ref, DM_V_MIN, DM_V_MAX, 12);
            motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
            motor_send_mailbox.Kp = 0;
        }
        else if (setting->close_loop_type == ANGLE_LOOP) {
            /* 单环模式：当前用于 pitch 或拨弹电机。 */
            set = motor->pid_ref;

            if (setting->outer_loop_type == ANGLE_LOOP)
            {
                /* pitch 电机以 IMU roll 为反馈做俯仰控制。 */
                motor_send_mailbox.Kd = 0x550;
                motor_send_mailbox.Kp = 0;

                speed_ref = -PIDCalculate(&motor->angle_PID, imu_data.eulr.roll, set);

                if (motor->measure.position > 0.05 && speed_ref > 0)
                {
                    speed_ref = 0;
                    motor_send_mailbox.torque_des = float_to_uint(5, DM_T_MIN, DM_T_MAX, 12);
                }
                else if (motor->measure.position < -0.6 && speed_ref < 0)
                {
                    speed_ref = 0;
                    motor_send_mailbox.torque_des = float_to_uint(-3, DM_T_MIN, DM_T_MAX, 12);
                }
                else
                {
                    motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
                }
                pitch_1_angle_feedback = speed_ref;
                motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
                motor_send_mailbox.velocity_des = float_to_uint(speed_ref, DM_V_MIN, DM_V_MAX, 12);
            }
            else if (setting->outer_loop_type == SPEED_LOOP)
            {
                /* 拨弹电机通过角度误差折算速度指令。 */
                if (motor->stop_flag == MOTOR_STOP) {
                    protect_flag = 0;
                }

                if (motor->measure.torque > 100) {
                    protect_flag_count++;
                    protect_flag = 1;
                }

                if (set > 12.5664) {
                    set -= 25.1328f;
                } else if (set < -12.5664) {
                    set += 25.1328f;
                }

                float motor_measure_position = motor->measure.position;
                err = set - motor_measure_position;
                if (err > 12.6) {
                    err -= 25.1328f;
                } else if (err < -12.6) {
                    err += 25.1328f;
                }
                speed_ref = PIDCalculate(&motor->angle_PID, 0, err) * 10;
                loader_angle_feedback = speed_ref;

                motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
                motor_send_mailbox.velocity_des = float_to_uint(speed_ref, DM_V_MIN, DM_V_MAX, 12);
                motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);

                motor_send_mailbox.Kp = 0;
                motor_send_mailbox.Kd = 0x500;
            }
        }

        /* 停机或过载保护时发送零指令。 */
        if (motor->stop_flag == MOTOR_STOP || protect_flag == 1) {
            motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
            motor_send_mailbox.velocity_des = float_to_uint(0, DM_V_MIN, DM_V_MAX, 12);
            motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
            motor_send_mailbox.Kp = 0;
            motor_send_mailbox.Kd = 0;
            motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
            motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
            motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
            motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
            motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
            motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
            motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
            motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);
            CANTransmit(motor->motor_can_instace, 1);
        }

        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);

        CANTransmit(motor->motor_can_instace, 1);
        osDelay(5);
    }
}

/**
 * @brief 为所有已注册的达妙电机创建任务
 */
void DMMotorControlInit()
{
    char dm_task_name[5] = "dm";
    if (!idx)
        return;

    for (size_t i = 0; i < idx; i++)
    {
        char dm_id_buff[2] = {0};
        __itoa(i, dm_id_buff, 10);
        strcat(dm_task_name, dm_id_buff);
        osThreadDef(dm_task_name, DMMotorTask, osPriorityNormal, 0, 128);
        dm_task_handle[i] = osThreadCreate(osThread(dm_task_name), dm_motor_instance[i]);
    }
}
