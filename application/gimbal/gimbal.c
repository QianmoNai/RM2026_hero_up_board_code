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

extern INS_t INS;
extern ImuData imu_data;


extern Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
extern Vision_Send_s vision_send_data;  // 视觉发送数据

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;
DMMotorInstance *dmmotor_yaw1;
DMMotorInstance *dmmotor_yaw2;
DMMotorInstance *dmmotor_pitch;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static Chassis_Upload_Data_s chassis_real_speed;
static Subscriber_t *chassis_speed_sub; // 底盘反馈信息订阅者
//static float yaw_gyro_feedforward = -0.472267985;

//static float yaw_current_forward_abs = 1600.0f;
//static float pitch_current_forward_abs = 1600.0f;

float begin_xrimu_yaw = 0;
float begin_xrimu_pitch = 0;
float yaw1_aim_angle = 0;
float pitch_aim_angle = 0;

//float shootData[2]= {0};
//static float yaw_current_feedforward = 0.f;
// 定义VOFA+ USART实例
//static USARTInstance *vofa_usart_instance;
void GimbalInit()

{
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源,

        //-7.0
        Motor_Init_Config_s dm4310_pitch={
       .can_init_config ={
         .can_handle = &hcan1,
         .tx_id = 6,
         .rx_id = 16
       },
       .controller_param_init_config = {
           .angle_PID = {
                .Kp = 0.20,            // 0.17
                .Ki = 0.1,              //  0.008
                .Kd = 0.01,            //0.008
                .CoefA = 0.5,          // 0.5
                .CoefB = 0.6,          // 0.6
                .DeadBand = 0.00001,     // 0.005
                .Output_LPF_RC = 0.01, // 0.01
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 8, // 1
                .MaxOut = 30,      // 600
            },           
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,   //pitch电机标志
            .close_loop_type = ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,  
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL 
        },
        .motor_type = no_set_zero
    };
    //小yaw
    Motor_Init_Config_s dm4310_yaw1={
       .can_init_config ={
         .can_handle = &hcan1,  
         .tx_id = 7 ,
         .rx_id = 17
       },
       .controller_param_init_config = {
           .angle_PID = {
                .Kp = 0.28,            // 0.17
                .Ki = 0.006,              //  0.008
                .Kd = 0.01,            //0.008
                .CoefA = 0.5,          // 0.5
                .CoefB = 0.6,          // 0.6
                .DeadBand = 0.00001,     // 0.005
                .Output_LPF_RC = 0.01, // 0.01
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 1, // 1
                .MaxOut = 30,      // 600
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = IMU_FEED,
            .speed_feedback_source = IMU_FEED,
            .outer_loop_type = SPEED_LOOP,    //这里改成前馈计算和使用的标志位了，不是原来的意思，ANGLE_LOOP是被计算前馈yaw2，SPEED_LOOP是使用前馈数据yaw1
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,  
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL 
        },
        .motor_type = no_set_zero
    };

    //大yaw
    Motor_Init_Config_s dm8006_yaw2={
       .can_init_config ={
         .can_handle = &hcan2,
         .tx_id = 8 ,
         .rx_id = 18
       },
       .controller_param_init_config = {
           .angle_PID = {
                .Kp = 0.18,           // 减小Kp从0.2到0.15
                .Ki = 0.1,              // 保持或减小
                .Kd = 0.006,      // 0.006
                .CoefA = 0.5,          // 0.5
                .CoefB = 0.6,          // 0.6
                .DeadBand = 0.0001,     // 0.005
                .Output_LPF_RC = 0.01, // 0.01
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 1, // 1
                .MaxOut = 45,      // 600
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = IMU_FEED,
            .speed_feedback_source = IMU_FEED,
            .outer_loop_type = ANGLE_LOOP,          //这里改成前馈计算和使用的标志位了，不是原来的意思，ANGLE_LOOP是被计算反馈，SPEED_LOOP是使用反馈
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,  
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL 
        },
        .motor_type = no_set_zero
    };
    dmmotor_yaw1 = DMMotorInit(&dm4310_yaw1);
    dmmotor_yaw2 = DMMotorInit(&dm8006_yaw2);
    dmmotor_pitch = DMMotorInit(&dm4310_pitch);

    DMMotorSetRef(dmmotor_yaw1, 0.0f);
    DMMotorSetRef(dmmotor_pitch, 0.0f);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    chassis_speed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    begin_xrimu_yaw=imu_data.eulr.yaw;
    begin_xrimu_pitch=imu_data.eulr.roll;
}
float degree;

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{

    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    SubGetMessage(chassis_speed_sub, &chassis_real_speed);
    
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DMMotorStop(dmmotor_yaw1);
        DMMotorStop(dmmotor_yaw2);
        DMMotorStop(dmmotor_pitch);
        begin_xrimu_yaw=imu_data.eulr.yaw - gimbal_cmd_recv.yaw;
        begin_xrimu_pitch=imu_data.eulr.roll - gimbal_cmd_recv.pitch;
        yaw1_aim_angle = reset_imu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        DMMotorSetRef(dmmotor_yaw1, yaw1_aim_angle);
        pitch_aim_angle = reset_imu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        DMMotorSetRef(dmmotor_pitch, pitch_aim_angle);       
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DMMotorEnable(dmmotor_yaw1);
        DMMotorEnable(dmmotor_yaw2);
        DMMotorEnable(dmmotor_pitch);
        yaw1_aim_angle = reset_imu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        DMMotorSetRef(dmmotor_yaw1, yaw1_aim_angle);
        pitch_aim_angle = reset_imu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        DMMotorSetRef(dmmotor_pitch, pitch_aim_angle);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DMMotorEnable(dmmotor_yaw1);
        DMMotorEnable(dmmotor_yaw2);
        DMMotorEnable(dmmotor_pitch);
        yaw1_aim_angle = reset_imu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        DMMotorSetRef(dmmotor_yaw1, yaw1_aim_angle);
        pitch_aim_angle = reset_imu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        DMMotorSetRef(dmmotor_pitch, pitch_aim_angle);
        break;
    default:
        DMMotorStop(dmmotor_yaw1);
        DMMotorStop(dmmotor_yaw2);
        DMMotorStop(dmmotor_pitch);
        break;
    }
    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...

    // 设置反馈数据, 推送给视觉模块 
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = dmmotor_yaw2->measure.position-dmmotor_yaw1->measure.position;
    // 首先转换为角度
    degree = gimbal_feedback_data.yaw_motor_single_round_angle * 180.0f / 3.1415926f;
    
    // 使用fmod函数规范化到 [-180, 180] 范围
    degree = fmodf(degree + 180.0f, 360.0f);
    if (degree < 0) {
        degree += 360.0f;
    }
    degree -= 180.0f;
    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    
    // shootData[0]=dmmotor_pitch->measure.position;
    // shootData[1]=dmmotor_pitch->measure.torque;
    //vofa_justfloat_output(shootData, 2, &huart10);
}
