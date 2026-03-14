// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"

#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

#include "main.h"
#include "transfer_image.h"
#include <string.h>

#include "gimbal.h"
#include "dmmotor.h"

#include "xrobot_imu_driver.h"

extern DMMotorInstance *dmmotor_pitch;
extern ImuData imu_data;
extern float begin_xrimu_yaw;
extern float begin_xrimu_pitch;

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Image_RC_ctrl_t *image_rc_data;  // 图传遥控器的数据,初始化时返回

Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;

uint8_t remote_flag=0;
uint8_t stop_flag=0;
uint8_t image_flag=0;

float vision_recv_data_aimPitch=0;

static uint8_t key_image_flag=0;

float rerange_imu_data_range(float data)
{
    if (data>180){
        data=data-360;}
    else if (data<-180){
        data=data+360;}
    return data;
}
RC_ctrl_t image_rc_data_To_rc_data_t(Image_RC_ctrl_t *image_rc_data)
{
    RC_ctrl_t rc_data;
    rc_data.rc.dial=image_rc_data->rc.dial;
    rc_data.rc.rocker_l_=image_rc_data->rc.rocker_l_x;
    rc_data.rc.rocker_l1=image_rc_data->rc.rocker_l_y;
    rc_data.rc.rocker_r_=image_rc_data->rc.rocker_r_x;
    rc_data.rc.rocker_r1=image_rc_data->rc.rocker_r_y;
    switch (image_rc_data->rc.switch_sw)
    {
    case 0x01:
        rc_data.rc.switch_right = 1;
        break;
    case 0x02:
        rc_data.rc.switch_right = 3;
        break;
    case 0x03:
        rc_data.rc.switch_right = 2;
        break;
    }
    if(image_rc_data->rc.trigger)
    {rc_data.rc.dial=500;}
    return rc_data;
}


void RobotCMDInit()
{
    image_rc_data = TransferImageInit(&huart1);
    rc_data = RemoteControlInit(&huart5);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart9); // 视觉通信虚拟串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x06,
            .rx_id = 0x05,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入

}

// 将弧度转换为角度，并将范围限制在 [-180, 180]
float radian_to_degree_180(float radian) {
    // 首先转换为角度
    float degree = radian * 180.0f / 3.1415926f;
    
    // 使用fmod函数规范化到 [-180, 180] 范围
    degree = fmodf(degree + 180.0f, 360.0f);
    if (degree < 0) {
        degree += 360.0f;
    }
    degree -= 180.0f;
    
    return degree;
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    // if (angle > YAW_ALIGN_ANGLE)
    //     chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    // else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
    //     chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    // else
    //     chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
     angle = radian_to_degree_180(angle);
     chassis_cmd_send.offset_angle = -angle;
#endif
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */

static uint8_t change_flag=0;//控制摩擦轮模式切换

float error_yaw=0;

float error_pitch=0;

static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode =  GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode =  GIMBAL_GYRO_MODE;
    }

    // 云台参数,确定云台控制数据
    //自瞄模式控制
    if(switch_is_mid(rc_data[TEMP].rc.switch_left) || image_flag)
    {vision_send_data.mode=0x01;}
    else
    {vision_send_data.mode=0x00;}

    if ((switch_is_mid(rc_data[TEMP].rc.switch_left) || image_flag) && vision_recv_data->tracking == 1 ) // 左侧开关状态为[中],视觉模式
    {
        vision_recv_data_aimPitch=rerange_imu_data_range(vision_recv_data->aimPitch-180.0f);
        error_yaw = rerange_imu_data_range(vision_recv_data->aimYaw - imu_data.eulr.yaw);
        error_pitch = rerange_imu_data_range(vision_recv_data_aimPitch - imu_data.eulr.roll);
        if(abs(error_yaw)<=45 && abs(error_pitch)<=45) //保护角度
        {
            gimbal_cmd_send.yaw = vision_recv_data->aimYaw - begin_xrimu_yaw;
            gimbal_cmd_send.pitch = vision_recv_data_aimPitch - begin_xrimu_pitch;
        }
    }

    // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    if (switch_is_down(rc_data[TEMP].rc.switch_left) || vision_recv_data->tracking == 0)
    { // 按照摇杆的输出大小进行角度增量,增益系数需调整
        if ( (rc_data[TEMP].rc.rocker_l_>=10 || rc_data[TEMP].rc.rocker_l_<=-10 || rc_data[TEMP].rc.rocker_l1>=10 || rc_data[TEMP].rc.rocker_l1<=-10) 
            && gimbal_cmd_send.gimbal_mode !=  GIMBAL_ZERO_FORCE)
        {
            gimbal_cmd_send.yaw -= 0.002f * (float)rc_data[TEMP].rc.rocker_l_;
            
            if(gimbal_cmd_send.yaw>=180)
            {gimbal_cmd_send.yaw-=360;}
            else if(gimbal_cmd_send.yaw<=-180)
            {gimbal_cmd_send.yaw+=360;}

            if(rc_data[TEMP].rc.rocker_l1>0 && dmmotor_pitch->measure.position>-0.55)
            {
                gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
            }
            if(rc_data[TEMP].rc.rocker_l1<0 && dmmotor_pitch->measure.position< -0.0)
            {
                gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
            }


            // if(gimbal_cmd_send.pitch<43 && dmmotor_pitch->measure.position<0)
            // {gimbal_cmd_send.pitch=0;}
            // else if(gimbal_cmd_send.pitch<=-43.09)
            // {gimbal_cmd_send.pitch=-0.6;}
        }
    }
    // 云台软件限位

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vx = -30.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
    chassis_cmd_send.vy = -30.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1数值方向

    // 发射参数
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],弹舱打开
        ;                                            // 弹舱舵机控制,待添加servo_motor模块,开启
    else
        ; // 弹舱舵机控制,待添加servo_motor模块,关闭

    // 摩擦轮控制,拨轮向上打为负,向下为正
    if ((int)rc_data[TEMP].rc.dial < -500 && change_flag==0){
        change_flag=1;
        if(shoot_cmd_send.friction_mode == FRICTION_ON)
        {shoot_cmd_send.friction_mode = FRICTION_OFF;}
        else
        {shoot_cmd_send.friction_mode = FRICTION_ON;}
    } // 向上超过500,开关闭摩擦轮
    // else if((int)rc_data[TEMP].rc.dial < -100 && shoot_cmd_send.friction_mode == FRICTION_ON)//拨单盘控制
    // {shoot_cmd_send.load_mode = LOAD_REVERSE;}    
    else if((int)rc_data[TEMP].rc.dial>100  && shoot_cmd_send.friction_mode == FRICTION_ON)
    {shoot_cmd_send.load_mode = LOAD_1_BULLET;}

    if(rc_data[TEMP].rc.dial > -20 && rc_data[TEMP].rc.dial < 20)//不操作
    {shoot_cmd_send.load_mode = LOAD_STOP;change_flag=0;}

    // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
    // if (rc_data[TEMP].rc.dial > 500)
    //     shoot_cmd_send.load_mode = LOAD_BURSTFIRE;//连发
    // else if(rc_data[TEMP].rc.dial > 100)
    //     shoot_cmd_send.load_mode = LOAD_1_BULLET;//单发
    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 100;
    
}


/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    chassis_cmd_send.vx = -rc_data[TEMP].key[KEY_PRESS].d * 19000 + rc_data[TEMP].key[KEY_PRESS].a * 19000; // 系数待测
    chassis_cmd_send.vy = -rc_data[TEMP].key[KEY_PRESS].w * 19000 + rc_data[TEMP].key[KEY_PRESS].s * 19000;

    if (key_image_flag && vision_recv_data->tracking == 1 )
    {
        vision_recv_data_aimPitch=rerange_imu_data_range(vision_recv_data->aimPitch-180.0f);
        error_yaw = rerange_imu_data_range(vision_recv_data->aimYaw - imu_data.eulr.yaw);
        error_pitch = rerange_imu_data_range(vision_recv_data_aimPitch - imu_data.eulr.roll);
        if(abs(error_yaw)<=45 && abs(error_pitch)<=45) //保护角度
        {
            gimbal_cmd_send.yaw = vision_recv_data->aimYaw - begin_xrimu_yaw;
            gimbal_cmd_send.pitch = vision_recv_data_aimPitch - begin_xrimu_pitch;
        }
    }
    else
    {
        gimbal_cmd_send.yaw -= (float)rc_data[TEMP].mouse.x / 660 * 50; // 系数待测

        if(gimbal_cmd_send.yaw>=180)
        {gimbal_cmd_send.yaw-=360;}
        else if(gimbal_cmd_send.yaw<=-180)
        {gimbal_cmd_send.yaw+=360;}

        if((float)rc_data[TEMP].mouse.y>0 && dmmotor_pitch->measure.position>-0.55)
        {
            gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 20;
        }
        if((float)rc_data[TEMP].mouse.y<0 && dmmotor_pitch->measure.position< -0.0)
        {
            gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 20;
        }
    }

    //切换自瞄模式（右键）
    if (rc_data[TEMP].mouse.press_r)
    {key_image_flag = 1;}
    else if(rc_data[TEMP].mouse.press_r==0)
    {key_image_flag = 0;}

    //刷新UI（r）
    if (rc_data[TEMP].key[KEY_PRESS].r)
    {chassis_cmd_send.UI_flash_flag=1;}
    else if(rc_data[TEMP].key[KEY_PRESS].r == 0)
    {chassis_cmd_send.UI_flash_flag=0;}

    //按q和e切换底盘模式(左-中-右：q跟头,e小陀螺)
    static uint8_t chassis_mode=2;
    static uint8_t chassis_mode_change_flag=0;
    if (rc_data[TEMP].key[KEY_PRESS].q && chassis_mode_change_flag==0)
    {
        chassis_mode_change_flag = 1;
        chassis_mode=1;
    }
    else if(rc_data[TEMP].key[KEY_PRESS].e && chassis_mode_change_flag==0)
    {
        chassis_mode_change_flag = 1;
        chassis_mode=3;
    }
    else if(rc_data[TEMP].key[KEY_PRESS].q == 0 && rc_data[TEMP].key[KEY_PRESS].e == 0)
    { chassis_mode_change_flag = 0;}

    switch (chassis_mode)
    {
        case 1:
            chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            break;
        case 2:
            chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
            break;
        case 3:
            chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
            break;
        default:
            break;
    }

    //超电按住开启（shift）
    if (rc_data[TEMP].key[KEY_PRESS].shift )
    {chassis_cmd_send.CaoDian_flag = 1;}
    else
    { chassis_cmd_send.CaoDian_flag = 0;}

    //摩擦轮按下开关（f）
    if (rc_data[TEMP].key[KEY_PRESS].f && change_flag==0){
        change_flag=1;
        if(shoot_cmd_send.friction_mode == FRICTION_ON)
        {shoot_cmd_send.friction_mode = FRICTION_OFF;}
        else
        {shoot_cmd_send.friction_mode = FRICTION_ON;}
    }
    else if(rc_data[TEMP].key[KEY_PRESS].f == 0)
    {change_flag=0;}

    //鼠标左键射击
    if(rc_data[TEMP].mouse.press_l  && shoot_cmd_send.friction_mode == FRICTION_ON)
    {shoot_cmd_send.load_mode = LOAD_1_BULLET;}
    else if(rc_data[TEMP].mouse.press_l==0)
    {shoot_cmd_send.load_mode = LOAD_STOP;}
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    // // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    // if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    // {
    //     robot_state = ROBOT_STOP;
    //     gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    //     chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    //     shoot_cmd_send.load_mode = LOAD_STOP;
    //     LOGERROR("[CMD] emergency stop!");
    // }
    // // 遥控器右侧开关为[上],恢复正常运行
    // if (switch_is_up(rc_data[TEMP].rc.switch_right))
    // {
    //     robot_state = ROBOT_READY;
    //     shoot_cmd_send.shoot_mode = SHOOT_ON;
    //     LOGINFO("[CMD] reinstate, robot ready");
    // }
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */


void RobotCMDTask()
{ 
    static uint8_t mode_change_flag=1;//图传遥控器控制

    shoot_cmd_send.shoot_mode = SHOOT_ON;

    if(image_rc_data->rc.switch_sw!=0 && remote_flag==2 && stop_flag==0)
    {*rc_data=image_rc_data_To_rc_data_t(image_rc_data);}
    if(image_rc_data->rc.userkey_right && image_rc_data->rc.userkey_left && mode_change_flag)
    {
        if(stop_flag)
        {stop_flag=0;}
        else
        {stop_flag=1;}
        mode_change_flag=0;
    }
    else if(image_rc_data->rc.key_stop && mode_change_flag)
    {
        if(image_flag)
        {image_flag=0;vision_send_data.mode=0x00;}
        else
        {image_flag=1;vision_send_data.mode=0x01;}
        mode_change_flag=0;
    }
    else if(image_rc_data->rc.userkey_right && mode_change_flag)
    {remote_flag=1;}
    else if(image_rc_data->rc.userkey_left && mode_change_flag)
    {remote_flag=2;}
    else if(image_rc_data->rc.userkey_right==0 && image_rc_data->rc.userkey_left==0 && image_rc_data->rc.key_stop==0)
    {mode_change_flag=1;}
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();

    if(image_rc_data->rc.switch_sw!=0)
    {rc_data->rc.switch_left = remote_flag;}

    // 使用memcpy安全复制mouse和key结构体，防止编译错误，并添加空指针检查
    if(image_rc_data != NULL && rc_data != NULL && stop_flag==0)
    {
        memcpy(&(rc_data->mouse), &(image_rc_data->mouse), sizeof(rc_data->mouse));
        memcpy(&(rc_data->key), &(image_rc_data->key), sizeof(rc_data->key));
    }
    
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠

    if(stop_flag!=1)
    {
        if (switch_is_down(rc_data[TEMP].rc.switch_left) || switch_is_mid(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下]和[中],遥控器控制
            RemoteControlSet();
        else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
            MouseKeySet();
    }

    if(shoot_cmd_send.friction_mode == FRICTION_ON)
    {chassis_cmd_send.friction_flag = 1;}
    else
    {chassis_cmd_send.friction_flag = 0;}

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 设置视觉发送数据,还需增加加速度和角速度数据
    VisionSetFlag(0,vision_send_data.mode,30.0f);

    VisionSetAltitude(imu_data.eulr.yaw ,rerange_imu_data_range(imu_data.eulr.roll+180.0f), 0);

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置

    if (rc_data[TEMP].rc.switch_right==0 || stop_flag)//丢控保护
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode =  GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
    }

#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);

    VisionSend();
}
