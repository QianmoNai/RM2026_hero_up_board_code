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
#include "shoot.h"

#include "xrobot_imu_driver.h"
#include "slope.h"

/*
 * 机器人指令中枢：
 * 1. 读取遥控器、图传和视觉输入
 * 2. 生成底盘、云台、发射模块的控制指令
 * 3. 回传视觉模块所需的状态信息
 */

/*
 * 机器人指令中枢：
 * 1. 读取遥控器、图传和视觉输入
 * 2. 生成底盘、云台、发射三个应用模块的控制命令
 * 3. 回传视觉所需的状态信息
 */

extern DMMotorInstance *dmmotor_pitch;
extern ImuData imu_data;
extern float begin_xrimu_yaw;
extern float begin_xrimu_pitch;

static DJIMotorInstance *cmd_friction_l;
static DJIMotorInstance *cmd_friction_r;

static Slope_s slope_w, slope_a, slope_s, slope_d;

#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI)
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI)

#ifdef GIMBAL_BOARD
#include "can_comm.h"
static CANCommInstance *cmd_can_comm;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;
static Subscriber_t *chassis_feed_sub;
#endif

Chassis_Ctrl_Cmd_s chassis_cmd_send;
Chassis_Upload_Data_s chassis_fetch_data;

static RC_ctrl_t *rc_data;
static Image_RC_ctrl_t *image_rc_data;

Vision_Recv_s *vision_recv_data;
Vision_Send_s vision_send_data;

static Publisher_t *gimbal_cmd_pub;
static Subscriber_t *gimbal_feed_sub;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;

static Publisher_t *shoot_cmd_pub;
static Subscriber_t *shoot_feed_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_send;
static Shoot_Upload_Data_s shoot_fetch_data;

static Robot_Status_e robot_state;

BMI088Instance *bmi088_test;
BMI088_Data_t bmi088_data;

uint8_t remote_flag = 0;
uint8_t stop_flag = 0;
uint8_t image_flag = 0;

float vision_recv_data_aimPitch = 0;

static uint8_t key_image_flag = 0;
static uint8_t autofire_remote = 0;

float rerange_imu_data_range(float data)
{
    // 将角度限制到 [-180, 180]，便于统一计算偏差
    if (data > 180) {
        data = data - 360;
    } else if (data < -180) {
        data = data + 360;
    }
    return data;
}

RC_ctrl_t image_rc_data_To_rc_data_t(Image_RC_ctrl_t *image_rc_data)
{
    // 将图传遥控数据转换为通用遥控器数据结构
    RC_ctrl_t rc_data;
    rc_data.rc.dial = image_rc_data->rc.dial;
    rc_data.rc.rocker_l_ = image_rc_data->rc.rocker_l_x;
    rc_data.rc.rocker_l1 = image_rc_data->rc.rocker_l_y;
    rc_data.rc.rocker_r_ = image_rc_data->rc.rocker_r_x;
    rc_data.rc.rocker_r1 = image_rc_data->rc.rocker_r_y;

    switch (image_rc_data->rc.switch_sw)
    {
    // 图传三挡开关编码与遥控器定义不同，这里做映射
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

    if (image_rc_data->rc.trigger) {
        // 图传扳机作为自动开火允许标志
        autofire_remote = 1;
    } else {
        autofire_remote = 0;
    }

    return rc_data;
}

void RobotCMDInit()
{
    // 初始化底盘键盘控制的斜坡，减小速度突变
    SlopeInit(&slope_w, 200, 200);
    SlopeInit(&slope_a, 200, 200);
    SlopeInit(&slope_s, 200, 200);
    SlopeInit(&slope_d, 200, 200);

    // 初始化图传、遥控器和视觉通信
    image_rc_data = TransferImageInit(&huart1);
    rc_data = RemoteControlInit(&huart5);
    vision_recv_data = VisionInit(&huart9);

    // 注册云台和发射机构消息通道
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif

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
#endif

    gimbal_cmd_send.pitch = 0;
    robot_state = ROBOT_READY;
}

float radian_to_degree_180(float radian)
{
    // 弧度转角度，并归一化到 [-180, 180]
    float degree = radian * 180.0f / 3.1415926f;

    degree = fmodf(degree + 180.0f, 360.0f);
    if (degree < 0) {
        degree += 360.0f;
    }
    degree -= 180.0f;

    return degree;
}

static void CalcOffsetAngle()
{
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle;

#if YAW_ECD_GREATER_THAN_4096
    // 根据云台偏航轴当前角度计算底盘跟随偏移角
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else
    // 使用 IMU 角度时，直接取相反数作为偏移角
    angle = radian_to_degree_180(angle);
    chassis_cmd_send.offset_angle = -angle;
#endif
}

static uint8_t change_flag = 0;

float error_yaw = 0;
float error_pitch = 0;

static void RemoteControlSet()
{
    // 右拨杆决定底盘模式，云台保持陀螺仪控制
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right))
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }

    if (switch_is_mid(rc_data[TEMP].rc.switch_left) || image_flag) {
        // 左拨杆中位或图传强制开启时，允许视觉模式参与
        vision_send_data.mode = 0x01;
    } else {
        vision_send_data.mode = 0x00;
    }

    if ((switch_is_mid(rc_data[TEMP].rc.switch_left) || image_flag) && vision_recv_data->tracking == 1)
    {
        // 视觉跟踪有效且偏差可接受时，直接更新云台目标角
        vision_recv_data_aimPitch = rerange_imu_data_range(vision_recv_data->aimPitch - 180.0f);
        error_yaw = rerange_imu_data_range(vision_recv_data->aimYaw - imu_data.eulr.yaw);
        error_pitch = rerange_imu_data_range(vision_recv_data_aimPitch - imu_data.eulr.roll);
        if (abs(error_yaw) <= 45 && abs(error_pitch) <= 45)
        {
            gimbal_cmd_send.yaw = vision_recv_data->aimYaw - begin_xrimu_yaw;
            gimbal_cmd_send.pitch = vision_recv_data_aimPitch - begin_xrimu_pitch;
        }
    }

    if (switch_is_down(rc_data[TEMP].rc.switch_left) || vision_recv_data->tracking == 0)
    {
        // 非视觉接管状态下，使用左摇杆手动控制云台
        if ((rc_data[TEMP].rc.rocker_l_ >= 10 || rc_data[TEMP].rc.rocker_l_ <= -10 ||
             rc_data[TEMP].rc.rocker_l1 >= 10 || rc_data[TEMP].rc.rocker_l1 <= -10) &&
            gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
        {
            gimbal_cmd_send.yaw -= 0.002f * (float)rc_data[TEMP].rc.rocker_l_;

            if (gimbal_cmd_send.yaw >= 180) {
                gimbal_cmd_send.yaw -= 360;
            } else if (gimbal_cmd_send.yaw <= -180) {
                gimbal_cmd_send.yaw += 360;
            }

            if (rc_data[TEMP].rc.rocker_l1 > 0 && dmmotor_pitch->measure.position > -0.55) {
                gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
            }
            if (rc_data[TEMP].rc.rocker_l1 < 0 && dmmotor_pitch->measure.position < -0.0) {
                gimbal_cmd_send.pitch += 0.001f * (float)rc_data[TEMP].rc.rocker_l1;
            }
        }
    }

    // 右摇杆控制底盘平移
    chassis_cmd_send.vx = -30.0f * (float)rc_data[TEMP].rc.rocker_r_;
    chassis_cmd_send.vy = -30.0f * (float)rc_data[TEMP].rc.rocker_r1;

    if ((int)rc_data[TEMP].rc.dial < -500 && change_flag == 0) {
        // 拨轮向下拨动一次，切换摩擦轮启停
        change_flag = 1;
        if (shoot_cmd_send.friction_mode == FRICTION_ON) {
            shoot_cmd_send.friction_mode = FRICTION_OFF;
        } else {
            shoot_cmd_send.friction_mode = FRICTION_ON;
        }
    } else if ((int)rc_data[TEMP].rc.dial > 100 && shoot_cmd_send.friction_mode == FRICTION_ON) {
        // 拨轮上拨时触发单发
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }

    if (rc_data[TEMP].rc.dial > -20 && rc_data[TEMP].rc.dial < 20) {
        shoot_cmd_send.load_mode = LOAD_STOP;
        change_flag = 0;
    }

    if (shoot_cmd_send.friction_mode == FRICTION_ON && autofire_remote && vision_recv_data->fire) {
        // 图传扳机允许时，根据视觉开火信号触发发射
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }

    shoot_cmd_send.shoot_rate = 200;
}

static void MouseKeySet()
{
    // WASD 控制底盘，经过斜坡处理以平滑加减速
    int64_t w, a, s, d;
    w = rc_data[TEMP].key[KEY_PRESS].w * 15000;
    a = rc_data[TEMP].key[KEY_PRESS].a * 15000;
    s = rc_data[TEMP].key[KEY_PRESS].s * 15000;
    d = rc_data[TEMP].key[KEY_PRESS].d * 15000;

    static int64_t w_last = 0, a_last = 0, s_last = 0, d_last = 0;
    w = SlopeUpdate(&slope_w, w, w_last);
    a = SlopeUpdate(&slope_a, a, a_last);
    s = SlopeUpdate(&slope_s, s, s_last);
    d = SlopeUpdate(&slope_d, d, d_last);
    chassis_cmd_send.vx = -d + a;
    chassis_cmd_send.vy = -w + s;
    w_last = w;
    a_last = a;
    s_last = s;
    d_last = d;

    if (key_image_flag && vision_recv_data->tracking == 1)
    {
        // 鼠标右键按下时允许视觉接管瞄准
        vision_recv_data_aimPitch = rerange_imu_data_range(vision_recv_data->aimPitch - 180.0f);
        error_yaw = rerange_imu_data_range(vision_recv_data->aimYaw - imu_data.eulr.yaw);
        error_pitch = rerange_imu_data_range(vision_recv_data_aimPitch - imu_data.eulr.roll);
        if (abs(error_yaw) <= 45 && abs(error_pitch) <= 45)
        {
            gimbal_cmd_send.yaw = vision_recv_data->aimYaw - begin_xrimu_yaw;
            gimbal_cmd_send.pitch = vision_recv_data_aimPitch - begin_xrimu_pitch;
        }
    }
    else
    {
        // 普通键鼠模式下，鼠标直接控制云台姿态
        gimbal_cmd_send.yaw -= (float)rc_data[TEMP].mouse.x / 660 * 50;

        if (gimbal_cmd_send.yaw >= 180) {
            gimbal_cmd_send.yaw -= 360;
        } else if (gimbal_cmd_send.yaw <= -180) {
            gimbal_cmd_send.yaw += 360;
        }

        if ((float)rc_data[TEMP].mouse.y > 0 && dmmotor_pitch->measure.position > -0.55) {
            gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 20;
        }
        if ((float)rc_data[TEMP].mouse.y < 0 && dmmotor_pitch->measure.position < -0.0) {
            gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 20;
        }
    }

    if (rc_data[TEMP].mouse.press_r) {
        key_image_flag = 1;
    } else if (rc_data[TEMP].mouse.press_r == 0) {
        key_image_flag = 0;
    }

    if (rc_data[TEMP].key[KEY_PRESS].r) {
        chassis_cmd_send.UI_flash_flag = 1;
    } else if (rc_data[TEMP].key[KEY_PRESS].r == 0) {
        chassis_cmd_send.UI_flash_flag = 0;
    }

    static uint8_t chassis_mode = 2;
    static uint8_t chassis_mode_change_flag = 0;
    // Q/E 键切换底盘跟随、普通和小陀螺模式
    if (rc_data[TEMP].key[KEY_PRESS].q && chassis_mode_change_flag == 0)
    {
        chassis_mode_change_flag = 1;
        chassis_mode = 1;
    }
    else if (rc_data[TEMP].key[KEY_PRESS].e && chassis_mode_change_flag == 0)
    {
        chassis_mode_change_flag = 1;
        chassis_mode = 3;
    }
    else if (rc_data[TEMP].key[KEY_PRESS].q == 0 && rc_data[TEMP].key[KEY_PRESS].e == 0)
    {
        chassis_mode_change_flag = 0;
    }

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

    if (rc_data[TEMP].key[KEY_PRESS].shift) {
        // Shift 对应底盘特殊动作标志
        chassis_cmd_send.CaoDian_flag = 1;
    } else {
        chassis_cmd_send.CaoDian_flag = 0;
    }

    if (rc_data[TEMP].key[KEY_PRESS].f && change_flag == 0) {
        change_flag = 1;
        if (shoot_cmd_send.friction_mode == FRICTION_ON) {
            shoot_cmd_send.friction_mode = FRICTION_OFF;
        } else {
            shoot_cmd_send.friction_mode = FRICTION_ON;
        }
    } else if (rc_data[TEMP].key[KEY_PRESS].f == 0) {
        change_flag = 0;
    }

    static uint8_t autofire_change_flag = 0;
    static uint8_t autofire_flag = 1;
    static uint8_t fire;
    // G 键切换是否允许视觉自动开火
    if (rc_data[TEMP].key[KEY_PRESS].g && autofire_change_flag == 0)
    {
        autofire_change_flag = 1;
        if (autofire_flag == 1) {
            autofire_flag = 0;
        } else {
            autofire_flag = 1;
        }
    }
    else if (rc_data[TEMP].key[KEY_PRESS].g == 0)
    {
        autofire_change_flag = 0;
    }

    fire = vision_recv_data->fire;
    if (autofire_flag == 0)
    {
        fire = 0;
        chassis_cmd_send.auto_fire = 0;
    }
    else
    {
        fire = vision_recv_data->fire;
        chassis_cmd_send.auto_fire = 1;
    }

    if ((rc_data[TEMP].mouse.press_l || ((fire && rc_data[TEMP].mouse.press_l) && rc_data[TEMP].mouse.press_r)) &&
        shoot_cmd_send.friction_mode == FRICTION_ON)
    {
        // 左键负责手动单发，满足条件时可叠加视觉开火判定
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    }
    else if ((rc_data[TEMP].mouse.press_l == 0 && (!fire || !rc_data[TEMP].mouse.press_r)) ||
             shoot_cmd_send.friction_mode == FRICTION_OFF)
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

static void EmergencyHandler()
{
    // if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP)
    // {
    //     robot_state = ROBOT_STOP;
    //     gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    //     chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    //     shoot_cmd_send.load_mode = LOAD_STOP;
    //     LOGERROR("[CMD] emergency stop!");
    // }
    // if (switch_is_up(rc_data[TEMP].rc.switch_right))
    // {
    //     robot_state = ROBOT_READY;
    //     shoot_cmd_send.shoot_mode = SHOOT_ON;
    //     LOGINFO("[CMD] reinstate, robot ready");
    // }
}

void RobotCMDTask()
{
    static uint8_t mode_change_flag = 1;

    // 默认保持发射模块允许状态，停机逻辑在后面统一处理
    shoot_cmd_send.shoot_mode = SHOOT_ON;

    if (image_rc_data->rc.switch_sw != 0 && remote_flag == 2 && stop_flag == 0)
    {
        // 图传接管遥控时，用图传数据覆盖遥控器拨杆信息
        *rc_data = image_rc_data_To_rc_data_t(image_rc_data);
    }
    if (image_rc_data->rc.userkey_right && image_rc_data->rc.userkey_left && mode_change_flag)
    {
        // 左右用户键同时按下，切换整车停机状态
        if (stop_flag) {
            stop_flag = 0;
        } else {
            stop_flag = 1;
        }
        mode_change_flag = 0;
    }
    else if (image_rc_data->rc.key_stop && mode_change_flag)
    {
        // 停止键单独使用时，仅切换视觉模式开关
        if (image_flag) {
            image_flag = 0;
            vision_send_data.mode = 0x00;
        } else {
            image_flag = 1;
            vision_send_data.mode = 0x01;
        }
        mode_change_flag = 0;
    }
    else if (image_rc_data->rc.userkey_right && mode_change_flag)
    {
        // 切换为本地遥控器控制优先
        remote_flag = 1;
    }
    else if (image_rc_data->rc.userkey_left && mode_change_flag)
    {
        // 切换为图传控制优先
        remote_flag = 2;
    }
    else if (image_rc_data->rc.userkey_right == 0 &&
             image_rc_data->rc.userkey_left == 0 &&
             image_rc_data->rc.key_stop == 0)
    {
        mode_change_flag = 1;
    }

#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    CalcOffsetAngle();

    if (image_rc_data->rc.switch_sw != 0)
    {
        // 将当前控制来源映射到左拨杆，复用后面的输入分支判断
        rc_data->rc.switch_left = remote_flag;
    }

    if (image_rc_data != NULL && rc_data != NULL && stop_flag == 0)
    {
        // 键鼠输入统一由图传链路同步过来
        memcpy(&(rc_data->mouse), &(image_rc_data->mouse), sizeof(rc_data->mouse));
        memcpy(&(rc_data->key), &(image_rc_data->key), sizeof(rc_data->key));
    }

    if (stop_flag != 1)
    {
        // 左拨杆下/中为遥控器控制，上为键鼠控制
        if (switch_is_down(rc_data[TEMP].rc.switch_left) || switch_is_mid(rc_data[TEMP].rc.switch_left))
            RemoteControlSet();
        else if (switch_is_up(rc_data[TEMP].rc.switch_left))
            MouseKeySet();
    }

    cmd_friction_l = GetFrictionLInstance();
    cmd_friction_r = GetFrictionRInstance();
    // 摩擦轮转速达到阈值后，认为已经进入可击发状态
    if (abs(cmd_friction_l->measure.speed_aps) > 10000 &&
        abs(cmd_friction_r->measure.speed_aps) > 10000)
    {
        chassis_cmd_send.friction_flag = 1;
    }
    else
    {
        chassis_cmd_send.friction_flag = 0;
    }
    if (vision_recv_data->tracking == 1)
    {
        chassis_cmd_send.tracking = 1;
    }
    else
    {
        chassis_cmd_send.tracking = 0;
    }
    if (vision_recv_data->fire)
    {
        chassis_cmd_send.fire = 1;
    }
    else
    {
        chassis_cmd_send.fire = 0;
    }
    EmergencyHandler();

    VisionSetFlag(chassis_fetch_data.enemy_color, vision_send_data.mode, chassis_fetch_data.bullet_speed);
    VisionSetAltitude(imu_data.eulr.yaw, rerange_imu_data_range(imu_data.eulr.roll + 180.0f), 0);

    if (rc_data[TEMP].rc.switch_right == 0 || stop_flag)
    {
        // 遥控器异常或软件停机时，对全车下发零力和停射命令
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
    }

#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);

    VisionSend();
}

uint8_t HeatLimit()
{
    // 比赛进行中且剩余热量不足时，禁止继续发射
    if (chassis_fetch_data.game_progress == 4 && chassis_fetch_data.rest_heat + 100 > 200)
    {
        return 0;
    }
    else
    {
        return 1;
    }
}
