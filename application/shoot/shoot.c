#include "shoot.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "servo_motor.h"
#include "cmsis_os.h"
#include "vofa.h"

/* 发射机构模块：
 * - DJI 电机驱动左右摩擦轮
 * - 达妙电机驱动拨弹机构
 * - 根据上层指令执行启停、单发和热量保护
 */

static DJIMotorInstance *friction_l; // 左摩擦轮
static DJIMotorInstance *friction_r; // 右摩擦轮
static DJIMotorInstance *loader;     // 预留的 DJI 拨弹电机
DMMotorInstance *dmmotor_loader;     // 当前实际使用的达妙拨弹电机

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 发射控制命令
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 发射反馈数据

/* 预留的拨弹前馈量和延时量。 */
static float loader_current_forward = 0;
static float hibernate_time = 0, dead_time = 0;
static float load_angle_set = 0;

float L_speed = 0, R_speed = 0;
int count1 = 0;

/**
 * @brief 初始化发射机构
 */
void ShootInit()
{
    /* 初始化左右摩擦轮，均采用 DJI 电机速度环控制。 */
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan3,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20,
                .Ki = 0,
                .Kd = 0.04,
                .Derivative_LPF_RC = 0.02,
                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_DerivativeFilter,
                .IntegralLimit = 100,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7,
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },

        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,

        },
        .motor_type = M3508,
    };

    friction_config.can_init_config.tx_id = 1;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 8;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    /* 当前拨弹机构使用达妙电机。 */
    Motor_Init_Config_s dm4310_loader = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 5,
            .rx_id = 15
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 1.0,
                .Ki = 0.1,
                .Kd = 0.004,
                .CoefA = 0.5,
                .CoefB = 0.6,
                .DeadBand = 0.00001,
                .Output_LPF_RC = 0.01,
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate |
                           PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 2,
                .MaxOut = 45,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL
        },
        .motor_type = set_zero
    };
    dmmotor_loader = DMMotorInit(&dm4310_loader);

    DMMotorSetRef(dmmotor_loader, 0.0f);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 拨弹节拍和卡弹回退逻辑使用的中间变量。 */
int count = 0;
double angle = 0.0f;
int turn_tranlastion_count = 0;
uint8_t turn_tranlastion_flag = 0; // 0 表示当前不允许回退，1 表示允许回退

/**
 * @brief 发射机构主任务
 */
void ShootTask()
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* 发射关闭时，直接停掉摩擦轮和拨弹电机。 */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DMMotorStop(dmmotor_loader);
    }
    else
    {
        DMMotorEnable(dmmotor_loader);
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);

        /* 单发触发时，要求摩擦轮已达到设定转速且热量允许。 */
        if (shoot_cmd_recv.load_mode == LOAD_1_BULLET &&
            (abs(friction_l->measure.speed_aps) > 10000) &&
            (abs(friction_r->measure.speed_aps) > 10000) &&
            HeatLimit())
        {
            /* 拨弹扭矩过大时尝试做一次反向退弹保护。 */
            if (dmmotor_loader->measure.torque > 8 && turn_tranlastion_flag)
            {
                angle -= 2.0944f;
                if (angle > 12.6) {
                    angle -= 25.1328f;
                } else if (angle < -12.6) {
                    angle += 25.1328f;
                }
                turn_tranlastion_count++;
                turn_tranlastion_flag = 0;
            }

            /* 按固定节拍推进一发对应的拨盘角度。 */
            if (count > 250)
            {
                angle += 2.0944f;
                if (angle > 12.6) {
                    angle -= 25.1328f;
                } else if (angle < -12.6) {
                    angle += 25.1328f;
                }
                turn_tranlastion_flag = 1;
                count = 0;
            }
            DMMotorSetRef(dmmotor_loader, angle);
            count++;
        }
        else if (shoot_cmd_recv.load_mode == LOAD_STOP)
        {
            count++;
        }
        else if (shoot_cmd_recv.load_mode == LOAD_REVERSE)
        {
            DMMotorSetRef(dmmotor_loader, 0.0f);
        }

        if (shoot_cmd_recv.friction_mode == FRICTION_ON)
        {
            DMMotorEnable(dmmotor_loader);

            /* 根据设定弹速选择摩擦轮目标转速。 */
            switch (shoot_cmd_recv.bullet_speed)
            {
            case SMALL_AMU_15:
                DJIMotorSetRef(friction_l, 26800);
                DJIMotorSetRef(friction_r, 26800);
                break;
            case SMALL_AMU_18:
                DJIMotorSetRef(friction_l, 30000);
                DJIMotorSetRef(friction_r, 30000);
                break;
            case SMALL_AMU_30:
                DJIMotorSetRef(friction_l, 46500);
                DJIMotorSetRef(friction_r, 46500);
                break;
            default:
                DJIMotorSetRef(friction_l, 50000);
                DJIMotorSetRef(friction_r, 50000);
                break;
            }

            /* 当前调试阶段统一覆盖为固定摩擦轮转速。 */
            DJIMotorSetRef(friction_l, 26700);
            DJIMotorSetRef(friction_r, 26700);
        }
        else
        {
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            DMMotorStop(dmmotor_loader);
        }

        /* 当前未定义额外反馈字段，仅保留消息发布接口。 */
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
    }
}

/**
 * @brief 获取左摩擦轮实例
 * @return 左摩擦轮电机指针
 */
DJIMotorInstance *GetFrictionLInstance()
{
    return friction_l;
}

/**
 * @brief 获取右摩擦轮实例
 * @return 右摩擦轮电机指针
 */
DJIMotorInstance *GetFrictionRInstance()
{
    return friction_r;
}
