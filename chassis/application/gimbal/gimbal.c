#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"


float debug_yaw_ref=0.0f;
float debug_yaw_now=0.0f;

static float yaw_speed_ff = 0.0f;// yaw速度前馈(deg/s,视觉下发)
static float yaw_output_ff = 0.0f;   // yaw输出前馈(加速度前馈换算电流)
static float yaw_speed_ff_gain = 1.0f;// yaw速度前馈增益
static float yaw_acc_ff_gain = 0.0f; // yaw加速度前馈增益
static float yaw_gyro_deg;

static DJIMotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;

static Yaw_Ctrl_Cmd_s yaw_cmd_recv;
static Yaw_Upload_Data_s yaw_feedback_send;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
float yaw_rpm; // 云台yaw电机转速,单位rpm

static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 5,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 6, // 8
                .Ki = 0,
                .Kd = 0.0,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .IntegralLimit = 100,

                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 60, 
                .Ki = 20, 
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .IntegralLimit = 3000,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &yaw_cmd_recv.yaw_angle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &yaw_gyro_deg,
            .speed_feedforward_ptr = &yaw_speed_ff,
            .current_feedforward_ptr = &yaw_output_ff,

        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
            
        },
        .motor_type = GM6020
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动

    yaw_motor = DJIMotorInit(&yaw_config);

    CANComm_Init_Config_s yaw_comm_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x351,
            .rx_id = 0x350,
        },
        .send_data_len = sizeof(Yaw_Upload_Data_s),
        .recv_data_len = sizeof(Yaw_Ctrl_Cmd_s),
        .daemon_count = 10,
    };

    yaw_can_comm = CANCommInit(&yaw_comm_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    

    if (!CANCommIsOnline(yaw_can_comm))
    {
        DJIMotorStop(yaw_motor);

        yaw_feedback_send.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
        yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
        yaw_feedback_send.yaw_speed = yaw_motor->measure.speed_aps;
        yaw_feedback_send.online = 0;

        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
    }
   

    yaw_cmd_recv = *(Yaw_Ctrl_Cmd_s *)CANCommGet(yaw_can_comm);
    yaw_gyro_deg = yaw_cmd_recv.yaw_gyro * RAD_2_DEGREE;

    if ( !yaw_cmd_recv.enable || yaw_cmd_recv.mode == GIMBAL_ZERO_FORCE )
    {
        DJIMotorStop(yaw_motor);
    }
    else
    {
        yaw_speed_ff = yaw_speed_ff_gain * yaw_cmd_recv.yaw_vel;
        yaw_output_ff = yaw_acc_ff_gain * yaw_cmd_recv.yaw_acc;
        DJIMotorEnable(yaw_motor);

        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);

        DJIMotorSetRef(yaw_motor, yaw_cmd_recv.yaw_ref);
    }

    yaw_feedback_send.yaw_motor_single_round_angle =
        yaw_motor->measure.angle_single_round;
    yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
    yaw_feedback_send.yaw_speed = yaw_motor->measure.speed_aps;
    yaw_feedback_send.online = 1;

    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);


        
    debug_yaw_ref=yaw_cmd_recv.yaw_ref;
    debug_yaw_now=yaw_cmd_recv.yaw_angle;
    
    
}
