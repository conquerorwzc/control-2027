/**
******************************************************************************
* @file    robot_config.h
* @brief   robot配置模块实现文件，用于集中管理机器人配置与参数
******************************************************************************
*/
#pragma once

#include "robot.h"
#include "can_comm.h"
#include "sentry_board_protocol.h"

// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_CONFIG_PARAM_WARNING
#define ROBOT_CONFIG_PARAM_WARNING
#pragma message \
    "check if you have configured the parameters in robot_config.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define CHASSIS_BOARD  // 单板控制整车
// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) || \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据


// 遥控原始通道 [-660, 660] 直接映射为 SI 目标速度，与轮径/减速比无关。
#define REMOTE_CHANNEL_MAX 660.0f
#define REMOTE_DIAL_DEADBAND 20.0f
#define REMOTE_STICK_DEADBAND 250.0f  // 摇杆死区：中位 ±250 内输出 0，超出部分线性拉伸回满量程
#define REMOTE_SPEEDMAX 2.0f  //m/s vx/vy 各轴满量程；未对合速度限幅
#define REMOTE_ROTATEMAX 5.0f


//can通信任务初始化时间 单位ms
#define CAN_COMM_TASK_INIT_TIME 100
//双板can通信设备
#define BOARD_CAN hcan2
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 4098  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define PITCH_HORIZON_ECD 3494      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 30.0f   // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE -30.0f  // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE 285.4f // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI)  // pitch水平时电机的角度,0-360
#define GYRO2GIMBAL_DIR_YAW 1    // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1  // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1   // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 四电机共用速度环；2026-10-13 带载日志设计，平动响应优先，待实机验证。
#define WHEEL_MOTOR_CONFIG(handle, id) \
((Motor_Init_Config_s) { \
    .can_init_config = { \
        .can_handle = handle, \
        .tx_id = id, \
    }, \
    .controller_param_init_config = { \
        .speed_PID = { \
            .Kp = 2.2f, \
            .Ki = 4.0f, \
            .Kd = 0.0f, \
            .IntegralLimit = 5000.0f, \
            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
            .MaxOut = 16000, \
        }, \
        .current_PID = { \
            .Kp = 0, \
            .Ki = 0, \
            .Kd = 0, \
            .IntegralLimit = 3000, \
            .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement, \
            .MaxOut = 15000, \
        }, \
    }, \
    .controller_setting_init_config = { \
        .angle_feedback_source = MOTOR_FEED, \
        .speed_feedback_source = MOTOR_FEED, \
        .outer_loop_type = SPEED_LOOP, \
        .close_loop_type = SPEED_LOOP, \
        .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,\
        .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,\
    }, \
    .motor_type = M3508, \
})

static Chassis_Init_Config_s chassis_init_config = {
    .observer_init_config = {
        .filter = {
            .initial_variance = {0.25f, 0.25f, 0.25f},
            .process_noise = {0.025f, 0.035f, 1.5f},  // Q=q*dt；xy 采用稳健过程一致性，wz 保留起停变化
            .wheel_variance = {0.0007f, 0.0005f, 0.015f},
            .gyro_variance = 0.0002f,
            .accel_variance = {0.04f, 0.0002f}, // 新版匹配低通后的静止随机噪声，不含真实周期运动
            .max_dt = 0.05f,
        },
        .wheel_base = 0.41f, // m
        .track_width = 0.41f, // m
        .wheel_radius = 0.076475f, // m
        .reduction = 19.2f, // 电机转速 / 轮转速
        .imu_offset = {0.0f, -0.1335f}, // 中心 -> IMU：位于 -y（右侧）约 133.5 mm，单位 m
        .sensor_timeout = 0.02f,
    },
    .imu_init_config = {
        .flag = 1,
        .scale = {1.0f, 1.0f, 1.0f},
        .offset_flag = 1, // 0 = 上电静止标定；1 = 使用下面保存的零偏。
        .gyro_calibration_ms = 60000U, // 累计有效采样 60 秒，温度越界暂停；仅 offset_flag = 0 时生效。
        .GyroOffset = {0.00498962728,0.00302972482,-0.000230178062},
        .Yaw = 180.0f, .Pitch = 180.0f, .Roll = 0.0f, // 原始 +X 朝后、+Y 朝左、+Z 朝下，校正为底盘系
        .CenterOffset = {0.0f, 0.0f, 0.0f}, // 杆臂由速度观测器适配层补偿，避免重复
    },
    .chassis_param =
        {
            //3508功率模型参数
      .power_param.k0=0.7441993412640775f,
      .power_param.k1=0.0090164284468539646f,
      .power_param.k2=0.0001988857226262331f,
      .power_param.k3=0.024694430204543864f,
      .power_param.k4=0.20160143850678086f,
      .power_param.k5=3.715221772539512e-05f,
        },
    .wheel_motor_config[0] = WHEEL_MOTOR_CONFIG(&hcan2,4),
    .wheel_motor_config[1] = WHEEL_MOTOR_CONFIG(&hcan2,2),
    .wheel_motor_config[2] = WHEEL_MOTOR_CONFIG(&hcan2,3),
    .wheel_motor_config[3] = WHEEL_MOTOR_CONFIG(&hcan2,1),
    .follow_pid = {
        .Kp = 0.09f, .Ki = 0.00338f, .Kd = 0.0f, // 低速起调：角度误差 deg，输出 rad/s；方向待实车核验
        .DeadBand = 2.0f, // deg
        .MaxOut = 4.0f,   // 跟随角速度贡献上限 rad/s，不含速度外环修正
        .IntegralLimit = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    },
    .vx_hold_pid = {
        .Kp = 0.4f, .Ki = 0.0f, .Kd = 0.0f, // 联合数据复核后增强 P，纯前后跟随候选，待复测
        .DeadBand = 0.01f,       // m/s
        .MaxOut = 0.5f,         // 速度修正上限 m/s，不是整车速度上限
        .IntegralLimit = 0.2f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    },
    .vy_hold_pid = {
        .Kp = 0.4f, .Ki = 0.0f, .Kd = 0.0f, // 按用户要求沿用 vx 参数，不单独整定
        .DeadBand = 0.01f,
        .MaxOut = 0.5f,
        .IntegralLimit = 0.2f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    },
    .wz_hold_pid = {
        // yaw3.csv 保留 P=0.9；用户实测 1.0 会使拨轮旋转急停过猛，不再提高公共 wz 增益。
        .Kp = 0.8f, .Ki = 0.0f, .Kd = 0.0f, // 起步电流/功率饱和不能靠加 P 消除
        .DeadBand = 0.03f,       // rad/s；降低静止 gyro 噪声引起的速度修正
        .MaxOut = 1.5f,         // 角速度修正上限 rad/s，给增强后的 P 留出余量
        .IntegralLimit = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    },
    .yaw_hold_pid = {
        .Kp = 0.12f, .Ki = 0.0f, .Kd = 0.0f, // yaw3.csv 复核保留；避免继续放大受限工况的角速度请求
        .DeadBand = 0.3f,        // deg
        .MaxOut = 1.2f,          // 航向环角速度贡献上限 rad/s；10 deg 达到上限
        .IntegralLimit = 0.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    },

};

static SuperCap_Init_Config_s super_cap_config = {
  .can_config = {
    .can_handle = &hcan1,
    .tx_id = 0x210,  // 超级电容默认接收id
    .rx_id = 0x211,  // 超级电容默认发送id,注意tx和rx在其他人看来是反的
}};

#ifndef USE_LOCAL_RC
#ifndef CONTROL_2026_ROBOT_CONFIG_H
#define CONTROL_2026_ROBOT_CONFIG_H
#if DEVICE_ROLE_TX
// 发送板配置
#define BOARD_TX_ID 0x218
#define BOARD_RX_ID 0x219
#else
// 接收板配置
#define BOARD_TX_ID 0x211
#define BOARD_RX_ID 0x210
#endif

static CANComm_Init_Config_s comm_config = {
  // 长度必须与对端(gimbal)的 send/recv_data_len 一一对应, 用 sizeof 直接绑定结构体
#ifdef USE_DUAL_RC
  .recv_data_len = sizeof(SentryGimbalToChassis_s), // 与 sentry_gimbal 的 40 字节报文一致
#else
  .recv_data_len = (uint8_t)sizeof(Send_Data_Up),
#endif
  .send_data_len = sizeof(ChassisToGimbal_s), // 与 sentry_gimbal 的 24 字节接收格式一致
  .daemon_count = 10,      // 100ms 收不到云台板数据即判离线, EmergencyHandler 会急停
  .can_config = {
    .can_handle = &hcan1,  // 双板通信走 CAN2
    .tx_id = BOARD_TX_ID,        // 发送ID，根据实际需求调整
    .rx_id = BOARD_RX_ID,        // 接收ID，根据实际需求调整
    .id = NULL                   // 将在CANCommInit中设置
  }
};

// CAN实例配置（用于数据存储）
static CANInstance board_can_comm_data = {
  .can_handle = &BOARD_CAN,
  .tx_id = BOARD_TX_ID,          // 与comm_config中的ID保持一致
  .rx_id = BOARD_RX_ID,
  .txconf = {
    .StdId = BOARD_TX_ID,      // 发送ID
    .IDE = CAN_ID_STD,   // 标准帧
    .RTR = CAN_RTR_DATA, // 数据帧
    .DLC = 0x08,         // 数据长度8字节
  }
};
#endif  // CONTROL_2026_ROBOT_CONFIG_H
#endif  // USE_LOCAL_RC
