//
// heavy_three_friction_launcher —— 发射机构 + 云台台架测试机器人
// 只包含「云台 + 发射机构」，不含底盘、超级电容、裁判系统
//

#pragma once

#include "gimbal.h"
#include "shoot.h"
#include "referee.h"

#if defined(USE_DUAL_RC)
#include "remote_control.h"
#endif

typedef enum {
  ROBOT_POWER_OFF = 0,
  ROBOT_POWER_ON,
} Robot_Mode_e;

/* 拨盘动作(只用于调试观察, 实际控制状态机在 robot.c 里) */
typedef enum {
  BENCH_LOADER_IDLE = 0,   // 没在动作: 停在原地
  BENCH_LOADER_SINGLE,     // 单发档走一发
  BENCH_LOADER_BURST,      // 连发档按节拍走
  BENCH_LOADER_REVERSE,    // 左摇杆上推: 退一发
  BENCH_LOADER_TRIM,       // 停火档左摇杆左右微调
} Bench_Loader_Mode_e;

/* 调试快照: 每帧刷新, 在 Ozone / watch 里加 bench_dbg 就能看到台架全部关键量 */
typedef struct {
  /* 遥控 */
  uint8_t rc_online;      // 遥控是否在线(守护进程判定)
  uint8_t sw_left;        // 左拨杆原始值: 1=上, 3=中, 2=下
  uint8_t sw_right;       // 右拨杆原始值: 1=上(云台关闭), 3=中(校准), 2=下(正常)
  int16_t rocker_l1;      // 左摇杆竖直(向下为负), 发弹触发用
  int16_t rocker_l_;      // 左摇杆水平, 拨盘角度微调用
  int16_t rocker_r_;      // 右摇杆水平, yaw 用
  int16_t rocker_r1;      // 右摇杆竖直, pitch 用
  int16_t dial;           // 拨轮, 摩擦轮微调用
  /* 逻辑状态 */
  uint8_t stick_armed;    // 单发回中锁
  uint8_t loader_mode;    // 当帧拨盘动作(Bench_Loader_Mode_e)
  uint8_t loader_busy;    // 上一发是否还没走完(到位门限)
  /* 云台 */
  float yaw_angle;
  float yaw_speed;        // 度/秒
  float pitch_angle;
  float pitch_speed;      // 度/秒
  float yaw_torque;       // yaw 输出力矩(N·m), 由反馈电流换算, 符号跟随电流方向
  float pitch_torque;     // pitch 输出力矩(N·m), 同上(含重力补偿前馈的贡献)
  float pitch_out;        // pitch 速度环最终输出(含前馈), 电压域 ±25000
  float pitch_ff;         // 当前帧 pitch 重力补偿前馈值
  float yaw_zero;         // 校准得到的 yaw 零位(IMU 绝对角)
  float pitch_zero;       // 校准得到的 pitch 零位
  float yaw_rel;          // 相对零位的 yaw 目标, 摇杆累加值
  float pitch_rel;        // 相对零位的 pitch 目标
  /* 拨盘: 达妙 DM-J4310, 角度 rad / 转速 rad/s / 力矩 N·m */
  float loader_angle;     // 电机累计角度(rad)
  float loader_target;    // 角度环目标(rad)
  float loader_err;       // 目标 - 实际(rad), 到位判定就是看它
  float loader_speed;     // 电机转速(rad/s)
  float loader_torque;    // 反馈力矩(N·m)
  float loader_out;       // 本帧下发的力矩(N·m)
  uint8_t loader_state;   // 达妙状态字: 1=使能, >=8 才是报错(过压/过温/通讯丢失...)
  uint8_t loader_t_mos;   // MOS 温度(°C)
  uint8_t loader_t_rotor; // 转子温度(°C)
  float loader_trim_norm;    // 左摇杆水平归一化值(-1~1), 非 0 才在微调
  float loader_trim_target;  // 微调目标(电机角, rad)
  uint8_t loader_trim_active;  // 1 = 本帧由微调接管拨盘角度目标
  /* 裁判系统 0x0207 测速 */
  uint8_t referee_online;   // 1 = 已收到裁判数据(用 robot_id 非 0 判断)
  float bullet_speed;       // 最近一帧弹速(m/s), 没发弹时是 0(裁判只在发弹后刷新)
  float bullet_speed_hold;  // 最近一次有效弹速(m/s), 给观察和弹速闭环用
  /* 摩擦轮 ×3 —— 指令侧 */
  float fric_ref[3];      // 下发给该轮的速度环目标(已乘系数), 单位 °/s
  float fric_out[3];      // 速度环最终输出, 电调电流原始值(±16384 对应 ±20A)
  uint8_t fric_stop[3];   // 1 = 该轮正处于 MOTOR_STOP(输出被清零)
  /* 摩擦轮 ×3 —— 反馈侧 */
  float fric_speed[3];    // 度/秒, 收到 0x201/0x202/0x203 才有数
  int16_t fric_current[3];
  uint8_t fric_temp[3];
  /* 摩擦轮 ×3 —— 换算量 */
  float fric_v[3];        // 轮面线速度(米/秒) = |speed_aps| * deg2rad * R / 传动比
  float fric_v_ref[3];    // 目标线速度(米/秒), 同式作用于 fric_ref
  float fric_track[3];    // 实际/目标 转速比(1.0 表示无静差, 停火时置 0)
} BenchDebug_s;

extern volatile BenchDebug_s bench_dbg;

typedef struct {
  Robot_Mode_e robot_mode;  // 机器人整体工作状态

#if defined(USE_DUAL_RC)
  RC_ctrl_t *rc_data;  // 旧版 DJI 遥控(DBUS)数据指针, 是长度为 2 的数组, 用 rc_data[TEMP]
#else
  void *rc_data;  // 未定义宏时的缺省回退
#endif

  // 台架不接底盘/超电, 但接了裁判系统: 只取 0x0207 弹速(和 robot_id 判在线)
  referee_info_t *referee_data;

  GimbalInstance *gimbal;
  ShootInstance *shoot;
} RobotInstance;

/**
 * @brief 机器人初始化，会在 StartROBOTTASK 中调用
 */
void RobotInit();

/**
 * @brief 机器人任务，200Hz 运行
 */
void RobotTask();

RobotInstance *getRobot();
