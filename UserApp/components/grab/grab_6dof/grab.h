#pragma once

#include "dmmotor.h"

/* 电机台数上限; 实际初始化台数由 Grab_Param_s.motor_num 决定(缺席的台不初始化不握手) */
#define GRAB_MOTOR_NUM 7u

/* 逐轴掉线保护去抖: 未接管的轴需连续就绪该周期数才重新接管(RobotTask 1kHz, 20 -> 20ms).*/
#define GRAB_READY_DEBOUNCE 20u

/* 反馈新鲜度窗口(ms): 最近该时间内 feed_cnt 有变化(收到新反馈帧)才算就绪.
 * 台架上若正常操控时也成对出现 "joint[x] lost" / "joint[x] back", 说明总线抖动大于该窗口, 适当放大 */
#define GRAB_FRESH_MS 10u

/* ===== 重力补偿总配置(参照 gimbal_four_axis 例程 + arm_model 当前装配构型) =====
 * 模型 C 库 = 同目录 arm_gravity_current.h (arm_model 生成品拷贝, τ_hold=−τ_g /
 * J2反装 / J3÷1.5 已封装在 arm_gravity_hold() 内), 前馈经 current_feedforward_ptr
 * 在速度环 PID 之后叠加(dmmotor.c), PID 各环限幅不受影响。
 * 闭式结论: τ_ff = −sign(reduction)·τ_g/ARM_GEAR[i] —— 前馈方向只由 reduction
 * 符号承载, 标定判据见 robot_config.h 关节表头注释(两点定线)。 */
#define GRAB_GRAVITY_COMP_ENABLE 1    /* 编译期总开关: 0=不接入(默认,行为与未加时一致), 1=接入 */
#define GRAB_GRAVITY_COMP_SCALE  1.0f /* 整体补偿程度 0.0~1.0; 台架 0.3 起步, 1.0=模型全补 */

/* ===== 摩擦前馈 (2026-12-04 全扫描+12-05/06 复扫定案, τc 电机域 N·m 暖机实测值:
   J2 0.45 / J3 0.65 / J4 0.07 / J5 0.05; J6 未测先 0; 冷机值约再高 30~50% 勿回用) =====
 * τ_ff = SCALE·τc·tanh(v_ref/V0), v_ref 取速度环 ref 方向 —— 不取测量速度(卡住时读 0 会抖);
 * SCALE 故意 <1 (0.7~0.9): 永远推不到突破, 最后一段由 P/积分温和补, 防过补偿漂移 */
#define GRAB_FRICTION_FF_ENABLE 1     /* 编译期总开关: 0=关闭, 行为同未加 */
#define GRAB_FRICTION_FF_SCALE  0.8f  /* 只发 τc 的 0.7~0.9 倍 */
#define GRAB_FRICTION_FF_V0     0.05f /* tanh 线性区宽 (电机域 rad/s), |v_ref|=V0 时给 0.76τc */
#define GRAB_VEL_FF_MAX         6.0f  /* 速度前馈钳位 rad/s【电机域】: 3rad/s×1.5reduction=4.5 上界, 兼防接管瞬间差分尖峰 */

/**
 * @brief 两态状态机, 表示机械臂执行状态
 *        GRAB_ESTOP  急停, 电机零力矩
 *        GRAB_RUN    正常运转(参考位置=锚定时刻的当前位置, 无回零动作)
 *        写入归属: robot 层写 ESTOP 与恢复(锚定→RUN 直接切), 上电首次锚定由组件在
 *        首次 GrabTask 完成(反馈帧此时才可用)
 */
typedef enum
{
    GRAB_ESTOP = 0,
    GRAB_RUN,
} Grab_Mode_e;

/**
 * @brief 命令层: robot 层接口.
 *        注意: cmd_angle[i] 的单位是【关节域】(第 i 轴的关节角),
 *        在指定电机PID_Ref 前按照 joint[i].reduction 换算为电机输出轴角度.
 */
typedef struct
{
    float cmd_angle[GRAB_MOTOR_NUM]; // 角度外环目标, rad【契约角域, 0xFE标零后=q坐标】; 锚定入口写入当前角
    Grab_Mode_e grab_mode;
} Grab_Ctrl_Cmd_s;

typedef struct
{
    uint8_t motor_num;  // 实际使用的电机台数 (<= GRAB_MOTOR_NUM)
} Grab_Param_s;

/**
 * @brief 单关节机械参数包 (逐轴, config 侧).
 *        一个关节 = 一台驱动电机 + 机械参数; 行程限位/契约角零点/重力补偿系数都住这里.
 */
typedef struct
{
    Motor_Init_Config_s motor_config; // 该关节驱动电机的框架初始化块
    float reduction;                  // θ电机/θ关节 换算比, 符号含方向; 直连=1.0, 带轮填实测比
    float q_min;                      // 行程软限位 rad【契约角域, 0xFE标零后=报告q坐标】[q_min,q_max] 双侧钳位
    float q_max;                      // q_max<=q_min 视为未标零, 不限幅
    /* --- 重力补偿(GRAB_GRAVITY_COMP_ENABLE 门控, 每关节) --- */
    float grav_q_offset;  // 关节域→模型域零位偏移 rad: q_model = q + 本值; 模型库已按新零点系重建(2026-12-01), 恒 0
    float grav_ff_scale;  // 单关节前馈比例(默认1.0, 0=该关节不补; J1建议0, 底盘水平时其τ_g≈0)
    /* --- 摩擦前馈(GRAB_FRICTION_FF_ENABLE 门控, 每关节) --- */
    float fric_tc;        // 电机域库仑摩擦 τc N·m (暖机巡航拟合; 未实测填 0=不补)
} Grab_Joint_Init_s;

typedef struct
{
    Grab_Joint_Init_s joint[GRAB_MOTOR_NUM];
    Grab_Param_s grab_param;
} Grab_Init_Config_s;

/**
 * @brief 单关节 (instance 侧) = 驱动电机 + 机械参数 + 运行时状态.
 */
typedef struct
{
    float reduction;
    float q_min;    // 行程软限位 rad【契约角域】, robot 层 CmdMap 钳位读这里
    float q_max;    // q_max<=q_min=未标零不限幅
    /* --- 重力补偿(GRAB_GRAVITY_COMP_ENABLE 门控) --- */
    float grav_q_offset;  // 关节域→模型域零位偏移 rad (init 拷贝)
    float grav_ff_scale;  // 单关节前馈比例 (init 拷贝)
    float grav_sign;      // 前馈符号 σ=±1, GrabInit 推导: sign(reduction)·ARM_DIR[i], 勿手填
    float grav_ff;        // 本周期总前馈 N·m【电机域】(重力+摩擦并入), 挂 motor->current_feedforward_ptr
    float fric_tc;        // 电机域库仑摩擦 τc N·m (init 拷贝)
    float fric_ff;        // 本周期摩擦前馈单项 N·m【电机域】(并入 grav_ff 前留底, 调参可视)
    float vel_ff;         // 本周期速度前馈 rad/s【电机域】= reduction×d(cmd_angle)/dt, 挂 speed_feedforward_ptr
    /* 驱动电机实例 */
    DMMotorInstance *motor;
    /* 运行状态 */
    float q;        // 实际关节角 rad【关节域】

} Grab_Joint_s;

typedef struct
{
    Grab_Ctrl_Cmd_s grab_ctrl_cmd;
    Grab_Joint_s joint[GRAB_MOTOR_NUM];
    Grab_Param_s grab_param;
} GrabInstance;

/**
 * @brief 机械臂组件初始化: 注册 DM 电机, 初始化命令层(上电默认 GRAB_RUN, 首次 GrabTask 完成使能握手与锚定).
 *        只支持角度外环(速度环仅作级联内环), 传入其他 outer_loop_type 行为未定义
 *        在 RobotInit 中调用 (内部 DMMotorInit, 发送线程由 os_task.c 的 DMMotorTaskInit 创建)
 */
GrabInstance *GrabInit(Grab_Init_Config_s *config);

/**
 * @brief 机械臂任务: 两态状态机执行 + 电机下发.
 *        首次调用完成全部电机使能握手并锚定当前位置(非 ESTOP 时); 之后每周期刷新关节反馈 q, 再按 grab_mode 分支.
 *        RUN 分支逐轴门控: 就绪(最近 GRAB_FRESH_MS 内有新反馈帧 且 state==1)并已接管的轴闭环跟随 cmd_angle;
 *        掉线的轴零力矩且清积分, 不影响其它轴; 轴回线并连续就绪 GRAB_READY_DEBOUNCE 个周期后,
 *        以当前位置为目标重新接管(掉线期间对该轴推的目标被丢弃, 不会冲向旧目标).
 *        在 RobotTask 中以固定频率调用.
 */
void GrabTask();

/**
 * @brief 锚定入口(上电首次运行 / 急停恢复共用): 以当前位置为参考, 无回零动作
 *        逐轴执行: enable(翻回 MOTOR_ENALBED, 防 ESTOP 单向门) + cmd_angle := 当前关节角(MotorToJoint 换算)
 *        (初始误差 0 -> 进闭环瞬间无力矩跳变) + 清积分.
 *        未就绪(掉线/未使能)的轴跳过并保持零力矩, 回线后由 GrabTask 原地接管.
 *        调用后紧挨着写 grab_mode = GRAB_RUN(调用端显式调用, 顺序不可反).
 */
void GrabAnchorEntry();
