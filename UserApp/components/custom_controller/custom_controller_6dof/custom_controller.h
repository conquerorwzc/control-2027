#pragma once

#include "dmmotor.h"
#include "dji_motor.h"

/* 电机台数上限; 实际初始化台数由 CustomController_Init_Config_s.motor_num 决定 */
#define CC_MOTOR_NUM 6u

/* ===== 重力补偿总配置(拟合法, 模型库 custom_controller_gravity_current.h 后续节点生成) =====
 * 契约同 grab: τ_ff = −sign(reduction)·τ_g/ARM_GEAR, 前馈经 current_feedforward_ptr
 * 在速度环 PID 之后叠加, 不过 PID 限幅. 模型未就绪期间编译期裁剪. */
#define CC_GRAVITY_COMP_ENABLE 0
#define CC_GRAVITY_COMP_SCALE  1.0f

/* C620 命令域: raw ±16384 ↔ ±20A. TODO KT_M3508 上台架按 DJI 曲线核定 */
#define KT_M3508            0.016f  // N·m/A, 无减速箱转子端
#define M3508_CMD_CURRENT_A 20.0f
#define DJI_RAW_PER_NM      (16384.0f / M3508_CMD_CURRENT_A / KT_M3508)

/**
 * @brief 四态状态机
 *        CC_ESTOP   零力矩(上电默认, 拨杆仪式解锁)
 *        CC_TEACH   拖动: τ = grav_ff − teach_damp·ω
 *        CC_RUN     力反馈: τ = grav_ff + spring(q_slave−q, 死区) − k_damp·ω
 *                       链路超时退化纯阻尼(spring 撤销)
 *        CC_FOLLOW  随动: 位置环跟随 q_slave, follow_rate 限速
 */
typedef enum
{
    CC_ESTOP = 0,
    CC_TEACH,
    CC_RUN,
    CC_FOLLOW,
} CustomController_Mode_e;

/**
 * @brief 命令层: robot 层接口. cmd_angle = 从臂关节角 rad【关节域】,
 *        RUN 作弹簧误差源, FOLLOW 作位置目标; 链路陈旧时 robot 层冻结不覆盖.
 */
typedef struct
{
    float cmd_angle[CC_MOTOR_NUM];
    uint8_t gripper_user;  // bit0 上行夹爪指令(预留, 恒 0)
    CustomController_Mode_e mode;
} CustomController_Ctrl_Cmd_s;

/**
 * @brief 单关节参数包(逐轴, config 侧). 一个关节 = 一台驱动电机 + 机械/交互参数.
 *        交互参数全【rad 域】全零起步, 台架整定(往年 deg 域数值不可照抄).
 */
typedef struct
{
    Motor_Init_Config_s motor_config;
    float reduction;      // θ电机/θ关节, 符号含方向, 直连=±1.0; 符号经两点标定
    float q_min;          // 行程软限位 rad【契约角域】; q_max<=q_min 视为未标零不限幅
    float q_max;
    float q_zero;         // 关节零位偏移 rad: q = θ/reduction − 本值(标定后填, AS5600 种子占位)
    /* --- 重力补偿(CC_GRAVITY_COMP_ENABLE 门控) --- */
    float grav_q_offset;  // 关节域→模型域零位偏移 rad
    float grav_ff_scale;  // 单关节前馈比例(0=不补)
    /* --- 力反馈/随动参数 --- */
    float k_spring;       // N·m/rad 弹簧刚度
    float k_damp;         // N·m/(rad/s) RUN 本地阻尼
    float deadband;       // rad 弹簧死区
    float tau_max;        // N·m 力反馈力矩限幅【关节域】, <=0 不限
    float tau_step;       // N·m/周期 斜率限制(1kHz), <=0 不限
    float follow_rate;    // rad/s FOLLOW 最大角速度
    float teach_damp;     // N·m/(rad/s) TEACH 阻尼
} CustomController_Joint_Init_s;

typedef struct
{
    CustomController_Joint_Init_s joint[CC_MOTOR_NUM];
    uint8_t motor_num;
} CustomController_Init_Config_s;

/**
 * @brief 单关节(instance 侧) = 驱动电机 + 参数 + 运行状态.
 */
typedef struct
{
    float reduction, q_min, q_max, q_zero;
    float grav_q_offset, grav_ff_scale;
    float grav_sign;      // σ=sign(reduction)·ARM_DIR[i], init 推导, 勿手填
    float grav_ff;        // 本周期重力前馈 N·m【电机域】, DM 槽位挂 current_feedforward_ptr
    float k_spring, k_damp, deadband, tau_max, tau_step, follow_rate, teach_damp;
    DMMotorInstance *dm_motor;    // 混合驱动判别: 二选一非 NULL
    DJIMotorInstance *dji_motor;
    float q;              // 关节角 rad
    float omega;          // 关节角速度 rad/s
    float tau_motor;      // 本周期实发力矩 N·m【电机域】(遥测用, FOLLOW/ESTOP 为 0)
} CustomController_Joint_s;

typedef struct
{
    CustomController_Ctrl_Cmd_s cmd;
    CustomController_Joint_s joint[CC_MOTOR_NUM];
    uint8_t motor_num;
} CustomControllerInstance;

/**
 * @brief 主臂组件初始化: 按 motor_type 注册 DM/DJI 电机, 命令层上电默认 CC_ESTOP.
 *        在 RobotInit 中调用 (发送线程复用 os_task.c DMMotorTaskInit + MotorControlTask)
 */
CustomControllerInstance *CustomControllerInit(CustomController_Init_Config_s *config);

/**
 * @brief 主臂任务: 首调完成 DM 使能握手, 之后刷新关节反馈并按 mode 四态执行.
 *        在 RobotTask 中以固定频率(1kHz)调用.
 */
void CustomControllerTask(void);

/**
 * @brief 解锁入口(急停恢复共用): 清 PID/反馈律状态 + 使能 + cmd_angle 锚定当前位置.
 *        调用端显式调用, 调用后紧挨写 mode (顺序不可反).
 */
void CustomControllerEngageEntry(void);
