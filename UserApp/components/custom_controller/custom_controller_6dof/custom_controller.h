#pragma once

#include "dmmotor.h"
#include "dji_motor.h"

/* 电机台数上限; 实际初始化台数由 CustomController_Init_Config_s.motor_num 决定 */
#define CC_MOTOR_NUM 6u

/* ===== 重力补偿总配置(拟合法, ctrl_model/gen_c.py 生成 custom_controller_gravity_current.h) =====
 * 契约: ctrl_gravity_hold() 内部已做 −τg×CTRL_DIR÷CTRL_GEAR —— 输出电机端力矩(机械方向约定);
 * 固件只补编码器方向符号: grav_ff = sign(reduction) × hold[i] (σ 来源=reduction 符号, 两点标定).
 * ⚠ 勿再乘 ARM_DIR/CTRL_DIR 或除 GEAR —— 模型头内部已含, 二次换算=方向翻倍(反号即助推重力).
 * 前馈经 current_feedforward_ptr 在速度环 PID 之后叠加, 不过 PID 限幅(DM/DJI 驱动层同构):
 * DM 槽位直挂 N·m 的 grav_ff; DJI 槽位 final_output 是 raw 域, 改挂 raw 域镜像 grav_ff_raw. */
#define CC_GRAVITY_COMP_ENABLE 1
#define CC_GRAVITY_COMP_SCALE  1.0f

/* C620 命令域: raw ±16384 ↔ ±20A. TODO KT_M3508 上台架按 DJI 曲线核定 */
#define KT_M3508            0.016f  // N·m/A, 无减速箱转子端
#define M3508_CMD_CURRENT_A 20.0f
#define DJI_RAW_PER_NM      (16384.0f / M3508_CMD_CURRENT_A / KT_M3508)

/* ===== 台架测试门控(CC_TEST_BENCH): 测试专用行为总开关, 与正式流程解耦 =====
 * robot.cmake 定义 =1 启用; 删除该定义(此处默认 0)即整体回到原行为.
 * 启用后差异:
 *   1. 上电首次解锁跳过 CC_INIT 清单 —— 不自动标零/不跑初始位姿(robot.c ModeHandler 旁路);
 *   2. ESTOP 下 Ozone 写 CC_TestTrig=1 触发堵转标零单轴测试(再写 1 = 中止), 运行期间 robot 层闭锁解锁;
 *   3. 切入 CC_RUN 锚定当前位姿(cmd_angle/follow_ref = q, 防无 INIT 起步的恢复跳变).
 * 正式标定/初始化代码原样保留, 仅入口被旁路; 测试态与 INIT 清单除 homed 粘滞位外无共享状态. */
#ifndef CC_TEST_BENCH
#define CC_TEST_BENCH 0
#endif

#if CC_TEST_BENCH
/**
 * @brief 台架测试: 堵转标零测试运行中(1=运行中). robot 层据此闭锁解锁(强制 ESTOP).
 */
uint8_t CustomControllerTestHomingBusy(void);
#endif

/* ===== 堵转标零共享参数(CC_INIT 步0 内部执行器): 1kHz 节拍, 电流/速度为 DJI 反馈原始单位 =====
 * 流程: 斜坡顶挡块A→堵转→反向顶挡块B→退回行程中点→零点=中点, 限位=±(行程/2−边距).
*/
#define CC_HOME_MAXOUT        6000.0f /* 标定期 speed_PID.MaxOut 钳位 */
#define CC_HOME_ILIMIT        3000.0f /* 标定期 speed_PID.IntegralLimit 钳位 */
#define CC_HOME_SLIP          30.0f   /* 斜坡目标超前实际位置上限 deg(堵转时 PID 误差有界) */
#define CC_HOME_STALL_CURRENT 2000.0f /* 堵转判据: |real_current| > 此值 */
#define CC_HOME_STALL_SPEED   20.0f   /* 堵转判据: |speed_aps| < 此值 */
#define CC_HOME_STALL_TICKS   300u    /* 判据连续满足拍数 */
#define CC_HOME_GRACE_TICKS   500u    /* 启动宽限 */
#define CC_HOME_TIMEOUT_TICKS 5000u   /* 单边超时(5s)→ERROR */
#define CC_HOME_POS_TOL       5.0f    /* 退回中点到位判据 deg */
#define CC_HOME_BACK_TICKS    2000u   /* 退回中点超时(2s), 超时也算 DONE(已在重点附近) */
#define CC_HOME_SAFE_RATIO    0.95f   /* 行程安全系数: 每侧收 (1−ratio)/2 */

/* ===== 初始化态(CC_INIT) 共享参数: 上电首个工作态, 清单=标零→初始位姿 ===== */
#define CC_INIT_POSE_TOL           0.02f  /* 初始位姿到位判据 rad(全轴同时满足) */
#define CC_INIT_POSE_TIMEOUT_TICKS 10000u  /* POSE 步超时(10s)→ERROR */

/**
 * @brief 六态状态机
 *        CC_ESTOP   零力矩(上电默认, 拨杆仪式解锁)
 *        CC_INIT    上电初始化: 标零→初始位姿, 完成置 Status=DONE, 失败回写 CC_ESTOP
 *        CC_TEACH   拖动: τ = grav_ff − teach_damp·ω
 *        CC_RUN     力反馈: τ = grav_ff + spring(q_slave−q, 死区) − k_damp·ω
 *                       链路超时退化纯阻尼(spring 撤销)
 *        CC_FOLLOW  随动: 位置环跟随 q_slave(链路), follow_rate 限速
 *        CC_RCPOS   遥控位控: 执行同 FOLLOW, cmd_angle 改由 robot 层摇杆增量驱动
 *        契约: mode 由 robot 层写目标态; 组件仅致命错(使能握手/初始化失败)回写 CC_ESTOP.
 */
typedef enum
{
    CC_ESTOP = 0,
    CC_INIT,
    CC_TEACH,
    CC_RUN,
    CC_FOLLOW,
    CC_RCPOS,
} CustomController_Mode_e;

/**
 * @brief 堵转标零内部状态(INIT 步0 执行器, 对外不可见; 调试看结构体)
 */
typedef enum
{
    CC_HOME_S_IDLE = 0,  // 未标定(手动终止)
    CC_HOME_S_PUSH,      // 斜坡推向当前方向挡块
    CC_HOME_S_BACK,      // 双挡块已得, 退回行程中点
    CC_HOME_S_DONE,      // 零点/限位已写, homed=1
    CC_HOME_S_ERROR,     // 超时/掉线/配置无效: 零点不更新, 轴已停
} CC_Homing_State_e;

/**
 * @brief 初始化状态(CustomControllerInitStatus 返回值, robot 层监视用)
 *        IDLE→(进入 CC_INIT 自动武装)→HOMING→POSE→DONE; 任一步失败→ERROR
 */
typedef enum
{
    CC_INIT_S_IDLE = 0,  // 本轮上电未跑过/被中止
    CC_INIT_S_HOMING,    // 步0: 堵转标零(无轴需标零时跳过)
    CC_INIT_S_POSE,      // 步1: 全轴逼近 init_q 初始位姿
    CC_INIT_S_DONE,      // 清单完成, 停在初始位姿(粘滞, 直到下次进入 CC_INIT 重武装)
    CC_INIT_S_ERROR,     // 失败(粘滞; 重走解锁仪式即重试)
} CC_Init_Status_e;

/**
 * @brief 堵转标零逐轴参数: 其余参数共享 CC_HOME_* 宏
 */
typedef struct
{
    float dir;    // A向电机域推进方向(±1, 指向挡块)
    float speed;  // 电机域斜坡速度 deg/tick(1kHz), <=0 = 该轴不标零
} CC_Homing_Init_s;

/**
 * @brief 堵转标零运行态(instance 侧): 参数 + 状态机工作区
 */
typedef struct
{
    CC_Homing_Init_s cfg;     // 参数(Init 整体拷贝)
    CC_Homing_State_e state;  // 状态机当前态
    uint8_t homed;            // 本次会话标零成功(M3508 total_angle 掉电清零, 每次上电重标)
    uint8_t leg;              // 当前腿: 0=A 1=B
    float target;             // 斜坡目标 deg【电机域】
    float theta_stop[2];      // 两挡块位置 deg【电机域】
    uint16_t phase_cnt;       // 当前阶段计时拍
    uint16_t stall_cnt;       // 堵转判据连续满足拍
    float maxout_bak, ilimit_bak;  // 标定前 speed_PID 钳位副本(所有退出路径恢复)
} CC_Homing_s;

/**
 * @brief 命令层: robot 层接口. cmd_angle = 目标关节角 rad【关节域】,
 *        RUN 作弹簧误差源, FOLLOW/RCPOS 作位置目标;
 *        链路源(RUN/FOLLOW)陈旧时 robot 层冻结不覆盖.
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
    float reduction;      // 外部传动比 θ输出轴/θ关节, 符号含方向, 直连=±1.0; 符号经两点标定.
                          // ⚠ DM 反馈/MIT 指令均在输出轴域(内减速机已含在电机内), 勿把铭牌减速比填进来
                          //   (先例: grab ARM_GEAR 只放外部同步带 1.5, 台架验证过)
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
    float init_q;         // 初始位姿 rad【契约角域】(CC_INIT POSE 步目标, 到位后交棒工作态)
    /* --- 堵转标零(CC_INIT 步0): homing.cfg.speed<=0 = 该轴不标零; 阈值/超时共享 CC_HOME_* --- */
    CC_Homing_Init_s homing;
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
    float grav_sign;      // σ=sign(reduction) 编码器方向, init 推导勿手填(hold() 已含 CTRL_DIR/GEAR)
    float grav_ff;        // 本周期重力前馈 N·m【电机域】, DM 槽位直挂 current_feedforward_ptr
    float grav_ff_raw;    // DJI 槽位前馈镜像【C620 raw 域】, 单点换算于 GravityFeedforwardUpdate
                          // (= grav_ff×σ÷red×DJI_RAW_PER_NM, 钳±16384), 挂 DJI current_feedforward_ptr
    float k_spring, k_damp, deadband, tau_max, tau_step, follow_rate, teach_damp;
    float init_q;         // 初始位姿(Init 拷贝)
    DMMotorInstance *dm_motor;    // 混合驱动判别: 二选一非 NULL
    DJIMotorInstance *dji_motor;
    float q;              // 关节角 rad
    float omega;          // 关节角速度 rad/s
    float tau_motor;      // 本周期实发力矩 N·m【电机域】(遥测用, FOLLOW/ESTOP 为 0)
    CC_Homing_s homing;   // 堵转标零(参数+运行态收拢, INIT 步0 执行器)
} CustomController_Joint_s;

typedef struct
{
    CustomController_Ctrl_Cmd_s cmd;
    CustomController_Joint_s joint[CC_MOTOR_NUM];
    uint8_t motor_num;
    CC_Init_Status_e init_state;  // 初始化清单当前态(实例级, 逐轴标定细节在 joint[i].homing)
    uint16_t init_cnt;            // 当前步计时拍
} CustomControllerInstance;

/**
 * @brief 主臂组件初始化: 按 motor_type 注册 DM/DJI 电机, 命令层上电默认 CC_ESTOP.
 *        在 RobotInit 中调用 (发送线程复用 os_task.c DMMotorTaskInit + MotorControlTask)
 */
CustomControllerInstance *CustomControllerInit(CustomController_Init_Config_s *config);

/**
 * @brief 主臂任务: 首调完成 DM 使能握手, 之后刷新关节反馈并按 mode 六态执行.
 *        在 RobotTask 中以固定频率(1kHz)调用.
 */
void CustomControllerTask(void);

/**
 * @brief 解锁入口(急停恢复共用): 清 PID/反馈律状态 + 使能 + cmd_angle 锚定当前位置.
 *        调用端显式调用, 调用后紧挨写 mode (顺序不可反).
 *        robot 层解锁后直写工作档位(12-13 拍板不走 CC_INIT 自动清单; 回零走 CC_TestTrig 标志位).
 */
void CustomControllerEngageEntry(void);

/**
 * @brief 查询初始化状态(CC_Init_Status_e), robot 层监视: DONE 落目标档, ERROR 时组件已回写 ESTOP.
 */
CC_Init_Status_e CustomControllerInitStatus(void);
