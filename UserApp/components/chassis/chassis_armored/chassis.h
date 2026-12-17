#pragma once

#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"
#include <stdbool.h>

/** 从车体自身看，麦轮和抬升齿条共用这一组角位下标。 */
typedef enum
{
    CORNER_LF,   // 左前角，索引 0。
    CORNER_RF,   // 右前角，索引 1。
    CORNER_LR,   // 左后角，索引 2。
    CORNER_RR,   // 右后角，索引 3。
    CORNER_COUNT // 角位总数，用于四轴数组长度和循环上界。
} CornerIndex;

/** 左右引导轴各有独立零位，共用一个转子角偏移目标。 */
typedef enum
{
    GUIDE_LEFT,  // 车体左侧引导 M2006，索引 0。
    GUIDE_RIGHT, // 车体右侧引导 M2006，索引 1。
    GUIDE_COUNT  // 引导轴总数，用于左右引导数组。
} GuideIndex;

// 从车体自身看左右。CAN3 的 motor、zero_deg、offset_deg 和各轴计时都用同一组下标。
typedef enum
{
    LEFT_2006,  // 索引 0，左勾取 M2006，电调 ID 1。
    RIGHT_2006, // 索引 1，右勾取 M2006，电调 ID 2。
    LEFT_3508,  // 索引 2，左牵引 M3508，电调 ID 3。
    RIGHT_3508, // 索引 3，右牵引 M3508，电调 ID 4。
    SIDE_COUNT  // 勾取与牵引的总轴数，作为数组长度和循环上界。
} SideIndex;

/** 右拨杆选择的手动模式。一级台阶只能从升降／引导模式触发。 */
typedef enum
{
    CHASSIS_OFF,        // 遥控离线或右拨杆未在上／中档，各组停止输出并退出台阶流程。
    CHASSIS_LIFT_GUIDE, // 右拨杆中档。右摇杆控制抬升和引导，允许触发一级台阶。
    CHASSIS_TRACTION    // 右拨杆上档。右摇杆横向控制勾取、纵向控制牵引，已回零的抬升冻结轨迹，引导保持目标。
} ChassisMode;

/** 一级台阶阶段，由底盘根据实测位移、引导角误差和推进计时更新。 */
typedef enum
{
    STEP_IDLE,    // 空闲。抬升已回零时可接受一次新的上台阶请求。
    STEP_EXTEND,  // 伸出齿条，麦轮目标为零，等待前后两组各自到位。
    STEP_ADVANCE, // 保持抬升伸出，按同一时间基准推进引导斜坡和麦轮速度曲线。
    STEP_RETRACT  // 麦轮目标为零，引导保持结束目标，齿条收至零位后结束。
} StepStage;

#define CHASSIS_CMD_TOPIC "armored_chassis_cmd"

/** robot.c 每周期发布一次的底盘命令。摇杆量已作死区处理并归一化。 */
typedef struct
{
    ChassisMode mode;           // 本周期有效的手动档位或失能状态。
    bool start_step;            // 左拨杆有效上拨时置位一个周期。
    float forward, left, dial;  // 归一化的车体平移和转向输入
    float lift, guide;          // 手动升降、引导
    float side_2006, side_3508; // 勾取、牵引的归一化杆量。回中时停止累加目标角，已记零的轴继续保持位置。
} Chassis_Ctrl_Cmd_s;

/** 抬升几何与回零参数。上挡块为 0 mm，齿条向下伸出为负。 */
typedef struct
{
    float radius_mm[CORNER_COUNT];              // 各齿轮分度圆半径，位移 mm = 电机相对转角 rad × 半径 mm。
    float front_min_mm, rear_min_mm;            // 前组、后组各自允许的最小位移（最大伸出位置）。
    float speed_mm_s, sync_gain, max_sync_mm_s; // 轨迹速度 mm/s、同步纠偏增益 1/s、单轴纠偏速度上限 mm/s。
    float home_limit_nm[CORNER_COUNT],
        contact_nm[CORNER_COUNT]; // 各轴回零力矩上限、判定触顶的正向反馈力矩阈值，单位 N·m。
    float contact_speed_mm_s, contact_time_s,
        search_limit_mm; // 触顶速度上限、四轴同时触顶的持续时间、共用搜索参考的行程上限。
} LiftParam;

// CAN3 的角度和角速度均以转子为基准。电流阈值与驱动反馈 real_current 使用相同计数单位。
typedef struct
{
    float rate_2006_deg_s, rate_3508_deg_s, home_rate_deg_s; // 勾取、牵引满杆速率及牵引回零速率幅值（°/s）。

    // M2006 在运动和位置保持期间都检测堵转，左右轴分别判定。
    float hook_stall_speed_deg_s;         // 转速绝对值低于此值时视为低速（°/s）。
    float hook_stall_current;             // 反馈电流绝对值达到此值时视为高负载。
    float hook_stall_time_s;              // 低速且高负载连续维持多久才确认堵转（s）。
    bool hook_has_error_code[SIDE_COUNT]; // 按 SideIndex 选择可读取 C610 反馈末字节故障码的勾取轴。

    // M3508 只在寻找后挡块时使用以下参数，触挡后恢复正常位置闭环。
    float home_output_limit, home_timeout_s; // 搜索电流指令上限（C620 计数）及单轴搜索时限（s）。
    float contact_speed_deg_s, contact_current,
        contact_time_s; // 触挡需同时满足低转速和高反馈电流，连续时间以 s 计。
} SideParam;

/** 一级台阶麦轮速度曲线的一个采样点。相邻点之间作线性插值。 */
typedef struct
{
    float time_s, speed_deg_s; // 距引导启动的秒数、四个麦轮共用的目标转子角速度（°/s）。
} WheelSpeedPoint;

/** 一级台阶的实测曲线、引导行程和机构到位容差。 */
typedef struct
{
    WheelSpeedPoint wheel_curve[5]; // 时间原点为引导开始运动
    float guide_move_deg, guide_time_s, guide_tolerance_deg,
        lift_tolerance_mm; // 引导相对行程（转子 °）、斜坡时长（s）、单侧引导容差（°）、单根齿条容差（mm）。
} StepParam;

/** 机构在运行期间使用的只读参数，由车型配置提供。 */
typedef struct
{
    float wheel_speed_deg_s, turn_scale, turn_filter; // 手动轮速上限（°/s）、拨轮转向幅度系数、每周期转向滤波系数。
    float guide_rate_deg_s;                           // 手动引导满杆时增加目标角的速率（转子 °/s）。
    LiftParam lift;
    SideParam side;
    StepParam step;
} Chassis_Param_s;

/** 底盘注册所需配置。电机驱动会在注册时回填 CAN 回调和实例指针。 */
typedef struct
{
    const Chassis_Param_s *param; // 与底盘实例同寿命
    uint32_t lift_tx_period_ms;   // DM 发送任务的帧间延时（ms），由四台抬升电机各自使用。
    Motor_Init_Config_s wheel[CORNER_COUNT], guide[GUIDE_COUNT], side[SIDE_COUNT], lift[CORNER_COUNT];
} Chassis_Init_Config_s;

/** 四路抬升共用一条毫米轨迹，各自记录机械零位和位置反馈。 */
typedef struct
{
    DMMotorInstance *motor[CORNER_COUNT];
    volatile float target_mm, ref_mm,
        position_mm[CORNER_COUNT];      // 上层共用目标、限速后的共用参考、回零后四根齿条各自的实测位移。
    float zero_rad[CORNER_COUNT];       // 找挡块期间为搜索起点，回零后为机械零位
    float speed_ff_rad_s[CORNER_COUNT]; // 每轴速度前馈（rad/s），驱动在计算速度环时通过指针读取。
    float contact_s;                    // 四轴同时满足触顶条件的连续时间。
    bool reference_ready, home_started; // 四轴机械零位已建立、本轮搜索已记录起点。
    uint32_t last_tick;                 // DWT 上次读数，供本机构单独计算相邻调用的时间差。
} LiftState;

/** 两路引导的上电零位和共用位置指令，单位为转子度。 */
typedef struct
{
    DJIMotorInstance *motor[GUIDE_COUNT];
    volatile float target_deg;   // 两轴共用的转子多圈角增量
    float zero_deg[GUIDE_COUNT]; // 两轴首次同时已有有效反馈时，分别保存的实测转子角。
    bool zero_recorded;          // 左右引导零位均已记录。
    uint32_t last_tick;          // DWT 上次读数，供本机构单独计算相邻调用的时间差。
} GuideState;

// 在 Ozone 展开 robot.chassis.side.motor[i]，measure 为反馈，motor_controller 为该轴控制器。
// 记零后，实际相对角为 motor[i]->measure.total_angle - zero_deg[i]，可与 offset_deg[i] 对比。
typedef struct
{
    DJIMotorInstance *motor[SIDE_COUNT];
    volatile float offset_deg[SIDE_COUNT]; // 相对目标角（°）。3508 搜索时相对本轮搜索起点。
    float zero_deg[SIDE_COUNT];            // 2006 首次使能时的角度，或 3508 找到后挡块时的角度（°）。
    bool zero_recorded[SIDE_COUNT];        // 各轴独立记零，左右 3508 可先后完成回零。
    float home_elapsed_s[SIDE_COUNT];      // 3508 本轮搜索总时长（s），短暂触挡不清零。
    float contact_s[SIDE_COUNT];           // 2006 疑似堵转或 3508 疑似触挡的连续时间（s）。
    bool hook_stalled[SIDE_COUNT];         // 2006 堵转后仅锁定对应轴，切档不解除，主控复位后清零。
    uint32_t last_tick;                    // 四轴共用的上次 DWT 时间戳。
} SideState;

/** 一次上台阶动作跨周期保留的阶段、计时和引导起点。 */
typedef struct
{
    StepStage stage;
    float advance_s, guide_start_deg; // 推进阶段累计时间（s）、启动台阶动作时的引导目标偏移（°）。
    uint32_t last_tick;               // DWT 上次读数，供本机构单独计算相邻调用的时间差。
} StepState;

/** 底盘组件实例。robot.chassis 是在 Ozone 查看四组执行机构状态的入口。 */
typedef struct
{
    const Chassis_Param_s *param;
    Subscriber_t *cmd_sub;
    DJIMotorInstance *wheel[CORNER_COUNT];
    float rotate_command; // 滤波后的归一化转向量，失能或开始台阶动作时清零。
    LiftState lift;
    GuideState guide;
    SideState side;
    StepState step;
} ChassisInstance;

/**
 * @brief 注册四组电机和底盘命令订阅者，并将各电机置于停止输出状态。
 * @param[out] chassis 调用方提供的零初始化实例，供之后每个控制周期使用。
 * @param[in,out] config 电机注册配置；其中 param 指向的参数须在运行期间持续有效。
 * @pre 在 DM 发送任务创建前调用一次。
 */
void ChassisInit(ChassisInstance *chassis, Chassis_Init_Config_s *config);
/**
 * @brief 消费一帧车型命令，按当前模式更新四组机构的目标和使能状态。
 * @param[in,out] chassis 已初始化的底盘实例，由 RobotTask 发布命令后在同一周期调用。
 * @note 本周期没有新消息时按 CHASSIS_OFF 处理。
 */
void ChassisTask(ChassisInstance *chassis);
