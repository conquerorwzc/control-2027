#pragma once

#include "dji_motor.h"
#include "dmmotor.h"

// 标定开关：定义后关闭拨弹自动退弹和拨弹盘力矩前馈，仅保留 PI 原始输出，
// 用于重新采集“角度-力矩”原始曲线；采集完成后取消定义，再按曲线更新 LoaderFeedforward()。
// 注意：这个宏打开时退弹检测也是一直关闭的，标定期间不要注释它，
// 否则打到弹链末端或粘滑时会被判卡弹并反转 18°，直接打断采集。
// #define SHOOT_LOADER_CALIB_RAW // 标定已结束：注释后恢复退弹检测和力矩前馈。

// 标定期间连发积分的预置值，N*m。前馈关闭后积分需独自承担平均负载，
// Ki=0.3 时从 0 建到 ~3 N*m 约需 4 s；而 600°/s（20 发/s）下 50 发只够 2.5 s。
// 进入连发时直接预置，使速度约 0.3 s 内进入稳态；折叠取稳态段，预置不影响纹波形状。
#define SHOOT_LOADER_CALIB_I_PRELOAD 2.9f

// 单发标定开关：定义后向单发推进段注入固定前馈，连发前馈和自动退弹保持原样。
// 固定值接近实测低载段力矩：既能越过低力矩蠕动区，又低于 1.5 N*m 退弹力矩阈值，
// 避免正常慢速推进仅靠前馈就满足退弹条件。
// 标定取总力矩直接读 measure.torque；final_output 在 DMMotorSetRef 后已被覆盖为
// 含前馈的总输出，不要再叠加本固定值。
// 2026-12-01 标定已完成，新曲线已写入 LoaderFeedforward()；保留宏和固定值便于复标。
// #define SHOOT_LOADER_CALIB_SINGLE_FF
#define SHOOT_LOADER_CALIB_SINGLE_FF_NM 1.2f

typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON
} Shoot_Mode_e;
typedef enum
{
    FRICTION_OFF = 0,
    FRICTION_ON
} Friction_Mode_e;
typedef enum
{
    LOAD_STOP = 0,
    LOAD_1_BULLET,
    LOAD_BURSTFIRE
} Load_Mode_e;

// 机器人层只填写命令；摩擦轮为转子侧 °/s，拨弹盘为 rad。
typedef struct
{
    Shoot_Mode_e shoot_mode;        //发射组件的总使能命令
    Friction_Mode_e friction_mode;  //摩擦轮的独立开关，shoot_mode同时打开才能运行
    float friction_speed;           //摩擦电机的目标转速，单位是转子侧 °/s。
    Load_Mode_e load_mode;          //拨弹盘的工作模式，分为停止、位置步进和连续转动。
    uint32_t load_period_ms;        //单发逐颗调度周期；连发换算为速度；拨弹时须为正值，单位 ms。
} Shoot_Ctrl_Cmd_s;

typedef struct
{
    Motor_Init_Config_s friction_motor_config[FRICTION_NUM];
    Motor_Init_Config_s loader_motor_config;
    float friction_coefficients[FRICTION_NUM];
    float friction_speed_min;
    float friction_speed_max;
    float friction_single_current_ff; // 单发及仅开摩擦轮时的电流前馈，三轮共用。
    float friction_burst_current_ff;  // 连发电流前馈，单位为 C610 电流指令。
    float loader_step_angle;      // 一发对应的 J4310 电机角度，rad，正值。
    float loader_angle_tolerance; // 到位误差，rad。
    float loader_contact_angle; // 弹丸刚抵到单发限位时的电机累计角度，rad。
    PID_Init_Config_s loader_burst_pid;
} Shoot_Init_Config_s;

// 电机累计角度目标使用 loader_motor->motor_controller.pid_ref；
// 连发斜坡速度参考使用 loader_motor->motor_controller.speed_PID.Ref。
typedef struct
{
    Shoot_Ctrl_Cmd_s shoot_ctrl_cmd;
    DJIMotorInstance *friction_motor[FRICTION_NUM];
    DMMotorInstance *loader_motor;
    const Shoot_Init_Config_s *config; // 引用长期有效的初始化配置，不重复复制固定参数。
    float friction_set;
    float friction_current_ff; // 本周期选中的电流前馈，供三轮驱动读取。
    float loader_torque_feedforward;
    uint32_t last_load_tick;
    Load_Mode_e last_load_mode;
} ShootInstance;

/** @brief 注册三只 DJI 摩擦轮和一只 J4310；配置须在实例使用期间持续有效，当前仅初始化一个实例。 */
ShootInstance *ShootInit(Shoot_Init_Config_s *shoot_init_config);

/** @brief 单发以位置双环按周期逐颗拨弹，连发使用速度环；两种模式共用自动退弹状态机。 */
void ShootTask(void);
