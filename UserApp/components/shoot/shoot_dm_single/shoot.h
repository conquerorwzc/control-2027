#pragma once

#include "dji_motor.h"
#include "dmmotor.h"

// 拨弹盘前馈标定开关。一次只开一个，采集完成后全部注释。
//   SLOW      ：慢速连发 1001 ms/齿（约 0.52 rad/s），低增益速度环；
//               分段 FF（低载 1.5、落座区 4.2 N*m）、退弹关闭；采集相位（单发侧）和单发曲线形状。
//   SINGLE_FF ：复用旧单发标定宏；单发 1000 ms/齿，推进段固定前馈 1.2 N*m，
//               退弹和连发前馈保持；标定单发曲线。
//   BURST     ：连发 50 ms/齿（20 Hz）；FF=0、退弹关闭；采集连发曲线和相位（连发侧）。
// SLOW/BURST 标定期间不要注释已打开的开关；否则退弹会重新启用，打到弹链末端时反转 18° 打断采集。
// #define SHOOT_LOADER_CALIB_SLOW
// #define SHOOT_LOADER_CALIB_SINGLE_FF
// #define SHOOT_LOADER_CALIB_BURST

#if (defined(SHOOT_LOADER_CALIB_SLOW) + defined(SHOOT_LOADER_CALIB_SINGLE_FF) + defined(SHOOT_LOADER_CALIB_BURST)) > 1
#error "SHOOT_LOADER_CALIB_SLOW / SINGLE_FF / BURST 只能定义一个"
#endif

// SLOW/BURST：编译期关闭退弹；SLOW 用固定前馈越过落座区，BURST 前馈为 0。
#if defined(SHOOT_LOADER_CALIB_SLOW) || defined(SHOOT_LOADER_CALIB_BURST)
#define SHOOT_LOADER_CALIB_JAM_OFF
#endif

// 标定注入量：每个标定宏只保留自己那一项，避免三份常量同时可见。
// SLOW 的分段前馈直接写在 LoaderFeedforward 里，不再单列常量。
// 注意：I_PRELOAD 是积分预置，不是前馈。

#ifdef SHOOT_LOADER_CALIB_SINGLE_FF
// SINGLE_FF：单发推进段固定前馈。固定值接近实测低载段力矩：
// 既能越过低力矩蠕动区，又低于 1.5 N*m 退弹阈值，避免前馈本身触发退弹。
// 总力矩直接读 measure.torque；final_output 已含此值，分析时不要重复叠加。
#define SHOOT_LOADER_CALIB_SINGLE_FF_NM 1.2f
#endif

#ifdef SHOOT_LOADER_CALIB_BURST
// BURST 标定期间预置连发积分，缩短建立时间；只影响均值收敛，不影响纹波形状。
#define SHOOT_LOADER_CALIB_I_PRELOAD 2.9f
#endif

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
    uint8_t friction_fire_interlock_enable; // 1 = 等待摩擦轮稳定后才允许拨弹
    uint32_t friction_ready_hold_ms;        // 所有摩擦轮持续在容差内多久后视为稳定
    float friction_ready_tol_ratio;         // 启动稳定判据的相对转速容差
    float friction_ready_exit_ratio;        // 稳定后失效判据的相对转速容差
    float friction_ready_min_tol_aps;       // 相对容差之外的最小绝对容差，°/s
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
    float friction_ready_target; // 稳定判据对应的摩擦轮目标
    uint32_t friction_ready_since_ms; // 三个轮子连续进入容差的起始时刻
    uint8_t friction_ready;
    uint8_t friction_ready_band;
    uint8_t firing_active;        // 1 = 拨弹盘当前确有有效发射动作，后退弹/联锁停发时为 0
    float loader_torque_feedforward;
    uint32_t last_load_tick;
    Load_Mode_e last_load_mode;
} ShootInstance;

/** @brief 注册三只 DJI 摩擦轮和一只 J4310；配置须在实例使用期间持续有效，当前仅初始化一个实例。 */
ShootInstance *ShootInit(Shoot_Init_Config_s *shoot_init_config);

/** @brief 摩擦轮是否已稳定到可以拨弹；互锁未启用时返回 1。 */
uint8_t ShootFrictionReady(const ShootInstance *instance);

/** @brief 拨弹盘是否正在有效打弹；联锁停发、电机离线或卡弹退弹期间返回 0。 */
uint8_t ShootFiringActive(const ShootInstance *instance);

/** @brief 单发以位置双环按周期逐颗拨弹，连发使用速度环；两种模式共用自动退弹状态机。 */
void ShootTask(void);
