#pragma once

#include "chassis.h"
#include "remote_control.h"

#define SYSID_CONTROL_HZ 500u
#ifndef SYSID_INIT_ALL
#define SYSID_INIT_ALL 0
#endif

typedef enum
{
    SYSID_STATE_NEED_ESTOP,
    SYSID_STATE_ESTOP,
    SYSID_STATE_READY,
    SYSID_STATE_RETRACTING = 3, // 仅在双上启动时从长止挡内收，保留原 VOFA 状态编号。
    SYSID_STATE_RUNNING = 4,
    SYSID_STATE_FINISHED,
    SYSID_STATE_FAULT,
    SYSID_STATE_DRY_RUNNING,
    SYSID_STATE_HOLDING // 单腿无簧采集完成，双上保持最后工作点，退出双上撤力。
} SysIdState;

typedef enum
{
    SYSID_MODE_NONE,
    SYSID_MODE_HIP_IN_PHASE,
    SYSID_MODE_HIP_ANTI_PHASE,
    SYSID_MODE_HIP_STEP,
    SYSID_MODE_WHEEL_STEP_10,
    SYSID_MODE_WHEEL_STEP_30,
    SYSID_MODE_WHEEL_STEP_60,
    SYSID_MODE_WHEEL_SWEEP,
    SYSID_MODE_HIP_RAMP,
    SYSID_MODE_HIP_TRIANGLE_02,
    SYSID_MODE_HIP_TRIANGLE_05,
    SYSID_MODE_HIP_TRIANGLE_10,
    SYSID_MODE_WHEEL_CURRENT_RAMP,
    SYSID_MODE_LEG_LENGTH,
    SYSID_MODE_STATIC_HOLD,
    SYSID_MODE_STATIC_GRID
} SysIdMode;

typedef enum
{
    SYSID_HIP,
    SYSID_WHEEL_STEP,
    SYSID_WHEEL_SWEEP,
    SYSID_HIP_STEP,
    SYSID_HIP_RAMP,
    SYSID_HIP_TRIANGLE,
    SYSID_WHEEL_CURRENT_RAMP,
    SYSID_WHEEL_STEADY,
    SYSID_WHEEL_COAST,
    SYSID_HIP_STATIC,
    SYSID_HIP_BATCH,
    SYSID_HIP_PATH_VALIDATION,
    SYSID_HIP_RADIAL_VALIDATION,
    SYSID_RIGHT_PATH_VALIDATION,
    SYSID_WHEEL_ON_PURE_PD,
    SYSID_WHEEL_IDENT
} SysIdTrial;

#define SYSID_IS_PATH_VALIDATION(trial) ((trial) == SYSID_HIP_PATH_VALIDATION || (trial) == SYSID_HIP_RADIAL_VALIDATION || (trial) == SYSID_RIGHT_PATH_VALIDATION || (trial) == SYSID_WHEEL_ON_PURE_PD)

#define SYSID_IS_HIP(trial)                                                                                            \
    ((trial) == SYSID_HIP || (trial) == SYSID_HIP_STEP || (trial) == SYSID_HIP_RAMP ||                                \
     (trial) == SYSID_HIP_TRIANGLE || (trial) == SYSID_HIP_STATIC || (trial) == SYSID_HIP_BATCH || SYSID_IS_PATH_VALIDATION(trial))

typedef enum
{
    SYSID_PHASE_NONE,
    SYSID_PHASE_BASELINE,
    SYSID_PHASE_EXCITE,
    SYSID_PHASE_RECOVERY,
    SYSID_PHASE_MOTION_DETECTED,
    SYSID_PHASE_POSITIONING,
    SYSID_PHASE_UNSETTLED,
    SYSID_PHASE_TORQUE_LIMIT
} SysIdPhase;

typedef enum
{
    SYSID_HIP_FRONT,
    SYSID_HIP_REAR,
    SYSID_HIP_BOTH_IN_PHASE,
    SYSID_HIP_BOTH_ANTI_PHASE
} SysIdHipPattern;

typedef struct
{
    ChassisInstance *chassis;
    RC_ctrl_t *rc_data;
    SysIdState state;
    SysIdMode mode;
    SysIdPhase phase;
    SysIdHipPattern hip_pattern;
    float hip_workpoint_rad[CHASSIS_JOINT_COUNT];
    float hold_bias_nm[2]; // Active single-leg front/rear holding feedforward, before load-map correction.
    float length_target_m;
    uint8_t workpoint_id; // P0..P6 shared, P7..P9 upright or extended.
    uint8_t static_visit_id; // Static hold IDs 7..206 (legacy horizontal) or 7..226 (upright/extended).
} RobotInstance;

void RobotInit(void);
void RobotTask(void);
RobotInstance *RobotGet(void);
