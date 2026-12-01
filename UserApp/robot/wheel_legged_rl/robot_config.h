#pragma once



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
    uint8_t workpoint_id; // 0 = baseline batch, 1–6 = dynamic workpoints.
    uint8_t static_visit_id; // 7..206 identify the 200 static visits in a split campaign.
} RobotInstance;