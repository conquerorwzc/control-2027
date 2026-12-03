#pragma once

#ifdef INS_BMI088_BENCH
#include "ins_bench.h"

typedef struct {
  float gyro_hz;
  float accel_hz;
  float accel_observation_hz;
  float accel_correction_hz;
  float max_service_us;
  float quaternion_norm_error_max;
  float attitude_delta_from_startup_deg;
  float yaw_delta_from_startup_deg;
  float pitch_delta_from_startup_deg;
  float roll_delta_from_startup_deg;
  uint32_t gyro_dropped_in_window;
  uint32_t accel_dropped_in_window;
} IMU_BenchRuntime_s;

typedef enum {
  INS_BENCH_STILLNESS_STREAM = 1U << 0,
  INS_BENCH_STILLNESS_GYRO = 1U << 1,
  INS_BENCH_STILLNESS_ACCEL = 1U << 2,
} IMU_BenchStillnessBlock_e;

typedef struct {
  uint8_t valid;
  uint8_t blocked_by;
  uint32_t samples_in_window;
  float elapsed_s;
  float yaw_delta_deg;
  float pitch_delta_deg;
  float roll_delta_deg;
  float attitude_delta_deg;
  float peak_attitude_delta_deg;
  float gyro_mean_deg_s[3];
  float gyro_norm_rms_deg_s;
} IMU_BenchStillness_s;

typedef enum {
  IMU_BENCH_DRIFT_IDLE,
  IMU_BENCH_DRIFT_RUNNING,
  IMU_BENCH_DRIFT_DONE,
  IMU_BENCH_DRIFT_CANCELLED,
  IMU_BENCH_DRIFT_NOT_READY,
} IMU_BenchDriftState_e;

typedef enum {
  IMU_BENCH_DRIFT_STREAM = 1U << 0,
  IMU_BENCH_DRIFT_TEMPERATURE = 1U << 1,
  IMU_BENCH_DRIFT_MOTION = 1U << 2,
  IMU_BENCH_DRIFT_BIAS_CHANGED = 1U << 3,
} IMU_BenchDriftFlag_e;

#define IMU_BENCH_DRIFT_MINUTES 35U

typedef struct {
  IMU_BenchDriftState_e state;
  uint32_t flags;
  uint32_t elapsed_ms;
  uint32_t gyro_dropped;
  uint32_t accel_dropped;
  float temperature_min_c;
  float temperature_max_c;
  float yaw_delta_deg;
  float yaw_peak_to_peak_deg;
  float pitch_delta_deg;
  float roll_delta_deg;
  float yaw_at_minute_deg[IMU_BENCH_DRIFT_MINUTES];  // 索引 0 为第 1 分钟
} IMU_BenchDrift_s;

typedef struct {
  uint32_t clock_hz;
  uint8_t monitor_started;
  uint8_t ins_init_returned;
  float uptime_s;
  INS_BenchSnapshot_s ins;
  IMU_BenchRuntime_s runtime;
  IMU_BenchStillness_s stillness;
  uint32_t gyro_trim_request;
  uint32_t capture_request;
  INS_BenchCapture_s capture;
  uint32_t drift_request;  // 1 开始，2 取消
  IMU_BenchDrift_s drift;
} RobotInstance;

extern volatile RobotInstance robot;
#endif

/**
 * @brief 在 Robot 任务启动时初始化调试项目。
 *
 */
void RobotInit(void);

/**
 * @brief 机器人任务,放入实时系统以一定频率运行,内部会调用各个应用的任务
 *
 */
void RobotTask(void);
