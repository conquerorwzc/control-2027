#pragma once

#ifdef INS_BMI088_BENCH

#include <stdint.h>

typedef enum {
  INS_BENCH_IDLE,
  INS_BENCH_PROBE,
  INS_BENCH_WARMUP,
  INS_BENCH_ZEROING,
  INS_BENCH_ALIGNMENT,
  INS_BENCH_WAIT_STREAM,
  INS_BENCH_RUNNING,
  INS_BENCH_TASK_ERROR,
} INS_BenchStage_e;

typedef enum {
  INS_BENCH_ROLLING,
  INS_BENCH_TRIGGERED,
  INS_BENCH_FROZEN,
} INS_BenchCaptureState_e;

typedef enum {
  INS_BENCH_ZERO_PENDING,
  INS_BENCH_ZERO_ACCEPTED,
  INS_BENCH_ZERO_OFFLINE,
  INS_BENCH_ZERO_TIMEOUT,
  INS_BENCH_ZERO_RETRYING,
} INS_BenchZeroResult_e;

typedef struct {
  INS_BenchStage_e stage;
  uint32_t probe_attempts;
  uint32_t sensor_error;
  uint32_t zero_samples;
  uint32_t zero_target;
  uint32_t zero_read_errors;
  INS_BenchZeroResult_e zero_result;
  uint32_t zero_elapsed_ms;
  uint32_t zero_restarts;
  uint32_t zero_timeouts;
  uint8_t zero_thermal_seconds;
  uint8_t zero_last_reject;
  float zero_peak_rad_s;
  float zero_accel_error_m_s2;
  float zero_temperature_min;
  float zero_temperature_max;
  float zero_block_gyro_mean_deg_s;
  float zero_block_gyro_rms_deg_s;
  float zero_block_gyro_peak_deg_s;
  float zero_block_accel_mean_m_s2;
  float zero_block_accel_rms_m_s2;
  float initial_q[4];
  float initial_yaw_deg;
  float initial_pitch_deg;
  float initial_roll_deg;
  uint32_t zero_warmup_target_s;
  uint32_t zero_attempt_timeout_s;
  uint32_t zero_capture_elapsed_ms;
  float zero_thermal_min_c;
  float zero_thermal_max_c;
  uint32_t zero_checkpoint_mask;   // 位 0/1/2 对应 20/200/320 秒
  float zero_checkpoint_rad_s[3][3];
} INS_BenchStartup_s;

typedef enum {
  INS_BENCH_TRIM_IDLE,
  INS_BENCH_TRIM_COLLECTING,
  INS_BENCH_TRIM_APPLIED,
  INS_BENCH_TRIM_CANCELLED,
  INS_BENCH_TRIM_REJECTED,
  INS_BENCH_TRIM_TIMEOUT,
} INS_BenchTrimState_e;

typedef struct {
  INS_BenchTrimState_e state;
  uint32_t samples;
  uint32_t target_samples;
  uint32_t elapsed_ms;
  uint32_t rejected_blocks;
  uint8_t last_reject;
  float previous_offset_z_rad_s;
  float applied_offset_z_rad_s;
  float residual_before_deg_s;
  float calibration_temperature_c;
  float yaw_at_apply_deg;
} INS_BenchGyroTrim_s;

typedef struct {
  uint32_t irq_edges;
  uint32_t missed_before_read;
  uint32_t no_new_sample;
  uint32_t read_errors;
  uint32_t edge_during_read;
  uint32_t max_read_cycles;
  uint32_t max_irq_period_cycles;
} INS_BenchInputTiming_s;

typedef struct {
  INS_BenchStartup_s startup;
  INS_BenchGyroTrim_s gyro_trim;
  float temperature;
  float zero_offset[3];
  float gyro[3];
  float accel[3];
  float q[4];
  float Yaw;    // °
  float Pitch;  // °
  float Roll;   // °
  float gyro_mean_deg_s[3];
  uint32_t gyro_mean_samples;
  uint32_t gyro_samples;
  uint32_t accel_samples;
  uint32_t gyro_dropped;
  uint32_t accel_dropped;
  uint32_t gyro_cycles;
  uint32_t accel_cycles;
  uint32_t accel_observations;
  uint32_t accel_corrections;
  uint32_t max_service_cycles;
  uint32_t control_faults;
  uint8_t stream_fresh;
  uint8_t tracking_valid;
  INS_BenchCaptureState_e capture_state;
  float YawTotalAngle;  // °，与旧版 INS_t 的累计角一致
  float heater_duty_pct;
  float gyro_period_min_us;
  float gyro_period_max_us;
  float gyro_read_latency_max_us;
  INS_BenchInputTiming_s gyro_timing;
  INS_BenchInputTiming_s accel_timing;
  uint32_t accel_pending_overflow;
  uint32_t accel_pending_expired;
  uint32_t gyro_mean_index;        // 约每秒递增，用于去重并检查导出遗漏
  uint32_t gyro_mean_span_cycles;  // 本窗口时长，可用 robot.clock_hz 换算
  uint32_t gyro_mean_dropped;      // 本窗口未收到的陀螺样本数
  uint8_t temperature_valid;
} INS_BenchSnapshot_s;

#define INS_BENCH_CAPTURE_CAPACITY 512U

typedef struct {
  uint32_t cycles;
  uint32_t sample;
  float gyro[3];
  float q[4];
  uint32_t accel_corrections;
} INS_BenchGyroRecord_s;

typedef struct {
  uint32_t cycles;
  uint32_t sample;
  float accel[3];
} INS_BenchAccelRecord_s;

typedef struct {
  INS_BenchCaptureState_e state;
  uint32_t trigger_cycles;
  uint32_t clock_hz;
  uint32_t gyro_next;
  uint32_t accel_next;
  uint32_t gyro_count;
  uint32_t accel_count;
  INS_BenchGyroRecord_s gyro[INS_BENCH_CAPTURE_CAPACITY];
  INS_BenchAccelRecord_s accel[INS_BENCH_CAPTURE_CAPACITY];
} INS_BenchCapture_s;

void INS_BenchRead(INS_BenchSnapshot_s *snapshot);
void INS_BenchAttachGyroTrim(volatile uint32_t *request);
// 存储由测试机器人持有。request 写 1 重新布防，写 2 手动触发。
void INS_BenchAttachCapture(volatile INS_BenchCapture_s *capture, volatile uint32_t *request);
INS_BenchCaptureState_e INS_BenchCaptureState(void);
void INS_BenchCaptureTick(uint32_t cycles);
void INS_BenchRecordGyro(uint32_t cycles, uint32_t sample, const float gyro[3], const float q[4],
                         uint32_t accel_corrections);
void INS_BenchRecordAccel(uint32_t cycles, uint32_t sample, const float accel[3]);

#endif
