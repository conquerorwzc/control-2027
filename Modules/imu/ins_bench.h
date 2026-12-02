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

typedef struct {
  INS_BenchStage_e stage;
  uint32_t probe_attempts;
  uint32_t sensor_error;
  uint32_t zero_samples;
  uint32_t zero_target;
  uint32_t zero_read_errors;
  float zero_peak_rad_s;
  float zero_accel_error_m_s2;
  float initial_q[4];
  float initial_ypr_deg[3];
} INS_BenchStartup_s;

typedef struct {
  INS_BenchStartup_s startup;
  float temperature;
  float zero_offset[3];
  float gyro[3];
  float accel[3];
  float q[4];
  float ypr[3];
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
// 存储由测试机器人持有。request 写 1 重新布防，写 2 手动触发。
void INS_BenchAttachCapture(volatile INS_BenchCapture_s *capture, volatile uint32_t *request);
INS_BenchCaptureState_e INS_BenchCaptureState(void);
void INS_BenchCaptureTick(uint32_t cycles);
void INS_BenchRecordGyro(uint32_t cycles, uint32_t sample, const float gyro[3], const float q[4],
                         uint32_t accel_corrections);
void INS_BenchRecordAccel(uint32_t cycles, uint32_t sample, const float accel[3]);

#endif
