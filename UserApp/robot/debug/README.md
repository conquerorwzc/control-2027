# F4 BMI088 台架测试

在仓库根目录的 `CMakeLists.txt` 中启用 `set(ROBOT_TYPE "debug")`，并注释其他机器人配置。用 CLion 的 Debug 配置编译，在 Ozone 加载 `cmake-build-debug/control-2026.elf`，然后在观察窗口添加全局变量 `robot`。测试固件只使用传感器和恒温链路，测试数据通过内存观察。

`debug/robot.cmake` 默认启用 `set(DEBUG_ROBOT_TEST "bmi088")`。需要原 HI05 程序时，在同一文件中启用 `set(DEBUG_ROBOT_TEST "hi05")`，并注释 BMI088 配置。

## 上电和静置测试

BMI088 台架默认设为 `BMI088_BENCH_ZERO_SECONDS 320`，上电前将板子固定。约 60 秒温稳筛选通过后，连续采集至少 320 秒、共至少 160,000 组三轴零偏样本。在 `robot.cmake` 可选择 20、200 或 320 秒，20 秒使用原 5 秒升温等待逻辑，200 和 320 秒使用同一套长标定温稳筛选。普通兵种使用现有的启动配置和标定流程。

温稳判据以 40 °C 为目标。原始温度需处于 39.5–40.5 °C，最近六个连续 10 秒窗的均值需同时处于 39.75–40.25 °C，且最大值与最小值相差不超过一个寄存器码宽（0.125 °C）。采集过程中继续检查这六个均值和相对于采集起点的温差。这个判据用于筛掉可测的温度变化，板载温度计的读数无法证明 ±0.03 °C 的实际恒温精度。

在 `robot.ins.startup` 查看 `zero_thermal_seconds / zero_warmup_target_s`、`zero_thermal_min_c / zero_thermal_max_c`、`zero_samples / zero_target` 和 `zero_capture_elapsed_ms`。`zero_checkpoint_rad_s[0..2]` 分别保存同一轮前约 20、200、320 秒的三轴均值，并由 `zero_checkpoint_mask` 的低三位标记有效性。实际应用的是所选档位的最终均值。320 秒档中的 20 秒和 200 秒快照可用作同轮零偏估计的对照。窗口重建时会清除已有对照点。独立的三档角度漂移对照仍需各自用对应的起始零偏启动后复测。

运动检查使用约 100 ms 数据块的均值和波动。长标定遇到运动、失温或长采样间断后重新等待，孤立坏读数会丢弃所在数据块。`zero_last_reject` 的 `1` 到 `6` 依次表示读失败、采样间断、温度超出区间、温度变化超限、陀螺仪块超限、加速度块超限。超过 480 秒仍未成功时，台架会标记 `INS_BENCH_ZERO_RETRYING` 并继续标定。20 秒对照档的状态提示周期仍为 60 秒。成功后 `zero_result` 为 `INS_BENCH_ZERO_ACCEPTED`，加热占空比可在 `robot.ins.heater_duty_pct` 查看。

将 `imu_config.offset_flag` 设为 `1` 可使用 `bmi088_test.c` 中的离线 `GyroOffset`。上电后通过 `robot.ins.zero_offset` 核对三轴值，并检查 `zero_result` 是否为 `INS_BENCH_ZERO_OFFLINE`。温度稳定后再开始统计漂移。

连续静置两秒后，`robot.stillness.valid` 会置 1 并建立参考姿态。保持板子静止运行，记录 `elapsed_s`、`yaw_delta_deg`、`pitch_delta_deg`、`roll_delta_deg`、`attitude_delta_deg`、其峰值以及每秒更新的 `gyro_mean_deg_s` 和 `gyro_norm_rms_deg_s`。检测到运动或样本超时时，`valid` 清零。固定夹具可以为这段测试提供姿态参考。

排查固定台架上的 Yaw 零漂时，同时记录 `robot.ins.Yaw`、`robot.ins.temperature` 和 `robot.ins.gyro_mean_deg_s[2]`。`robot.ins.gyro_mean_deg_s` 每秒用该窗口收到的陀螺仪原始节拍样本计算一次，已经扣除上电零偏，单位为 °/s。`robot.ins.gyro_mean_samples` 是其样本数。两项独立于静置判定，由接收陀螺仪样本驱动。`robot.stillness.blocked_by` 的位 `1`、`2`、`4` 分别表示采样不新鲜、角速度超限、加速度模长偏离重力过多，多个原因可同时出现。

## 长时间运行

### 35 分钟静置与 Allan 偏差

待 `robot.ins.startup.stage` 为 `INS_BENCH_RUNNING`，保留固定夹具并将 `robot.drift_request` 写成 `1`。在 `robot.drift` 查看进度、Yaw 净漂移与峰峰值、当前 Pitch/Roll 残差、温度极值以及 `yaw_at_minute_deg`（索引 0 是第 1 分钟）。35 分钟后状态为 `IMU_BENCH_DRIFT_DONE`，结果冻结。写 `2` 取消。`flags` 的位 `1`、`2`、`4`、`8` 分别标记流失效或角速度掉帧、温度出窗、检测到明显运动、零偏中途变化。标记不影响主循环，供数据验收时使用。台架要用夹具保证静止，六轴 IMU 无法区分恒定的缓慢航向旋转和零偏。

实测 Allan 偏差使用连续的近 1 秒陀螺仪均值，`robot.ins.gyro_mean_index` 每完成一窗递增，`gyro_mean_span_cycles` 用 `robot.clock_hz` 换算为秒，`gyro_mean_dropped` 标记窗口内掉帧。从 Ozone 导出时，采集频率设为高于每秒一次，例如 10 Hz，从同一恒温静置区间取得这些字段和 `gyro_mean_deg_s[0..2]`。整理成 CSV 列 `index,span_s,dropped,gx,gy,gz`（角速度单位 °/s），用 `python UserApp/robot/debug/imu_allan.py 数据.csv` 计算三轴重叠 Allan 偏差，结果以 °/h 输出。脚本会拒绝跳号、掉帧和采样窗不等时等数据问题。

35 分钟测试主要看直接测得的净漂移、峰峰值和温度依赖。要用 Allan 曲线判断 200–720 秒的平均窗口，应另连续静置记录数小时。当前代码采用 320 秒作为工程试验点，板级最优时长、35 分钟误差以及加速度计绝对零偏需要各自的实测数据。单一静止姿态下的加速度计用于运动筛选和重力对齐，三轴绝对零偏需要多姿态或外部基准。

### 固定台架运行态 Z 轴补标

在已固定板子的台架上，等 `robot.ins.startup.stage` 为 `INS_BENCH_RUNNING` 且温度读数稳定后，将 `robot.gyro_trim_request` 写成 `1`。保持板子固定，采集约 4 秒参考和约 60 秒合格陀螺仪数据。状态和进度见 `robot.ins.gyro_trim`。写 `2` 可取消当前补标。

`INS_BENCH_TRIM_APPLIED` 表示新 Z 轴零偏已用于后续样本，姿态保持连续。`residual_before_deg_s` 是本次施加的补偿量，`yaw_at_apply_deg` 是生效时的角度。记录生效后等长窗口的 `robot.ins.Yaw` 与 `gyro_mean_deg_s[2]`，从新窗口的起点计算净漂移和峰峰值。采样流失效、温度持续无效或温稳条件变化、连续运动块超限会拒绝本次补标。100 秒内未收足合格数据时超时，继续使用已有零偏。

### 采样和姿态诊断

展开 `robot.runtime` 查看最近一个约一秒窗口的两路读取、加速度观测和实际校正频率。INS 默认由 1 kHz 的陀螺仪数据就绪事件唤醒，并读取最新的加速度样本。加速度计输出频率为 1,600 Hz，主动略过的中间样本不计为丢样。编译时指定 `BMI088_GYRO_ODR_HZ=2000U` 可启用 2 kHz 档，两路数据就绪事件分别唤醒 INS。两种档位都使用各传感器的时间戳和对应的群延迟补偿。

在 `robot.ins` 查看 `gyro_period_min_us`、`gyro_period_max_us`（两次有效读取对应的陀螺仪中断间隔，默认接近 1,000 µs）和 `gyro_read_latency_max_us`（中断到开始读取的最大延迟）。这些值从上电开始统计，丢帧会拉高最大间隔。`gyro_timing` 和 `accel_timing` 可区分读前遗漏、SPI/数据校验失败和读中遇到新事件。`accel_pending_overflow`、`accel_pending_expired` 记录加速度队列溢出和过期。最大 INS 服务耗时和四元数模长误差保存在 `robot.runtime`。

当前角度在 `robot.ins.Yaw`、`robot.ins.Pitch`、`robot.ins.Roll`，旧接口的多圈 Yaw 在 `robot.ins.YawTotalAngle`，单位为度。转动或受冲击后将板子放回上电夹具，检查 `robot.runtime.attitude_delta_from_startup_deg`。逐轴残差在 `yaw_delta_from_startup_deg`、`pitch_delta_from_startup_deg` 和 `roll_delta_from_startup_deg`。这些残差均以初始对齐完成时的姿态为参考。

## 捕获冲击和旋转响应

`robot.capture` 分别以原始采样节拍保存 512 条角速度和 512 条加速度记录。角速度记录包含四元数和累计加速度校正次数。检测到明显加速度幅值变化或冲击时自动触发，约 125 ms 后冻结，包含触发前的数据。

- 将 `robot.capture_request` 写成 `1` 重新布防。先确认两路已有预触发数据。
- 需要手动捕获时，把该字段写成 `2`，命令在固件运行时生效。
- `robot.capture.state` 到 `INS_BENCH_FROZEN` 后查看波形。环形缓冲区的有效条数和下一写入位置分别在 `*_count` 和 `*_next`。最旧记录索引为 `(next + 512 - count) % 512`。
- 记录的 `cycles` 是数据就绪中断时的 DWT 周期计数，可能回绕。相对触发时间为 `(int32_t)(cycles - trigger_cycles) / clock_hz` 秒。角速度单位 rad/s，加速度单位 m/s²。

固定姿态施加振动时，比较振动前、期间和停止后的四元数与校正次数。测量已知转角误差、真实响应延迟和恢复时间时，使用机械限位、编码器或其他独立姿态基准。延迟测量还要求基准与触发时刻对齐。
