# F4 BMI088 台架测试

在仓库根目录构建带调试符号的固件。Ozone 加载生成的 `control-2026.elf`，在观察窗口添加全局变量 `robot`。测试固件只使用传感器和恒温链路，测试数据通过内存观察。

```powershell
cmake -S . -B build/bmi088-bench-f4 -G Ninja -DROBOT_TYPE=debug -DDEBUG_ROBOT_TEST=bmi088 -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/bmi088-bench-f4
```

HI05 原调试程序可用 `-DDEBUG_ROBOT_TEST=hi05` 选择。建议给两个项目各用一个构建目录。

## 上电和静置测试

上电前固定板子，等 `robot.ins.startup.stage` 到 `INS_BENCH_RUNNING`。状态依次经过探测、预热、零偏标定、初始姿态对齐和等待两路采样。探测重试时观察 `probe_attempts`、`sensor_error`。停在零偏标定时观察温度、`zero_samples / zero_target` 和 `zero_read_errors`。

在线标定在 39–41 °C 之间取 5,000 组成功读取的数据。检查 `robot.ins.zero_offset` 的三轴值（rad/s）、`zero_peak_rad_s` 和 `zero_accel_error_m_s2`，后两项可帮助发现标定期间的扰动。显著扰动后重新上电并保持静止，避免把运动平均进零偏。

连续静置两秒后，`robot.stillness.valid` 会置 1 并建立参考姿态。保持板子静止运行，记录 `elapsed_s`、`ypr_delta_deg`、`attitude_delta_deg`、其峰值以及每秒更新的 `gyro_mean_deg_s` 和 `gyro_norm_rms_deg_s`。检测到运动或样本超时时，`valid` 清零。固定夹具可以为这段测试提供姿态参考。

## 长时间运行

展开 `robot.runtime` 查看最近一个约一秒窗口的角速度、加速度、加速度观测和实际校正频率，以及两路丢样数。稳态的名义读取频率分别为约 2,000 Hz 和 1,600 Hz。持续观察 `robot.ins.gyro_dropped`、`accel_dropped`、`stream_fresh` 和 `control_faults`。最大 INS 服务耗时和四元数模长误差保存在 `robot.runtime`。

转动或受冲击后将板子放回上电夹具，检查 `robot.runtime.attitude_delta_from_startup_deg`。需要逐轴看残差时展开 `ypr_delta_from_startup_deg`。两个字段均用初始对齐完成时的姿态作为固定参考。

## 捕获冲击和旋转响应

`robot.capture` 分别以原始采样节拍保存 512 条角速度和 512 条加速度记录。角速度记录包含四元数和累计加速度校正次数。检测到明显加速度幅值变化或冲击时自动触发，约 125 ms 后冻结，包含触发前的数据。

- 将 `robot.capture_request` 写成 `1` 重新布防。先确认两路已有预触发数据。
- 需要手动捕获时，把该字段写成 `2`，命令在固件运行时生效。
- `robot.capture.state` 到 `INS_BENCH_FROZEN` 后查看波形。环形缓冲区的有效条数和下一写入位置分别在 `*_count` 和 `*_next`。最旧记录索引为 `(next + 512 - count) % 512`。
- 记录的 `cycles` 是数据就绪中断时的 DWT 周期计数，可能回绕。相对触发时间为 `(int32_t)(cycles - trigger_cycles) / clock_hz` 秒。角速度单位 rad/s，加速度单位 m/s²。

固定姿态施加振动时，比较振动前、期间和停止后的四元数与校正次数。测量已知转角误差、真实响应延迟和恢复时间时，使用机械限位、编码器或其他独立姿态基准。延迟测量还要求基准与触发时刻对齐。
