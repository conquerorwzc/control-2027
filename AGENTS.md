# AGENTS.md — control-2026

## Build

Cross-compile for STM32 (arm-none-eabi-gcc, C11, CMake 3.16+). Ninja recommended.

```bash
cmake -DbuildType=Release -G Ninja -B cmake-build-debug-stm32
cmake --build cmake-build-debug-stm32
```

Outputs: `.elf`, `.hex`, `.bin` in the build directory.

### Selecting robot and MCU

Edit `CMakeLists.txt` (lines 23–37). Uncomment exactly one `MCU_TYPE` and one `ROBOT_TYPE`:

```cmake
set(MCU_TYPE "stm32-f4")           # or stm32-h7
set(ROBOT_TYPE "sentry_omni_chassis")  # ~13 options listed in comments
```

- `MCU_TYPE` picks the toolchain cmake (`Hardware/<type>/<type>.cmake`) and linker script.
- `ROBOT_TYPE` sets the `ROBOT_TYPE_<name>` preprocessor define and includes the robot's `robot.cmake` from `UserApp/robot/<type>/`.

### Build types

| Type | Flags | Notes |
|------|-------|-------|
| Release | `-Ofast` | |
| RelWithDebInfo | `-Ofast -g` | |
| MinSizeRel | `-Os` | |
| Debug | `-Og -g -gdwarf-2` | Adds `-DESC_DEBUG` |

## Architecture

### Layers (bottom-up)

- **Hardware/** — MCU-specific: CMSIS, HAL, FreeRTOS port, linker scripts, startup. Per-MCU subdirectory.
- **Bsp/** — On-chip peripheral wrappers (CAN, GPIO, SPI, USART, PWM, I2C, DWT, etc.). Init functions are named `XXXRegister()` (preferred) or `XXXInit()`.
- **Modules/** — Functional modules (motor drivers, IMU, referee system, message_center, daemon, etc.).
- **UserApp/** — Application layer: robot definitions and shared components.
  - `UserApp/robot/<type>/` — Per-robot entry: `robot.c`, `robot.h`, `robot.cmake`, `robot_config.h`.
  - `UserApp/components/` — Reusable subsystems: chassis, gimbal, shoot, gantry, grab.

### Robot directory structure

Each robot has these 4 files:
- **`robot.cmake`** — Sets `CHASSIS_TYPE`, `GIMBAL_TYPE`, `SHOOT_TYPE` and declares sources. Included by root `CMakeLists.txt`.
- **`robot.h`** — `RobotInstance` struct, enums, `RobotInit()` / `RobotTask()` declarations.
- **`robot.c`** — Init and periodic control logic.
- **`robot_config.h`** — All physical parameters, CAN IDs, PID constants, board type macro.

### Instance-based design

Almost every module follows this pattern:
```c
XXX_Init_Config_s config = { ... };
XXXInstance* instance = XXXInit(&config);
// All operations use the instance pointer
XXXDoSomething(instance, ...);
```

### Pub-Sub message center (critical architecture rule)

Inter-module communication **must** use the `message_center` module. Apps are NOT allowed to directly include each other.

- `SubRegister(name, data_len)` → `Subscriber_t*`
- `PubRegister(name, data_len)` → `Publisher_t*`
- `SubGetMessage(sub, data_ptr)` — returns 0 (no new message) or 1
- `PubPushMessage(pub, data_ptr)` — pushes to all subscribers

Topics are C strings (max 32 chars). Max 12 topics, queue depth 1.

### RTOS tasks

Defined in `UserApp/os_task.c`:

| Task | Priority | Stack | Freq | Function |
|------|----------|-------|------|----------|
| motor | BelowNormal | 256 | ~1kHz | `MotorControlTask()` |
| daemon | Normal | 128 | 100Hz | `DaemonTask()` + `BuzzerTask()` |
| robot | Normal | 1024 | ~1kHz | `RobotTask()` |
| UI | Normal | 512 | — | `#if 0` disabled |

Tasks use `DWT_GetTimeline_ms()` to measure latency; overruns logged with `LOGERROR`.

### Board configuration

Exactly one of these must be defined in `robot_config.h`:
- `ONE_BOARD` — single MCU controls entire robot
- `CHASSIS_BOARD` — chassis-side MCU
- `GIMBAL_BOARD` — gimbal-side MCU

Dual-board communication is via CAN (shared bus — watch out for ID conflicts and load).

## Style & naming

- `.clang-format`: Google style, 120 cols, 4-space indent, no tabs
- `.clangd`: ClangTidy with `performance-*`, `modernize-*`, `clang-analyzer-*`, plus identifier naming rules.

### Naming conventions (enforced by ClangTidy — different from typical C)

| Element | Convention | Example |
|---------|-----------|---------|
| Functions, methods | `CamelCase` | `RobotInit()`, `PubPushMessage()` |
| Structs, enums, classes | `CamelCase` | `RobotInstance`, `Robot_Mode_e` |
| Variables, members | `lower_case` | `robot_mode`, `control_mode` |
| Private/protected members | `lower_case` + `_` suffix | `data_`, `count_` |
| Constants | `k` prefix + `CamelCase` | `kMaxSpeed` |
| Namespaces | `lower_case` | |

- Instance type names end with `Instance` or `_t`: `ChassisInstance`, `Subscriber_t`.
- Init config structs end with `_Init_Config_s`.
- Include guards: `#pragma once` preferred.
- CAN communication structs MUST use `#pragma pack(1)` … `#pragma pack()`.

## Conditional compilation patterns

- `#ifdef ROBOT_TYPE_<NAME>` — robot-specific code paths
- `#ifdef STM32F407xx` / `#elifdef STM32H7` — MCU-specific code
- `#ifdef ONE_BOARD` / `#ifdef CHASSIS_BOARD` / `#ifdef GIMBAL_BOARD` — board configuration
- `#ifdef ESC_DEBUG` — debug-only blocks
- `#ifdef USE_DUAL_RC` / `#elifdef USE_DUAL_RC_NEW` — remote type
- `#pragma message(...)` patters used for config-change warnings

## Defensive checks

- Validate at system boundaries once, then trust internal data and fixed generated contracts.
- After CubeAI initialization succeeds, do not repeatedly check generated input/output counts, descriptor pointers, or activation-buffer addresses. Those values are fixed by the generated model and build.
- Initialization failure must enter the robot fault/safe state and report the error. Do not silently return and add a `ready` flag check to every control-cycle call.
- Keep checks that represent real runtime or physical risk, including inference-call failure, non-finite policy outputs, stale external feedback, actuator limits, and mechanism singularities. Put safety checks in the single safety-arbitration path instead of scattering them through internal helpers.
- Before adding an `if` as protection, state the concrete reachable failure that triggers it. Do not add checks solely for pointer corruption, impossible generated-model mismatches, or hypothetical future callers.

## Commit and PR style

Follow [PR_CI使用说明.md](PR_CI使用说明.md), sections 3.2 and 3.3.

- Commit subjects use `<type>: <简要说明>`, for example `fix: 恢复导航串口配置`. Do not use square-bracket prefixes such as `[fix]`.
- Chinese descriptions are welcome. When generating PR titles, use the same `<type>: <简要说明>` format for consistency.
- PR descriptions must include `修改内容` (what and why), `影响范围` (robots, modules, or hardware), and `验证情况` (build, warnings, and hardware test status). Clearly state any checks not performed.

## Documentation

Internal docs are per-layer `.md` files (mostly in Chinese):
- `Bsp/bsp.md` — BSP layer design
- `Modules/module.md` — Module layer notes
- `UserApp/application.md` — Application layer architecture (52 lines, covers pub-sub model, task frequencies, dual-board setup)
- `UserApp/APP层应用编写指引.md` — Chinese app dev guide (70 lines)

No CI, no pre-commit hooks, no other instruction files exist.

## H723 D-Cache 与 DMA（wheelleg_RL，含后续 UI）

- 新增或修改任何 DMA 通路时，必须核对实际收发缓冲区的内存属性和所有权；包括后续裁判系统 UI 绘图、VOFA、UART、SPI 等。对可缓存 RAM，按传输方向维护缓存，不是一律调用 Clean。
- **发送（CPU 写、DMA 读）**：整帧和帧尾写完后、启动 DMA 前，对 DMA 实际读取的地址和完整字节范围执行 Clean。UI 若走已处理的 USARTSend DMA 分支，不重复 Clean；若绕过 BSP 直接调用 HAL，调用方必须落实同样规则。DMA 完成前不得改写或复用该缓冲。
- **接收（DMA 写、CPU 读）**：使用 32 字节对齐且独占完整缓存行的 RX 缓冲；交给 DMA 前 Invalidate，完成后、CPU 读取前再次 Invalidate。DMA 持有期间 CPU 不写；完成后不要用 Clean 代替 Invalidate，以免旧缓存覆盖新数据。
- 已明确位于 DMA 可访问的非缓存区时，不必手动维护缓存，但仍须遵守缓冲所有权。不要用每帧刷新整个 D-Cache 代替按地址维护。
