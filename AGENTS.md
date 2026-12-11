# AGENTS.md — control-2026

## Build

Cross-compile for STM32 (arm-none-eabi-gcc, C11, CMake 3.16+). Ninja recommended.

**默认用 Debug 构建**; 只有在明确需要产物体积/性能(如最终烧录包)时才切 Release。

```bash
cmake -DCMAKE_BUILD_TYPE=Debug -G Ninja -B cmake-build-debug
cmake --build cmake-build-debug
```

- 构建目录统一用 `cmake-build-debug`(与 `.clangd` 的 `CompilationDatabase`、`.vscode/tasks.json` 的任务一致)。
- **`CMAKE_BUILD_TYPE` 才是 CMake 认的变量名**; 写 `-DbuildType=...` 不生效, 会静默落到默认的 Debug。
- 产物: `.elf` / `.hex` / `.bin`, 位于构建目录。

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
| **Debug**(默认) | `-Og -g -gdwarf-2` | Adds `-DESC_DEBUG`; 日常开发与实机调试都用它 |
| Release | `-Ofast` | 仅在明确需要时使用(如最终烧录包) |
| RelWithDebInfo | `-Ofast -g` | |
| MinSizeRel | `-Os` | |

## Architecture

### Layers (bottom-up)

- **Hardware/** — MCU-specific: CMSIS, HAL, FreeRTOS port, linker scripts, startup. Per-MCU subdirectory.
- **Bsp/** — On-chip peripheral wrappers (CAN, GPIO, SPI, USART, PWM, I2C, DWT, etc.). Init functions are named `XXXRegister()` (preferred) or `XXXInit()`.
- **Modules/** — Functional modules (motor drivers, IMU, referee system, daemon, etc.).
- **UserApp/** — Application layer: robot definitions and shared components.
  - `UserApp/robot/<type>/` — Per-robot entry: `robot.c`, `robot.h`, `robot.cmake`, `robot_config.h`.
  - `UserApp/components/` — Reusable subsystems: chassis, gimbal, shoot, loader, gantry, grab.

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

- **配置的形状归组件层, 数值归 robot 层**: 组件在自己的头文件里定义 `*_Init_Config_s`; 机器人层在 `robot_config.h` 里填出唯一的配置对象并传给 `XXXInit()`。
- **配置只在初始化时用一次**: `XXXInit()` 把运行期需要的参数分发到实例字段, 电机/PID/PWM 等一次性配置用完即弃; **实例里不保留配置副本/指针**。看参数直接去 `robot_config.h`, 不要在实例里再存一份。

### 跨模块通信(在 robot 层完成)

组件之间**不互相包含**, 也不存在任何消息中心。跨模块通信统一在 **robot 层**完成:

- `UserApp/components/<x>/` 的组件只暴露自己的 `*_Init_Config_s` 与实例接口, 不 include 其它组件;
- 需要别的组件的数据时, 由 `UserApp/robot/<type>/robot.c` 持有双方实例指针后读取, 或把需要的字段直接传进对方初始化;
- 需要在组件间共享的数据结构, 定义在 robot 层(`robot.h`), 组件只接收自己用得上的字段;
- 历史上的发布-订阅机制(`message_center`)已**从仓库中彻底移除**, 不保留声明、兼容层或"已弃用"的占位说明。
- 现状例外: `components/chassis/chassis_rabbit` 与 `components/chassis/chassis_wheel_legged` 这两个遗留底盘组件仍直接 `#include "robot_config.h"`, 属待改造项; 新代码不得沿用这种写法。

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

- **格式化以 `.clang-format` 为准**: Google 基风格, 120 列, 2 空格缩进, K&R 大括号, 无 Tab。IDEA/CLion 与 VSCode 都读这个文件, 不要在代码里手工改格式与它对着干。
- **唯一允许的人工排版区**: 大块"指定初始化器"配置表(如 `robot_config.h` 的参数表)用 `// clang-format off` … `// clang-format on` 包住, 内部保持"字段 = {" 贴在一起、每层 2 格的写法。
  原因: clang-format 对"指定初始化器里的大括号"固定拆行(第 2 层起必断), 而这些表是纯数据表, 可读性优先于机器排版。表以外的所有代码一律走格式化工具。
- `.clangd`: ClangTidy with `performance-*`, `modernize-*`, `clang-analyzer-*`, plus identifier naming rules。ClangTidy 只在本地 IDE 提示, **不是 CI 门禁**; 但命名规则要照着写。

### Naming conventions (enforced by ClangTidy — different from typical C)

| Element | Convention | Example |
|---------|-----------|---------|
| Functions, methods | `CamelCase` | `RobotInit()`, `ShootDartInit()` |
| Structs, enums, classes | `CamelCase` | `RobotInstance`, `Robot_Mode_e` |
| Variables, members | `lower_case` | `robot_mode`, `control_mode` |
| Private/protected members | `lower_case` + `_` suffix | `data_`, `count_` |
| Constants | `k` prefix + `CamelCase` | `kMaxSpeed` |
| Namespaces | `lower_case` | |

- Instance type names end with `Instance` or `_t`: `ChassisInstance`, `DartBelt_t`.
- Init config structs end with `_Init_Config_s`: `GimbalDart_Init_Config_s`.
- Enum type names end with `_e`: `Robot_Mode_e`, `Dart_State_e`.
- Include guards: `#pragma once` preferred.
- CAN communication structs MUST use `#pragma pack(1)` … `#pragma pack()`.

## Conditional compilation patterns

- `#ifdef ROBOT_TYPE_<NAME>` — robot-specific code paths
- `#ifdef STM32F407xx` / `#elifdef STM32H7` — MCU-specific code
- `#ifdef ONE_BOARD` / `#ifdef CHASSIS_BOARD` / `#ifdef GIMBAL_BOARD` — board configuration
- `#ifdef ESC_DEBUG` — debug-only blocks
- `#ifdef USE_DUAL_RC` / `#elifdef USE_DUAL_RC_NEW` — remote type
- `#pragma message(...)` patters used for config-change warnings

## Commit and PR style

Follow [PR_CI使用说明.md](PR_CI使用说明.md), sections 3.2 and 3.3.

- **提交消息只写标题, 不写正文**: 用一次 `git commit -m "<type>: <简要说明>"`, 不要追加第二段正文、不要用编辑器补说明。
- 标题用 `<type>: <简要说明>`, for example `fix: 恢复导航串口配置`. Do not use square-bracket prefixes such as `[fix]`.
- PR titles use the same `<type>: <简要说明>` format for consistency.
- PR descriptions must include `修改内容` (what and why), `影响范围` (robots, modules, or hardware), and `验证情况` (build, warnings, and hardware test status). Clearly state any checks not performed.
- 不要提交本地构建输出、IDE 缓存或临时文件; 本机专用的忽略规则写 `.git/info/exclude`, 不要改仓库里的 `.gitignore`。

## CI

仓库有两个 GitHub Actions 工作流(细节见 `.github/CI_SETUP.md` 与 `PR_CI使用说明.md`):

- **`assign-layer-reviewers.yml`** — 非 Draft PR 自动按改动路径贴层级标签并请求审查人: `Bsp/**`→`area:bsp`, `Modules/**`→`area:modules`, `UserApp/**`→`area:userapp`, 其余路径→`area:other`。
- **`auto-pull.yml`** — 目标分支 push 后, Windows 自托管 Runner 只对本机该分支引用做**快进**; 分支被 worktree 检出或本地已分叉时安全失败, 需人工处理。

**PR 目标分支是 `dev`**(集成分支, 各机器人 PR 都提到这里); `master` 是它下游的稳定分支。开发分支要定期同步 dev: `git fetch origin && git merge origin/dev`。共享分支优先用 `merge`, 不要 rebase 后强推。

## Documentation

Internal docs are per-layer `.md` files (mostly in Chinese):
- `Bsp/bsp.md` — BSP layer design
- `Modules/module.md` — Module layer notes
- `UserApp/application.md` — Application layer architecture (task frequencies, dual-board setup, robot-layer communication)
- `UserApp/APP层应用编写指引.md` — Chinese app dev guide
- `PR_CI使用说明.md` — 协作开发指南(分支/提交/PR/CI/合并)
- `.github/CI_SETUP.md` — CI 工作流的变量配置

除本文件外, 另一份面向人的协作约束文档是 `PR_CI使用说明.md`; 仓库没有 pre-commit 钩子。
