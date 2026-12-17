# 写容易接手的代码

让下一个人知道一条规则在哪里改，改坏了会有什么表现。按任务选用下面的判断，小改动直接做，无需输出整套流程。

## 先确认编译目标

- 先查构建目录中缓存的 `-DROBOT_TYPE`，未指定时采用根目录 [CMakeLists.txt](CMakeLists.txt) 中唯一启用的默认目标。不同目标用不同的构建目录。保留用户选定的目标，不提交临时切换。
- 根配置默认使用 `stm32-f4`。先读 `UserApp/robot/<type>/robot.cmake`，它可以按 `BOARD_TYPE` 改选 `stm32-h7`。核对配置输出中的 `Robot type`、`MCU type` 和 `Hardware/<MCU_TYPE>/<MCU_TYPE>.cmake` 选用的链接脚本。
- 板型宏 `ONE_BOARD`、`CHASSIS_BOARD`、`GIMBAL_BOARD` 只能启用一个。检查 `robot_config.h` 和 CMake 编译定义，避免重复配置。条件编译以实际目标为准，核对 `compile_commands.json` 中的 `STM32F407xx`、`STM32H723xx` 等宏，别假定自动定义了 `ROBOT_TYPE_<name>`。

在仓库根目录使用 CMake 3.16+、Ninja 和 `arm-none-eabi-gcc` 交叉编译 C11。日常开发默认用 Debug，`cmake-build-debug` 与 `.clangd` 的编译数据库路径一致。验证部署性能或体积时另建 Release 目录。

```sh
cmake -S . -B cmake-build-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-debug

cmake -S . -B build/release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/release
```

产物为构建目录中的 `.elf`、`.hex`、`.bin`。Debug 定义 `ESC_DEBUG` 并使用 `-Og`，Release 和 RelWithDebInfo 使用 `-Ofast`，MinSizeRel 使用 `-Os`。涉及优化、浮点或时序的改动应核对实际部署配置。

## 分层与通信

- `Hardware/` 放 MCU 启动、HAL、CMSIS、FreeRTOS 移植和链接脚本。[Bsp](Bsp/bsp.md) 封装片上外设，新接口沿用 `XXXRegister()` 或 `XXXInit()`。
- [Modules](Modules/module.md) 提供驱动和通用功能。沿用配置结构体初始化实例，后续操作传实例指针。
- [UserApp](UserApp/application.md) 组织应用。`UserApp/components/` 放可复用子系统。`UserApp/robot/<type>/` 的 `robot.cmake` 选择组件和源码，`robot.h` 定义实例和接口，`robot.c` 实现 `RobotInit()` 和 `RobotTask()`，`robot_config.h` 集中管理硬件参数、CAN ID 和 PID 配置。

组件在自己的头文件中定义 `*_Init_Config_s`，机器人层在 `robot_config.h` 中填写参数，由 `RobotInit()` 传给组件。实例只保存运行期需要的值。确需长期引用只读配置时，确认其生命周期覆盖所有使用者，不保留临时配置的地址。

遵循 [APP 层应用编写指引](UserApp/APP层应用编写指引.md)。**并列组件不得相互包含头文件或用共享全局变量传递消息。** 默认由 `robot.c` 持有实例，按调用顺序通过公开接口传递命令和反馈。需要按话题分发最新状态时，可选用 [message_center](Modules/message_center/message_center.md)。

- 选用消息中心时，`PubRegister` 和 `SubRegister` 使用相同的话题名和消息类型，长度传 `sizeof`，须能用 `uint8_t` 表示。话题名须短于 32 字节。按 [头文件](Modules/message_center/message_center.h) 规划最多 12 个话题，注册函数未强制检查总数。
- `PubPushMessage` 向各订阅者推送。当前队列深度为 1，新消息会覆盖未读旧消息。`SubGetMessage` 返回 1 才有新值，返回 0 时不能把旧数据当作新反馈。
- 跨板 CAN 通信核对两端的 ID、载荷布局及总线负载。CAN 通信结构体使用 `#pragma pack(1)`，定义后立即用 `#pragma pack()` 恢复对齐。

## 命名与格式

遵循 [.clang-format](.clang-format) 的 Microsoft 基础风格和 [.clangd](.clangd) 的命名检查。函数、结构体和枚举用 `CamelCase`，变量和成员用 `lower_case`，常量用 `kCamelCase`。沿用 `XXXInstance`、`XXX_t`、`XXX_Init_Config_s` 等项目类型后缀。头文件优先用 `#pragma once`。

## 动手前，找一个能区分对错的例子

- 替换项目指引或配置前，核对旧文件中独有的约束。保留仍有效的规则，说明移除或更改的内容及原因。
- 新功能先找一个真实用法，沿用项目里相近的做法。加接口、依赖或配置前，先看现有机制缺哪项能力。
- 修 Bug 时尽量先复现，沿实际调用链找出结果第一次偏离预期的位置。优先修正那里的规则。一次检验一个猜想，失败就撤掉自己为它加的试验代码，再根据证据调整方向。
- 纯重构先确认要保持的行为，包括错误返回、调用顺序和副作用。发现旧缺陷单独指出，别借重构改变行为。
- 只要求审查时不改文件。按影响列出位置、触发条件、后果和最小修正。没有实质问题可以直说。

## 判断哪些代码值得保留

**删掉这层，复杂性去了哪里？** 如果调用者得自己记住单位换算、资源释放或执行顺序，保留封装，哪怕只有一个调用者。纯转发且没有承担接口约定时可以内联。合并相似代码前，想一个需要改其中一处的需求。如果另一处应当保持不动，就让它们分开。

**这个状态记住了什么？** 能从同一份稳定输入直接得到的值，通常无需另存标志。若两个时刻输入相同、正确动作却因历史不同而不同，就需要保留这段历史。查清谁写、谁读、何时复位，再合并或删除。

**这个判断拦住哪条失败路径？** 新增前找出可达的失败，删除前确认谁已保证条件成立、保证何时失效。看调用方和测试，别凭变量名猜输入范围。初始化失败仍能进入主循环时，不能直接删掉运行期检查。需要修复时，先让初始化失败进入明确的故障处理路径。保留对外部输入、运行期故障和物理限位的必要检查。

**这段代码让读者少猜了什么？** 用项目现有名称和明确的单位。用局部变量写清中间含义，别为少几行压成嵌套表达式。注释留给原因、边界和容易被破坏的约定，删掉本次引入的逐行复述。

## 涉及时序或硬件时

核对实际编译目标、任务与中断、数据所有权。按时间顺序看一遍正常、失败和恢复路径。相同调用处在不同阶段可能承担不同职责，例如 DMA 接收前后各一次的缓存维护。区分本周期无需更新、更新失败和数据已过期。不要靠任意延时、重试或放宽阈值掩盖原因。

- 修改 RTOS 任务前，在 [UserApp/os_task.c](UserApp/os_task.c) 的 `OSTaskInit()` 中核对 motor、daemon、robot 的优先级、栈和调度。在关中断区间避免依赖中断或系统节拍的等待。现有 DWT 计时覆盖任务函数执行时间。核对实际周期时测量相邻两次任务开始的时间差。
- 初始化失败要报告并进入安全状态。固定的生成接口（如 CubeAI 初始化成功后的描述符）无需每周期重复检查。推理失败、非有限输出、反馈超时、执行器限位和机构奇异点等运行期风险交给统一的安全处理路径。
- 修改 H723 的 UART、SPI 等 DMA 通路时先核对实际缓冲区的内存属性和所有权。DMA 持有期间 CPU 不得改写或复用缓冲区。DMA 可访问的非缓存区可省去缓存维护。可缓存 RAM 按地址维护，禁止每帧刷新整个 D-Cache。
  - 发送时，整帧写完后、启动 DMA 前，对实际发送范围执行 Clean。若 BSP 已处理，上层不重复操作。
  - 接收缓冲区须 32 字节对齐并独占缓存行。交给 DMA 前和完成后 CPU 读取前各执行一次 Invalidate，不可用 Clean 替代。

## 交付前

- 对照原始需求看本次差异。保护用户已有改动，只清理本次造成的冗余和明确要求整理的范围。现有实现已满足需求时，给出证据即可。
- 选能发现这次改错的最小验证。修 Bug 用同一用例确认改前失败、改后通过，再检查一个最容易被误伤的相邻情况。重构前后对照相同用例。期望值取自规格、独立算例或可信记录，避免照抄被测算法或放宽断言。
- 只报告证据支持的结论。区分静态阅读、编译、测试、仿真和实测。说明影响结果的假设和未验证项。

## 提交与 PR

日常开发从最新的 `dev` 创建分支，机器人和功能 PR 默认合入 `dev`。`master` 用于稳定版本。同步共享开发分支时，先 `git fetch origin`，再在开发分支上 `git merge origin/dev`。不要变基后强推共享历史。

按 [PR 协作指南](PR_CI使用说明.md) 第 3.2、3.3 节操作。核对目标分支，只提交本次任务相关文件，排除构建产物、IDE 缓存和临时文件。本机专用忽略项写入 `.git/info/exclude`，团队通用规则才写入 `.gitignore`。

提交和 PR 标题采用 `<type>: <简要说明>`，例如 `docs: 更新构建指引`，不用方括号前缀。必要时在提交正文说明原因或兼容性影响。

PR 描述包含 **修改内容**（改了什么及原因）、**影响范围**（机器人、模块或硬件）、**验证情况**（构建目标、编译警告及实机测试）。明确列出未执行的检查。合并前核对差异、冲突、必要检查和阻塞审查意见。

[分层审查](.github/workflows/assign-layer-reviewers.yml) 在非草稿 PR 的[信号任务](.github/workflows/pr-review-signal.yml)成功后，由默认分支工作流按改动路径分配标签和审查人。[后台同步](.github/workflows/auto-pull.yml) 仅在推送分支匹配 `AUTO_PULL_BRANCH` 或 `AUTO_PULL_EXTRA_BRANCH` 时更新同名本地分支引用，不会把 `dev` 合入当前分支。[固件构建](.github/workflows/build.yml) 检查两个底盘配置，其他目标仍须单独验证。配置见 [CI 说明](.github/CI_SETUP.md)。
