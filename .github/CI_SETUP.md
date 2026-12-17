# CI 配置说明

本仓库的 GitHub Actions 工作流分工如下。

- `build.yml` 在 GitHub 托管的 Windows 环境交叉编译两套 Debug 配置。
- `pr-review-signal.yml` 接收 PR 事件，不申请令牌权限。
- `assign-layer-reviewers.yml` 在默认分支上根据改动路径更新标签和审查请求。
- `auto-pull.yml`：指定分支发生 push 后，由 Windows 自托管 Runner 在后台获取远程提交，并仅将对应本地分支引用安全地快进。

## 1. 配置审查人

先在默认分支部署分配工作流。非草稿 PR 的 `PR review signal` 成功后，GitHub 通过 `workflow_run` 启动默认分支上的 `Assign layer reviewers`。后者只申请 `pull-requests: write`，用 GitHub API 核对来源仓库、分支、提交和 PR 状态，再读取文件清单。两步均不检出代码，不下载构建产物或缓存。

Fork 和 Dependabot PR 也可参与。外部贡献者可能需要维护者批准首次运行。事件未关联 PR 时，只处理能按来源和提交唯一匹配的开放 PR。合并冲突期间 GitHub 不触发 `pull_request`，解决冲突并推送后再分配。若信号缺失或无法唯一匹配，请手动分配。

只维护下表配置的审查人和四个 `area:` 标签。仅在时间线显示最近一次邀请来自 `github-actions[bot]` 时撤回不再适用的待审请求。保留人工邀请和已提交的评审。多个流程共用该机器人账号时，请避免让其他流程管理同一批审查人。

在 GitHub 仓库的 **Settings → Secrets and variables → Actions → Variables** 中添加以下仓库变量。多人或多个团队使用英文逗号分隔；未使用的变量可以留空。

| 变量 | 值的格式 | 示例 |
| --- | --- | --- |
| `BSP_REVIEWERS` | GitHub 用户名 | `alice,bob` |
| `BSP_TEAM_REVIEWERS` | 组织内 team slug | `bsp-maintainers` |
| `MODULES_REVIEWERS` | GitHub 用户名 | `carol` |
| `MODULES_TEAM_REVIEWERS` | 组织内 team slug | `module-maintainers` |
| `USERAPP_REVIEWERS` | GitHub 用户名 | `dave` |
| `USERAPP_TEAM_REVIEWERS` | 组织内 team slug | `app-maintainers` |
| `OTHER_REVIEWERS` | 其他所有路径的 GitHub 用户名 | `alice,bob` |
| `OTHER_TEAM_REVIEWERS` | 其他所有路径的 team slug | `repository-maintainers` |

团队审查只适用于 GitHub Organization 拥有的仓库。个人账号仓库请使用个人审查人变量。PR 作者本人会被自动排除。

`OTHER_REVIEWERS` 覆盖所有不在 `Bsp/**`、`Modules/**`、`UserApp/**` 下的改动，例如根目录文件、`CMakeLists.txt`、`Hardware/**` 和 `Utils/**`。如果一个 PR 同时修改层级目录和其他路径，会同时请求两类审查人。

如果审查必须通过才能合并，还需要在 **Settings → Branches/Rulesets** 中为目标分支启用 “Require a pull request before merging” 和 “Require approvals”。

## 2. 配置后台分支同步

1. 在目标 Windows 机器上安装 GitHub Actions self-hosted Runner。
2. 为 Runner 添加 `auto-pull` 标签，并将其作为该仓库的专用 Runner。
3. 确保 Runner 服务账号能够访问目标仓库目录及 GitHub 远程仓库。
4. 添加仓库变量：
   - `AUTO_PULL_BRANCH` 填 `master`，保留稳定分支的自动更新。
   - `AUTO_PULL_EXTRA_BRANCH` 填 `dev`，额外同步集成分支。每个变量只填一个分支名，不加 `origin/`，不使用逗号拼接。
   - `AUTO_PULL_PATH`：本机仓库绝对路径，例如 `D:\github`。

两个分支独立更新。推送到 `dev` 时只同步本地 `dev`，推送到 `master` 时只同步本地 `master`。保留 `AUTO_PULL_BRANCH=master` 可兼容仅识别该变量的旧版工作流。

工作流检查目标仓库的 `origin` 是否匹配当前 GitHub 仓库名。仓库更名后，即使旧地址可重定向，名称校验也可能失败。工作流仅创建或快进与本次推送同名的本地分支引用，保留当前工作区和暂存区。

以下情况任务会安全停止：

- 目标分支正在任意 Git worktree 中被签出；
- 本地目标分支与其远端分支已经分叉；
- 远程地址、目标目录或分支配置不匹配；
- 有其他 Git 操作与引用更新并发发生。

共享开发分支仍需手动同步 `dev`。在开发分支执行 `git fetch origin` 和 `git merge origin/dev`，详见 [PR 协作指南](../PR_CI使用说明.md)。

> 安全提示：自托管 Runner 应仅用于受信任的仓库和分支。不要允许不受信任的工作流在存有敏感资料的个人机器上执行。

## 3. 自动编译

`build.yml` 对目标为 `dev` 或 `master` 的 PR（含草稿）及这两个分支的推送运行。PR 构建检查合并后的代码。工作流使用只读权限，校验 Arm GNU Toolchain 14.3.Rel1 压缩包的 SHA-256 后安装。

| 检查 | ROBOT_TYPE | BOARD_TYPE |
| --- | --- | --- |
| Debug (stm32-f4) | `sentry_omni_chassis` | 由项目配置选定 |
| Debug (stm32-h7) | `infantry_wheel_legged_sjtu` | `CHASSIS_BOARD` |

修改覆盖范围时更新 `build.yml` 的矩阵。每项检查都要求配置、编译和链接成功，并生成非空的 ELF、HEX 和 BIN。警告保留在日志中。其他机器人、其他板型、Release 和实机行为需另行验证。

本地复现时使用独立构建目录，避免 CMake 沿用其他目标的缓存。

```sh
cmake -S . -B build/f4 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DROBOT_TYPE=sentry_omni_chassis
cmake --build build/f4
cmake -S . -B build/h7 -G Ninja -DCMAKE_BUILD_TYPE=Debug -DROBOT_TYPE=infantry_wheel_legged_sjtu -DBOARD_TYPE=CHASSIS_BOARD
cmake --build build/h7
```
