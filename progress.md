# Progress: 关卡 09 开工前检查 + 学习计划

## Session 1 — 2026-12-07

### 15:00 摸底（Phase 1）— 完成
- git 状态、文件清单、进程检查、环境变量检查。
- 结果：无仿真在跑；阶段 1–3 改动全部未提交；`demo_world`、`tb3_dataflow.md` 缺失；`tb3_gazebo.launch.py` 与 `maps/` 已在 12-07 建立。
- 发现：工具 shell 未加载 ROS 环境变量（见 task_plan.md Errors）。

### 15:07–15:12 构建与测试（Phase 2）— 完成
- `colcon build --symlink-install`：4 包 0 错误。
- `colcon test`：4 errors（缺 flake8 / pydocstyle）。
- 临时目录 lint 复测：pkg_demo 2 failed 1 skipped；ros2_demo_tutorial 2 failed 1 skipped。

### 15:13–15:50 运行冒烟（Phase 3）— 完成
- 分层第 1 层（空世界、sandbox 世界）、SLAM 层、遥控、三种保存方式、一键 SLAM：全部跑通。
- 关键发现：空世界雷达全 inf，建不出图；sandbox 可建图；`tb3_simulation_launch.py` 的 `headless` 必须写 `True` / `False`。
- 清理：launch 进程与子进程全部退出；临时 sdf 已删除。

### 15:33 启动并行审查（Phase 4）— 进行中
- Workflow A `level09-readiness`（任务 wn4of6o50）：Audit → Verify → Critic，9 个 agent。
- Workflow B `level09-understand`（任务 wg738fp0p）：Read → FactCheck → Critic，9 个 agent。

### 副作用清理（15:40–15:45）
- 删除我产生的 5 个 colcon log 目录（`build_2026-12-07_15-07-29`、`test_2026-12-07_15-07-56`、`test_2026-12-07_15-11-54`、`test-result_2026-12-07_15-07-58`、`test-result_2026-12-07_15-11-55`），其中含工具 shell 的环境变量转储（`ANTHROPIC_AUTH_TOKEN`、`CLAUDE_CODE_MESSAGING_TOKEN`、`SSH_AUTH_SOCK`）。
- `log/latest -> latest_build`、`log/latest_build -> build_2026-12-07_14-19-30`，与运行前一致；`latest_test` / `latest_test-result` 运行前不存在，已删除。
- 删除 `src/pkg_demo/.pytest_cache`、`src/ros2_demo_tutorial/.pytest_cache`（我跑 pytest 产生的）。

### Test Results
| 命令 | 结果 |
|---|---|
| `colcon build --symlink-install` | 4 packages finished [3.19s]，0 错误 |
| `colcon test` | 4 tests, 4 errors（lint 工具缺失） |
| pytest（临时 lint 工具）pkg_demo | 2 failed, 1 skipped |
| pytest（临时 lint 工具）ros2_demo_tutorial | 2 failed, 1 skipped |
| 分层启动 + slam_toolbox（headless，空世界 / sandbox） | 通过，日志无 error |
| 一键 SLAM（headless:=True slam:=True） | 9 个生命周期节点全部 active |
| `stop_stack.py` 清理后 | remaining: [] |

### 第二阶段会话（接续）
- 从 workflow journal 取回 3 份已完成的领域审查（阶段 1 代码包 / bring-up / 导航+文档+仓库卫生）。
- 未完成部分由主控补齐：工具链核对（launch 参数、teleop 源码、RViz 配置）、PDF 第 8–11 章与关卡 09 原文、书→本机差异表。
- 新发现：`turtlebot3_teleop` 在 Jazzy 发 TwistStamped（teleop_keyboard.py:144-150）且强依赖 `TURTLEBOT3_MODEL`（:59）→ 必须改用 `teleop_twist_keyboard`。
- 交付：检查报告 + 关卡 09 详细学习计划（含核心代码阅读路线）。

### 留在机器上的临时产物（都在仓库外）
- `/tmp/ros2demo_check/`：env.zsh、check_topics.py、stop_stack.py、各步骤 json / log、测试地图 png/pgm/yaml、pydeps（临时 lint 依赖）。
- `~/.ros/log/2026-12-07-15-*`：ROS launch 自动生成的日志目录（launch 的常规行为）。
