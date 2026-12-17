# Task Plan: 关卡 09（SLAM 建图）开工前检查 + 详细学习计划

## Goal
核实 ros2-demo 工作空间是否具备开始关卡 09 的条件（文件、构建、测试、分层启动链路），并给出含核心代码阅读路线的关卡 09 详细学习计划。

## Current Phase
Phase 5 — complete

## Phases

### Phase 1: 摸底（只读）— complete
git 状态、文件清单、进程、环境变量。

### Phase 2: 构建与测试 — complete
`colcon build` 0 错误；`colcon test` 4 errors（缺 lint 工具）；补工具后 225 处风格违规。

### Phase 3: 运行冒烟 — complete
分层启动（空世界 + sandbox）、SLAM、遥控、三种存图、一键 SLAM 全部实测；进程清理完毕。

### Phase 4: 并行审查 — complete
- A `level09-readiness`：3 个领域审查完成并已取回（阶段 1 代码包 / bring-up / 导航+文档+仓库）；工具链领域中断，由主控自己补齐。
- B `level09-understand`：中断，无缓存；主控自己读 PDF 第 8–11 章、关卡 09 原文与上游 launch 补齐。
- 未能完成的环节（3 份对抗复核、2 次查漏）：已知局限，已在交付物中说明。

### Phase 5: 汇总输出 — complete
检查报告 + 关卡 09 详细学习计划（含核心代码阅读路线）已在会话中给出。

## 关键结论
- 运行时无阻塞：构建通过、分层启动与一键 SLAM 都跑通、遥控与存图可用。
- 必须先处理：`.gitignore` 的 PDF 忽略路径写错、阶段 1–3 未提交、默认世界是空世界（建不出图）。
- 新发现的本机坑：`turtlebot3_teleop` 在 Jazzy 发 TwistStamped 且强依赖 `TURTLEBOT3_MODEL`，必须改用 `teleop_twist_keyboard`。

## Decisions Made
| Decision | Rationale |
|----------|-----------|
| 只读检查：不改用户源码、不提交、不打 tag | 用户只要求"检查 + 规划" |
| 冒烟用 headless + 不开 RViz | 避免把窗口弹到用户屏幕 |
| lint 工具装到 /tmp 临时目录 | 不动系统 Python |
| 删除含 harness 令牌的 colcon log 目录并恢复软链接 | 避免令牌留在磁盘 |
| 计划在会话中给出，是否落盘到 docs/ 由用户决定 | 拿不准就少做 |

## Errors Encountered
| Error | Attempt | Resolution |
|-------|---------|------------|
| 工具 shell 未加载 ROS 环境 | 1 | 写 /tmp/ros2demo_check/env.zsh 显式 source |
| `PYTHONPATH=` 覆盖 ROS 路径 | 1 | 改为前置追加 |
| `perl alarm + 管道` 挂死留孤儿进程 | 1 | 直接 kill 子进程，改用 check_topics.py |
| colcon 把令牌转储进 log/ | 1 | 删除相关 log 目录并恢复软链接 |
| pytest 留下 .pytest_cache | 1 | 删除，之后加 `-p no:cacheprovider` |
| `headless:=true` 小写导致 launch 崩 | 1 | 必须写 `True`/`False` |
| 两个后台 workflow 在会话结束时被中断 | 1 | 从 journal 取回已完成部分，其余自己补做 |
