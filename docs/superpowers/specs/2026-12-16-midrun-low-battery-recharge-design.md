# 巡检途中模拟电量不足、记录进度、自动充电后继续巡检 设计

日期：2026-12-16  
状态：设计定稿，实施中  
范围：`ros2_demo_go2_patrol` 的配置、巡检客户端、事件/结果报告、监控、配置摘要、测试与 `docs/patrol/patrol.md`。  
不改：Nav2 参数、仿真世界、机器人 profile、脚本入口；真实电量传感器和真实对接不在本次范围。

## 1. 目标

在一条巡检路线中安排一次模拟的“电量不足”事件：巡完指定点位后检测到电量低于阈值，先把当前巡检记录
和进度写入结果目录，再自动返回充电点模拟充电，充满后从下一个未完成点位继续巡检，已巡检点位不重复。

## 2. 已和用户确认的决定

| 事项 | 决定 |
|---|---|
| 触发方式 | 配置指定触发点，只触发一次 |
| 默认触发点 | `machine_nc_left`（去程第 4 个点）之后 |
| 模拟电量 | 触发时电量 15%，阈值 20%，复用 `charging.duration_s=10 s` 分 5 步充到 100% |
| 进度落盘 | 写 `progress.json` 检查点 + `records.jsonl` 事件；`summary.json` 增加中途充电记录 |
| 充电后继续 | 从充电点直接去下一个未完成点位，按原顺序跑完剩余点位；最后仍按现有流程返回充电点充电 |

## 3. 配置

`src/ros2_demo_go2_patrol/config/go2_factory_20x15.yaml` 新增可选小节：

```yaml
# 中途模拟电量不足：巡完这个点位后触发一次：记录进度 → 返回充电点模拟充电 → 从下一点继续巡检
low_battery:
  after_waypoint: machine_nc_left
  battery_percent: 15.0
  threshold_percent: 20.0
```

`patrol_config.py` 新增 `LowBatteryConfig` dataclass（`after_waypoint: str`、`battery_percent: float`、
`threshold_percent: float`），`PatrolConfig` 增加 `low_battery: LowBatteryConfig | None = None`。
YAML 解析与校验（不合法抛 `WaypointConfigError`）：

- 小节可省略；省略时行为与当前完全一致。
- 未知字段、不是映射、缺字段的值类型不对都报错。
- `after_waypoint` 必须是非空字符串，且在 `waypoints` 中存在；不能是最后一个航点（否则充电后没有剩余点位）。
- `battery_percent`、`threshold_percent` 必须在 0–100，且 `battery_percent < threshold_percent`。
- 配置了 `low_battery` 时必须有 `charging_point`，且 `charging.mode` 必须是 `simulated`
  （手动换电模式无法自动继续巡检，配置阶段直接拒绝）。
- 充电时长和步数沿用现有 `charging.duration_s` 与 5 步：`initial + (100 - initial) * step / 5`。

## 4. 巡检流程与事件

触发点处理完（到点拍照成功，或因导航/拍照失败被跳过）后检查一次电量并触发。事件顺序：

1. `battery_low`：`point` 为触发点，带 `battery_percent`、`threshold_percent`、`simulated: true`，
   客户端日志用 WARN 打印。
2. 写 `progress.json`（临时文件写完后原子替换），发 `progress_saved`，带文件名、已完成数、总数、
   下一个点位名称。
3. `recharge_started`（`point` 为充电点名称，`reason: low_battery`）。
4. 复用 `NavigateToPoseDriver.go_to()` 前往 `charging_point`，照常产生 `navigation_started` /
   `navigation_succeeded` / `navigation_failed` 事件（`point` 为充电点名）。
5. 到达充电点发 `recharge_succeeded`；到不了（重试后仍失败）发 `recharge_failed`。
6. 复用模拟充电事件 `charging_started`、5 条 `charging_progress`、`charging_complete`，中途充电的
   这些事件额外带 `reason: low_battery`，初始电量为 `low_battery.battery_percent`。
7. 充电完成后更新 `progress.json`（`phase: resumed`、电量 100、`resumed_at`），发 `resume_started`
   （带下一个点位名称、序号、剩余点位数），从下一个未完成点继续按原顺序巡检。
8. 全部点位处理完后，仍走现有 `_return_and_charge()`：返回充电点、按 `charging.initial_percent`
   模拟充电；这部分的事件与 summary 结构不变。

把现有 `_return_and_charge()` 里的模拟充电循环抽成可复用的辅助函数，供中途充电和结束充电共用；
结束充电的初始电量仍是 `charging.initial_percent`，中途充电用配置的 `battery_percent`。

## 5. progress.json

触发时写入，充完电继续前再更新一次：

```json
{
  "run_id": "20261216_122342_207507",
  "reason": "low_battery",
  "phase": "recharging",
  "updated_at": "2026-12-16T12:24:31+08:00",
  "triggered_after": "machine_nc_left",
  "battery_percent": 15.0,
  "threshold_percent": 20.0,
  "total": 12,
  "completed": [
    {"name": "machine_ne_right", "status": "succeeded", "photo": "images/machine_ne_right.png"}
  ],
  "remaining": ["machine_nw_right", "..."],
  "next_waypoint": "machine_nw_right",
  "charging_point": "charger"
}
```

- `completed` 按处理顺序列出已处理点位及其状态和照片路径（跳过点位的 `photo` 为 `null`）。
- `remaining` 列出触发点之后的全部点位名称（按原顺序）；`next_waypoint` 是其中第一个。
- 充电完成后只更新 `phase`（`recharging` → `resumed`）、`battery_percent`（100.0）、
  `updated_at` 和一个 `resumed_at` 字段，其余列表不变。
- 写入用同目录 `.tmp` 文件原子替换，写法与 `summary.json` 一致。

## 6. summary.json 与结果表

`summary.json` 增加字段 `recharge`：未配置 `low_battery` 或触发点之前就结束/中断时为 `null`；
触发后为：

```json
"recharge": {
  "reason": "low_battery",
  "triggered_after": "machine_nc_left",
  "battery_percent": 15.0,
  "threshold_percent": 20.0,
  "status": "charged",
  "charging": {"status": "charged", "initial_percent": 15.0, "battery_percent": 100.0, "simulated": true},
  "next_waypoint": "machine_nw_right",
  "progress_file": "progress.json"
}
```

- `status`：`charged`（已回到充电点并充满）、`not_reached`（返航导航失败，带 `reason`）、
  `interrupted`（返航或充电过程中被中断）。
- 原有 `charging` 字段仍只记录任务结束时的返航充电，语义不变。
- 结果表在 `充电：...` 行之前增加一行中途充电摘要：
  - 成功：`中途充电：machine_nc_left 后电量不足（模拟 15% < 20%），已记录进度，返回充电点充满（15% → 100%），从 machine_nw_right 继续巡检`
  - 失败/中断：对应原因。

## 7. 状态与异常处理

- 新增最终状态 `recharge_failed`：中途返航充电点失败或中途充电未完成，剩余点位没有巡检；
  剩余点位列在 `progress.json` 和 `recharge` 的 `remaining` 里，不往 `points` 里伪造跳过记录。
  `02_run_patrol.sh` 照现有方式把非 `succeeded` / `completed_with_skips` 视为非零退出。
- 中途返航或充电过程中 Ctrl-C：沿用现有 `interrupted` 收尾，已写的 `progress.json` 和
  `records.jsonl` 保留，`recharge.status = interrupted`，不再继续剩余点位。
- 触发点本身被跳过：仍在该点处理完后触发（电量检查与点位成败无关）。

## 8. 监控与配置摘要

- `format_event` 为 `battery_low`、`progress_saved`、`recharge_started`、`recharge_succeeded`、
  `recharge_failed`、`resume_started` 增加一行中文格式。
- `MonitorState.update` 收到 `battery_low` 时更新 `battery_percent`；现有充电事件更新逻辑不变。
- `config_summary.py` 打印 `low_battery` 配置；未配置时打印“中途电量不足：未配置”。

## 9. 测试

1. `test_patrol_config.py`：合法配置解析；未知字段、未知点位、最后一个点位、百分比越界、
   `battery_percent >= threshold_percent`、没有充电点、`charging.mode=manual` 时拒绝并给明确原因。
2. `test_factory_points.py` / 默认配置断言：`low_battery.after_waypoint == 'machine_nc_left'`、
   15% / 20%。
3. `test_patrol_client_integration.py`（假 Nav2）：
   - 正常中途充电：事件顺序完整（`photo_saved` → `battery_low` → `progress_saved` →
     `recharge_started` → 导航到充电点 → `recharge_succeeded` → 充电事件 → `resume_started` →
     剩余点位）；每个点只巡检一次；`progress.json` 写入和恢复后的内容；`summary.recharge` 字段；
     结束返航充电仍从 35% 开始；照片齐全。
   - 触发点被跳过时仍触发，`completed` 里该点状态为跳过。
   - 中途返航失败：最终状态 `recharge_failed`，`recharge.status == not_reached`，剩余点位未巡检。
   - 中途充电过程中停止：状态 `interrupted`，`progress.json` 保留。
   - 未配置 `low_battery`：事件顺序和 summary 与现有测试一致，`recharge is None`。
4. `test_monitor.py`：新事件格式化和 `battery_low` 更新电量显示。
5. `test_reporting.py`：`progress.json` 原子写入与结果表中途充电行格式。
6. 文档：`docs/patrol/patrol.md` 更新路线流程、事件示例、结果目录、状态表、配置说明和“改东西时改哪里”。

## 10. 不在本次范围

真实电量检测模型（电量随里程衰减）、真实充电对接、多次中途充电、手动充电模式下自动继续、
修改 Nav2/仿真/机器人配置。
