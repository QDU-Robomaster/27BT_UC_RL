# RL I/O v2 观测结构与有效性规范

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

更新日期：2026-12-06。本文规定 **RL I/O v2** 观测特征的原值编码规则、单字段缺失与有效性语义、废槽清理与既有问题修正；完整输入输出范围见 [RL I/O Contract v2](rl_io_contract.md)，系统总方案见 [敌方位置估计、RL 观测升级与云台粗指向预瞄设计方案](gimbal_cue_and_track_estimator_design_20261206.md)。

---

## 1. 预处理与缺失值核心原则（已确认）

1. **连续值保留原值和原单位**：不做额外缩放、归一化、标准化或数值裁剪（此前固定尺度常数提案已彻底废除）。模型内部输入统一按 `float64` 处理，以精确保留 `uint32` 级伤害等大整数精度；部署与训练复用同一份版本化 feature manifest 与编码实现。
2. **连续/二值字段缺失约定**：未知时数值填中性占位 `0.0`，并通过显式 `valid/known` 位区分“真实零值”与“缺失”；非有限数（`NaN / ±Inf`）一律判无效并拦在编码边界之外。
3. **枚举字段缺失约定**：按显式完整词表作 one-hot 编码，包含独立的 `UNKNOWN` 类别。
4. **多帧窗口与元数据隔离**：最近 5 帧按 10 Hz 节拍取样，从旧到新展开后拼接当前 `Goal` 三字段 one-hot；`seq`、`stamp_ms` 等元数据仅用于时序检查与去重，不进入模型特征。

---

## 2. RL I/O v2 相对旧版的结构重构

1. **彻底移除 7 个协议不存在的废槽**：删除原序列化中的 `phase`、`fortress_allowance` 以及 5 个 `*_rfid`（`supply/own_outpost/enemy_outpost/base/fortress_rfid`）空槽。
2. **敌方 4 槽升级（统一三段 CV-KF + 随槽战斗属性）**：
   - 依赖电控 `NaN` 不可见约定，经全系统共用 `RobotTrackEstimator` 输出每槽滤波相对位置与速率 `(dx_map, dy_map, vx_map, vy_map)`、`visible`（实测 1 / 推算 0）、`track_state`（`FRESH / COASTING / MEMORY / LOST`）及 `age_s`；
   - 接入 `/referee/state` 已有敌方属性：`enemy_hp`（`65535` 转 unknown）、`enemy_bullet_17_remain`（`65535` 转 unknown）、`enemy_major_status`（`255` 转 unknown）、关键攻防 Buff，以及全局 `enemy_sentry_posture`（`255` 转 unknown）。
3. **队友 3 槽解封**：依赖电控 `NaN` 无效约定，恢复 `mate_{1,3,4}_position_known` 与相对坐标 `(dx_map, dy_map)`，保持位置有效位与队友 `hp` 有效位相互独立，激活 `ALLY_SUPPORT` 协同 Goal。
4. **执行器核心状态接入**：
   - 正式将 B 侧 `navigation_phase`（0 空闲 / 1 普通 / 2 过洞 / 3 人工）与机构 `fold_state`（0..4）序列化入模型观测，使策略显式感知过洞与折叠约束。
5. **17mm 枪口热量正式解封**：
   - 直接消费 `sentry_ref → /referee/state` 下行字段（不绕行自瞄）；
   - `self_weapon_heat_known` 在 `referee_alive && fresh && self_shooter_barrel_heat_limit > 0` 时置 `1`；
   - `self_17mm_heat_ratio = self_17mm_barrel_heat / self_shooter_barrel_heat_limit`，保留大于 `1.0` 的超限比值不裁剪。
6. **自瞄视觉槽修正**：
   - 最多 5 个视觉跟踪槽（来自同机自瞄 `TrackSet`），将原混乱命名 `aim_*_bearing_camera` 统一更正为 `aim_*_bearing_gimbal`：定义为**相对云台光轴前向 `0`、左正右负的水平偏角 `atan2(-x, y)`**。

---

## 3. 已明确修复的旧编码与有效性缺陷

1. **`dist_home` `-1.0` 哨兵泄漏修复**：点表无 home 点或计算缺失时默认值 `-1.0` 不再只依赖 `pose_known`；必须同时校验 `pose_known && std::isfinite(dist_home) && dist_home >= 0` 方可将距离与有效位 `1` 喂给网络。
2. **`aim_age > 300ms` 陈旧联动修复**：视觉自瞄超时陈旧时，仅清空 `aim_count` 与 `aim_0..4` 视觉槽，不再无条件抹除 `dist_nearest_enemy`（`dist_nearest_enemy` 改为合并有效 `FRESH/COASTING` 敌方与有效视觉目标共同计算）；同时从决策掩码 `allowed_targets` 同步剔除仅靠过期视觉维持、无 `FRESH/COASTING` 支撑的目标，消除 Python Worker 与 C++ Guard 之间的掩码脱节。
3. **有效位依赖表（RL I/O v2）**：

| 字段组 | 伴随有效位 / 判定准则 | 缺失时网络占位语义 |
|---|---|---|
| 自身位姿与归巢距 | `pose_known`；`dist_home` 需额外 `>= 0` | 坐标/距离置 `0.0`，有效位 `0` |
| 队友 1/3/4 相对位置 | `mate_*_position_known`（来自 `NaN` 判定） | `(dx, dy)` 置 `0.0`，不代表队友阵亡 |
| 敌方 1/3/4/7 三段轨迹 | `track_state`（`LOST` 为无效）+ `visible` + `age_s` | `LOST` 时位置与速度全 `0.0` |
| 敌方 HP/弹量/状态 | 识别 `65535` / `255` 哨兵 | 连续槽置 `0.0` + 未知位 `0`；枚举取 `UNKNOWN` |
| 两侧前哨控制/HP | `own_outpost_known` / `enemy_outpost_known` | 未知时 HP 置 `0.0`，控制取 `UNKNOWN` |
| 17mm 枪口热量 | `self_weapon_heat_known`（`limit > 0`） | `self_17mm_heat_ratio` 置 `0.0`，有效位 `0` |
| 自瞄视觉 5 槽 | 各自槽位 `tracking` 且 `aim_age <= 300ms` | 距/角置 `0.0`，`id` 为无目标哨兵 |

---

## 4. 奖励边界与实施验收要点

- **奖励边界**：奖励定义维持 [奖励设计 v1](rl_reward_design.md)（正式赛果 ±1/0 + 两侧前哨控制势差），不将枪口热量、`fire=true`、C 回执或伤害统计加入奖励函数；过热/过洞/非赛安全约束由确定性门控与策略观测共同保障。
- **验收**：v2 训练/评估须覆盖红蓝换边、三段卡尔曼位置有效性与未知屏蔽一致性、过洞 `navigation_phase=2` 禁火、以及与 `v2` schema hash 严格绑定（禁止混用旧版模型或样本）。
