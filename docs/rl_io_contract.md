# RL I/O Contract v2

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

更新日期：2026-12-06。本版作为**唯一现行 RL I/O 规范**，记录模型输入观测、输出联合动作及预瞄分工边界；奖励与算法见 [奖励设计 v1](rl_reward_design.md)，实现与训练配置见 [完整 HRL 首版实现与训练总方案](rl_training_implementation_spec.md)，总架构与轨迹估计/预瞄细节见 [敌方位置估计、RL 观测升级与云台粗指向预瞄设计方案](gimbal_cue_and_track_estimator_design_20261206.md)。

---

## 1. 观测输入

模型输入来自 A（裁判）、B（导航）、C（自瞄），采用 **10 Hz** 节拍取样的最近 **5 帧**历史窗口，并在两层入口拼接当前活动 `Goal` 三字段 one-hot。不引入未在本文定义的仿真隐藏真值。

- **已移除的旧废槽**：不再保留 310 字节 `sentry_ref` 中并不存在的 `phase`、`fortress_allowance` 与 5 个 `*_rfid` 空槽，也不采用已撤回的固定缩放常数。

### A：裁判与统一敌方轨迹估计器输出

1. **自身与全局战局**：
   - `t_match_s`、`phase_remain_s`、`remain_hp`、`max_hp`、`bullet_17_remain`、`remaining_gold_coin`、`alive`；
   - `current_state`（1/2/3）、`posture_strengthened`、`posture_remain_s`、`out_of_combat`、`team_allowance_left`、`exchanged_bullet_times`、`exchanged_blood_times`、`purchase_pending`、`faction`；
   - `self_weapon_heat_known`、`self_17mm_heat_ratio`（直走 `sentry_ref → /referee/state`；`referee_alive && fresh && self_shooter_barrel_heat_limit > 0` 判有效，比值允许 `> 1` 不裁剪）；
   - `ally_control_degree`、`enemy_control_degree`、`total_damage_ally`、`total_damage_enemy`；
   - 己方/敌方前哨：`known`、`hp`、`alive`、`control`（0/1/2）；
   - 场上状态：`supply_zone_active`、`small_energy_state`、`big_energy_state`、`own_highland_gain`、`dist_home`（仅在 `pose_known && dist_home >= 0` 时有效）、`dist_nearest_enemy`（合并 `FRESH/COASTING` 敌方与视觉目标）。
2. **队友 3 槽（1、3、4 号，服务 `ALLY_SUPPORT` 协同 Goal）**：
   - 协议约定：无效/未收到定位时电控填 **IEEE 754 `NaN`**；
   - 每槽输入：`position_known`、`hp`、相对己方坐标 `dx_map, dy_map`。
3. **敌方 4 槽（1、3、4、7 号，经全系统共用 `RobotTrackEstimator` 2D CV-KF）**：
   - 协议约定：敌方雷达不可见/无有效定位时电控填 **IEEE 754 `NaN`**；属性未知沿用 `65535`（HP/弹量）/ `255`（状态/姿态）哨兵。
   - **三段四态轨迹估计**：
     - `FRESH`（当前帧雷达有效或自瞄视觉锁定）：输出滤波 `(dx, dy, vx, vy)`、`visible=1`、`track_state=FRESH`、`age_s=0`；
     - `COASTING`（丢失 `0 < age_s <= 1.5 s`）：阻尼外推 `(dx, dy, vx, vy)`（位置裁剪至 `[0,28]×[0,15]`）、`visible=0`、`track_state=COASTING`、`age_s`；
     - `MEMORY`（丢失 `1.5 s < age_s <= 15.0 s`）：停止外推、定格 `1.5 s` 末位置、`vx=vy=0`、`visible=0`、`track_state=MEMORY`、`age_s`（**仅作 RL 长时战术记忆，不进可打名单与预瞄**）；
     - `LOST`（`age_s > 15.0 s`、未初始化或阵亡）：`known=0`，清空速率与协方差。
   - **随槽敌方战斗属性**：`enemy_hp`、`enemy_bullet_17_remain`、`enemy_major_status`、关键攻防 Buff（回血/冷却/防御/负防/攻击增益）与全局 `enemy_sentry_posture`。

### B：导航与机构状态

- `pose_known`、`self_x`、`self_y`（来自 B 发布的 `decision` 系 `/sentry_pose`；`/sentry_pose` 的虚拟 `yaw` 不代表云台物理朝向，不用于旋转控制）；
- `region`、`nav_state`（0 idle / 1 running / 2 success / 3 failure）；
- `navigation_phase`（0 IDLE / 1 NORMAL / 2 TUNNEL 过洞 / 3 OPERATOR 人工接管，来自 `/navigation_executor/phase`）；
- `fold_state`（0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开，来自 `/fold_state`）；
- 策略节奏统计：`action_age_s`、`switch_count_5s`。

### C：自瞄视觉跟踪

- 最多 **5 个**来自同机自瞄 `TrackSet` 的实时视觉跟踪目标（`aim_count` + `aim_0..4`），每槽含：
  - `tracking`、`robot_id`（官方红蓝 ID：`101/103/104/107` 或 `1/3/4/7`）、`distance_m`、`bearing_gimbal`（统一定义为**相对云台光轴前向 `0`、左正右负 `atan2(-x, y)`**）；
- 帧龄指标：`ref_age_ms`、`radar_age_ms`、`radar_state`、`aim_age_ms`（仅作局部新鲜度门限；`aim_age > 300 ms` 时清空视觉槽位并同步刷新可打名单与 `dist_nearest_enemy`）。

来源消息定义见 [RefereeState.msg](../src/rm2027_interfaces/msg/RefereeState.msg) 与 [RefereeResult.msg](../src/rm2027_interfaces/msg/RefereeResult.msg)。`referee_alive` 作为比赛/有效性与安全优先级门控条件处理。

---

## 2. RL 输出与云台预瞄职责划分

RL 一次推理输出完整的 A/B/C 联合动作（18 个 `int32`），现有长期客户端负责分配 `request_id` 与发送：

- **A（采购与姿态）**：`ammo_mode`（NONE / REMOTE_AMMO / LOCAL_AMMO）、`local_ammo_units`（`ammo_amount = 10 * units`）、`heal_mode`（NONE / REMOTE_HP）、`posture`（0 NONE、1..6 基础/强化姿态）；
- **B（导航路线）**：`nav_mode`（SUBMIT_ROUTE / CANCEL）、`target_point_id`、`route_length`（0..4）、`route_point_ids[0..4]`（Goal 只约束最终点 `target_point_id`，途经点来自所有合法离散点）；
- **C（离散战斗意图）**：
  - `target_type`：**`0` NONE / `1` 敌方地面机器人 / `2` 前哨（`0` 己侧、`1` 敌侧）**；
  - `target_id`：`target_type=1` 选处于 `FRESH / COASTING / 视觉锁定` 中的合法机器人 ID；`target_type=2` 选敌方控制中的前哨；
  - `fire`：开火许可（仍受优先级 1 硬撤火门控：非赛/阵亡/过洞/折叠必为 `false`）；
  - `free_fire`：当 `allowed_targets` 为空且满足基本开火前提时允许 RL 选择 `free_fire = 1` 交由自瞄警戒反击。

### 关键设计边界：RL 不直接输出云台欧拉角

- **RL 只输出上述离散战斗目标**，不增设连续 `yaw/pitch` 动作头；
- 当 RL 选定视野外 `FRESH/COASTING` 机器人或前哨（`target_type=2`）后，决策确定性模块 `GimbalCueSolver` 计算目标 AHRS 绝对角并经高频 `aim_cue` 下发至本地自瞄；
- 本地自瞄以 `target_euler` 驱动云台平滑预瞄（`CUE_SLEW`）、到位保持 1.0 s + ±15° 扫视（`CUE_HOLD_AND_SCAN`），视觉捕获后 5 ms 内无缝切回精瞄；到达固定点前哨后并用 `±25°` 角度窗区分己/敌侧前哨。
