# 敌方位置估计、RL 观测升级与云台粗指向预瞄设计方案

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

> **状态说明（2026-12-06，持续评审基线）**：本文档随决策/自瞄全量冲突评审**逐轮同步更新**，当前仍为 `27BT_UC` 方案设计文档（暂不涉及 BBT），未修改任何源码或运行配置，**不构成修改受保护模块（`src/ros2_libxr`、A/B 执行器及其接口/执行树/运行配置）的施工授权**（受保护约束见 [AGENTS.md](../AGENTS.md)）。需电控团队配合与确认的全部条目已单独汇总至 [电控接口与配合清单](ec_interface_requirements_20261206.md)。

---

## 1. 背景、核心痛点与当前共识进度

结合对 `27BT_UC` 全部源码/文档与 `QDU-Robomaster/bsp-linux-autoaim`（含 `ArmorDetector`、`ArmorTracker`、`Aimer`、`AutoAimTypes`）的只读核对，当前已确认并同步以下基线（仍在逐项核对的议题已明确标出）：

1. **决策网络现状（无 LSTM）**：
   - 首版 HRL（Manager / Worker）采用独立前馈 MLP（`Linear256 → SiLU → Linear256 → SiLU`）+ 5 帧短窗（约 400 ms）+ 显式 `Goal`，见 [HRL 实现设计](hrl_implementation_design.md)、[完整 HRL 首版总方案](rl_training_implementation_spec.md) 与 [hrl_runtime.py](../src/sentry_decide/tools/hrl_runtime.py)。
   - C++ 决策进程仅持比赛门控、补给节拍与当前区域等简单状态（[bt_nodes.hpp](../src/sentry_decide/include/sentry_decide/bt_nodes.hpp)、[types.hpp](../src/sentry_decide/include/sentry_decide/types.hpp)、[main.cpp](../src/sentry_decide/src/main.cpp)），尚未维护敌方轨迹历史估计。
2. **现行代码中的核心死锁与断链（本次冲突审查实锤）**：
   - **坐标与热量防御性封锁**：因现行 310 字节 `sentry_ref`（[referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)、[01 通信约定](communication_design.md)）缺少敌友逐车 `known/visible` 位和首值有效约定（蓝方 [referee_state.cpp](../src/sentry_decide/src/referee_state.cpp#L124-L137) 会把默认 `(0,0)` 镜像为 `(28,15)`），[main.cpp](../src/sentry_decide/src/main.cpp#L293-L298) 与 [policy_contract.py](../src/sentry_decide/tools/policy_contract.py#L96-L98) 强行屏蔽了敌方坐标、队友坐标及已传通到 `/referee/state` 的 17mm 枪口热量。
   - **选敌 & `free_fire` 双重死锁**：[core.cpp](../src/sentry_decide/src/core.cpp#L783-L799) 的 `allowed_targets` 因雷达敌方被锁死而 100% 依赖 `/sentry/aim_targets`（实车暂无发布者，[decision.yaml](../src/sentry_decide/config/decision.yaml#L93) 仍为 `# TO_FILL`）；同时 `allow_free_fire` 要求 `radar_state == kRadarLost`，但 [ports_adapter.cpp](../src/sentry_decide/src/ports_adapter.cpp#L290-L291) 每次收 `/referee/state` 都刷新雷达时间戳，导致正常比赛 `allow_free_fire` 恒为 `false`。
   - **缺失硬撤火保护**：`decision.xml`（[decision.xml](../src/sentry_decide/trees/decision.xml)）将旧 `Standby` 改为空操作的 `PausePolicy`（[bt_nodes.cpp](../src/sentry_decide/src/bt_nodes.cpp#L146-L151)），导致非比赛阶段、自身阵亡、进洞折叠时不会主动向 C 发送停火；同时本地自瞄 `Aimer`（`rm_auto_aim` 运行配置 `sentry.yaml`）默认 `auto_fire: true`，缺少外部 `fire_allowed` 硬门控。
3. **同机部署与职责边界（已确认）**：
   - 决策进程（`sentry_decide`）与本地自瞄进程（`rm_auto_aim`）运行在同一哨兵主机 `q8b` 上。
   - 决策侧设计严格只关心**逻辑话题与桥接协议契约**，不介入底层物理 USB 端口数量与复用细节。

---

## 2. 总体逻辑架构与控制权边界

### 2.1 `q8b` 同机逻辑数据流

```text
  ┌────────────────────────── 电控下位机 ──────────────────────────┐
  │ 1) sentry_ref（310 B 不变：敌/友超1.0s/无效填NaN，热量上限>0）│
  │    （操作手 map_target_x/y 仍保持 (0,0) 表无目标，严禁填 NaN）  │
  │ 2) 虚拟云台正轴由己方朝向对方，红蓝方向相反                    │
  │ 3) robot_game_ref（直连自瞄，与 sentry_ref 互不干扰）          │
  │ 4) ahrs_quaternion / gimbal IMU / camera_sync                  │
  └──────────┬─────────────────────────────┬───────────▲──────────┘
             │ LibXR 串口话题              │           │ target_euler (200Hz)
             ▼                             │           │ + fire_notify
  ┌──────────────────────────┐             │           │
  │ ros2_libxr（串口桥，已修 │             ▼           │
  │ 复 4 项可靠性隐患，不动） │     ┌──────────────────┴──────────┐
  └──────────┬───────────────┘     │ 本地自瞄 rm_auto_aim（仅本地）│
             │ ROS 2 话题          │ ├─ 唯一 target_euler 仲裁出口│
             ▼                     │ ├─ fire_allowed 外部硬门控   │
  ┌──────────────────────────┐     │ ├─ 预瞄到位停1s + ±15°摆扫   │
  │ autoaim_bridge_node      │◀───▶│ └─ 回传 TrackSet 最多5目标  │
  │ (独立127.0.0.1 UDP自瞄桥)│     │    (含当前绝对 gimbal_yaw)  │
  └──────────▲───────────────┘     └─────────────────────────────┘
             │ ROS 2 话题（command/cue/receipt/aim_targets）
             ▼
  ┌──────────────────────────┐
  │ sentry_decide (决策 + C) │
  │ ├─ 统一三段轨迹估计器     │  （FRESH / 1.5s COASTING / 15s MEMORY / LOST）
  │ ├─ RL I/O v2 + 可打名单   │  （全系统共用估计器；Q91 无敌/装配区禁火）
  │ ├─ 三级开火安全门控       │  （硬撤火 / 断联与人工交权 / 正常控制）
  │ ├─ CombatSpinController   │─► /sentry/spin_omega (20Hz) ─► 导航合成 (vx,vy,ω)
  │ ├─ 云台水平预瞄解算       │  （仅 target_yaw，不传 target_pitch）
  │ └─ C: AimCommand + aim_cue│  （低频离散命令与高频预瞄流严格拆分）
  └──────────────────────────┘
```

### 2.2 控制权、底盘旋转与非入侵原则

1. **唯一云台控制出口（已确认）**：所有发往电控的云台控制角（视觉锁定精瞄、水平粗指向预瞄、到位后 ±15° 摆扫，以及云台自主俯仰运动）均汇聚至同机 `rm_auto_aim`，由其作为 `target_euler` 唯一输出端，避免多源互抢云台控制权。
2. **底盘小陀螺与交战自转 $\omega$ 控制（已确认）**：
   - **底盘处于 `ROTOR`（mode = 2）是底盘响应角速度 $\omega$ 自转的前提**：电控仅在 `ROTOR` 模式下执行 $\omega$，处于 `FOLLOW (3)` / `RELAX (0)` / `INDEPENDENT (1)` 时硬件级忽略 $\omega$。
   - **决策确定性自转（`CombatSpinController`）**：零电控/串口桥改动（不新增受击装甲板串口话题）。决策复用现有 `/referee/state`（`out_of_combat`、`injury_total_damage`、`remain_hp`）、`/sentry/aim_targets` 与只读缓存 `/chassis_mode`（无超时，与 B 契约一致），20 Hz 发布 `/sentry/spin_omega`（`std_msgs/msg/Float32`）给导航栈合成 `(vx, vy, ω)` 下发电控；受击只触发底盘高机动自转，**云台预瞄严禁从受击反推方向**。
   - 受击旋转发生在底盘；云台在电控 AHRS 惯性虚拟系闭环，底盘旋转不改变云台虚拟正方向。
3. **非入侵与协议冻结原则**：310 字节 `sentry_ref` 载荷格式、A 裁判执行器、B 导航执行器及电控云台底层 `target_euler` / `fire_notify` 协议均保持不变；本机 UDP 自瞄桥采用独立节点 `autoaim_bridge_node`，不改动已修复的串口桥主程序 `bridge_node.cpp`。

---

## 3. 可见性解封、统一轨迹估计器与 RL 观测升级（RL I/O v2）

### 3.1 `NaN` 不可见与热量直接解封（第 1 项已定）

| 信号源 | 链路与线协议（均不改 310 B 载荷） | 决策侧有效判据 |
|---|---|---|
| **敌方坐标** `enemy_x[4]`, `enemy_y[4]` | 雷达不可见、无有效定位或超 `1.0 s` 未收到新定位时，电控填 **IEEE 754 `NaN`**。蓝方 `28-x, 15-y` 后仍为 `NaN` | `fresh && referee_alive && std::isfinite(x) && std::isfinite(y)` 且在 `[0, 28] × [0, 15]`（带小幅边缘容差） |
| **队友坐标** `heavy_x/y`, `standard_3_x/y`, `standard_4_x/y` | 未收到、定位无效或超 `1.0 s` 未更新时，电控填 **IEEE 754 `NaN`**（操作手 `map_target_x/y` 仍保持 `(0,0)`，严禁填 `NaN`） | 同上（同步解封 [main.cpp](../src/sentry_decide/src/main.cpp#L294-L295)，复活 HRL `ALLY_SUPPORT` 协同 Goal） |
| **17mm 枪口热量** `self_17mm_barrel_heat`, `self_shooter_barrel_heat_limit` | 直接由电控经 `sentry_ref` → `ros2_libxr` → `/referee/state` 送达决策（不绕行自瞄）。未收到首包上限前保持 `limit = 0` | `fresh && referee_alive && limit > 0` → 置 `self_weapon_heat_known = true`，比值 `heat / limit` 不裁剪（保留 `> 1` 超限语义） |

### 3.2 统一四态三段轨迹估计器（`RobotTrackEstimator`）

全系统（**可打名单 `allowed_targets`、云台预瞄、RL 观测网络与仿真环境**）共用同一份 `RobotTrackEstimator` 实现，消除 `1.5s ~ 2.5s` 状态空白并保证零 sim-to-real 偏差：

- **独立 2D CV 卡尔曼滤波**：为敌方 4 个地面槽位（`1/3/4/7` 为角色号）维护 `decision` 系状态 $\mathbf{x}_k = [x,\; y,\; v_x,\; v_y]^\top$ 与协方差 $P_k$，融合**有效雷达坐标**与**自瞄回传视觉跟踪位姿**（`TrackSet` 携带当前云台绝对偏航角 `gimbal_yaw` 与目标距离/相对偏角 `bearing_gimbal`，经 $x_t = x_s + d\cos(\psi_{\text{gimbal}} + \text{bearing})$、$y_t = y_s + d\sin(\psi_{\text{gimbal}} + \text{bearing})$ 变换至 `decision` 场地系）。
- **四态生命周期（无空窗）**：

| 状态 | 触发与持续区间 | 滤波与更新规则 | 进 `allowed_targets` 与预瞄？ | 喂给 RL（v2）？ |
|---|---|---|---|---|
| **1. `FRESH`** | 当前帧雷达坐标有限有效，或自瞄视觉正稳定锁定（`tracking == true`） | 执行 KF 量测更新；置 `visible = 1`、`age_s = 0` | **是** | **是**（滤波 `[x, y, vx, vy]`、`visible=1`、`track_state=FRESH`、`age_s=0`） |
| **2. `COASTING`** | 量测丢失 **`0 < age <= 1.5 s`** | 按 $\Delta t$ 递推预测并对速度施加指数阻尼 $\mathbf{v} \leftarrow \mathbf{v} e^{-\Delta t/\tau}$，位置裁剪到 `[0,28]×[0,15]`；`visible = 0` | **是**（刚进遮挡瞬间不断锁，支持短暂架枪预瞄） | **是**（外推 `[x, y, vx, vy]`、`visible=0`、`track_state=COASTING`、`age_s`） |
| **3. `MEMORY`** | 丢失 **`1.5 s < age <= 15.0 s`** | 停止位置外推与预测，位置定格在 `1.5 s` 末合法坐标、速度清零；`visible = 0` | **否**（严禁对老位置转枪预瞄） | **是**（定格相对位置、`vx=vy=0`、`visible=0`、`track_state=MEMORY`、`age_s` 做长时战术记忆） |
| **4. `LOST`** | 丢失 **`age > 15.0 s`**、或未初始化、或**判定阵亡** | 清空协方差与速度；坐标与状态回归中性占位 | **否** | 清空（`known=0`） |

- **阵亡清零健壮性修正**：优先依据 `enemy_major_status[i] == 1`（重构状态/阵亡，且不为未知值 `255`）重置为 `LOST`；仅当 `major_status` 未知（`255`）且明确确认 `enemy_hp` 非未知哨兵时，方可使用 HP 归零兜底，防止未知填 `0` 误杀正常轨迹。
- **时序模型接口预留**：抽象为统一估计器接口，后续如有必要可在外推器内部平滑引入或替换为 GRU/LSTM，而不改变下游契约。

### 3.3 RL 观测（RL I/O v2）、调度与动作升级（第 4 项已全部闭环）

1. **观测表精简与补齐（不改 310 B `sentry_ref`）**：
   - **删除 7 个不存在的废槽**：清理 `observation_schema.json` / `observation_wire` 中 310 字节协议并不提供的 `phase`、`fortress_allowance` 与 5 个 `*_rfid` 空槽；
   - **升级敌方与自用核心字段**：敌方 4 槽升级为第 3.2 节三段轨迹估计输出（滤波位置 `dx, dy`、速度 `vx, vy`、`visible`、`track_state`、`age_s`）；同步解封队友 3 槽坐标（激活 `ALLY_SUPPORT`）及 17mm 枪口热量占比（`self_weapon_heat_known` / `self_17mm_heat_ratio`）；
   - **接入现成已传通的战斗与执行器状态**：将已传至 `/referee/state` 和 B 话题的高价值状态纳入 RL I/O v2——敌方 4 车 `enemy_hp`、`enemy_bullet_17_remain`、`enemy_major_status`、关键攻防 Buff、`enemy_sentry_posture`，以及 B 侧 `navigation_phase`（空闲/普通/过洞/人工）与 `fold_state`（折叠/展开状态）。
2. **消除 Goal 提前完成空窗**：
   - 修正 `GoalScheduler`（[hrl_goals.py](../src/sentry_decide/tools/hrl_goals.py#L132-L148)）在 Goal 提前完成时置 `goal=0` 并干等满 20 步的行为，改为**Goal 完成时立即触发一次 Manager 重选并重新计数 20 步**（与失去合法终点一致），彻底消灭最多 1.9 s 的无动作空窗。
3. **Worker 目标范围**：目标类型限于现有 `0..2`。
4. **修复现有已知缺陷**（纳入后续源码实施清单）：
   - `dist_home` 增加 `>= 0` 有效位屏蔽，杜绝把缺失默认值 `-1.0` 当作 `-1 m` 喂进网络；
   - `aim_age > 300 ms` 时不再无条件把 `dist_nearest_enemy` 清为 `-1`（改为合并 `FRESH/COASTING` 敌方与视觉目标重算），且同步从 `mask['targets']` 剔除仅靠过期视觉维持的目标，防止 Worker 选出被 C++ Guard 拒收的死目标；
   - 统一自瞄方位角为光轴系 `atan2(-x, y)`，修正 `observation_schema.json` 与 `ports.hpp` 的公式及字段命名矛盾。

---

## 4. `free_fire` 规则与三级开火安全优先级（第 2 项已全部闭环）

### 4.1 `allow_free_fire` 放行规则

- 不再将 `allow_free_fire` 死锁在 `obs.radar_state == kRadarLost`；
- 新规则：在满足基础开火前提（阵营已知、`obs.alive`、`fold_ready && !obs.folded`、`obs.shots > 0`）下，**只要当前 `allowed_targets` 为空（即所有敌方机器人既不在 `FRESH/COASTING` 也不在相机锁定中）且无选定目标，即允许 RL 选择 `free_fire = true`**——保证场上无人可见时可进入自瞄警戒反击，一旦有已知敌情仍约束 RL 学会显式点名目标。

### 4.2 `PausePolicy` 与三级开火控制优先级

- **`PausePolicy` 保持对 B/A 的非打断语义**：因缺少新鲜 RL 动作等软暂停原因进入 `PausePolicy` 时，仍只屏蔽过期样本与不提交新 B 路线 / A 采购，避免打断在途过洞或采购。
- **独立于 `PausePolicy` 的三级开火安全优先级**（无论主树处于哪一分支，开火控制严格按以下优先级执行）：
  1. **优先级 1（最高）— 硬安全撤火**：满足以下任一条件时，决策侧**必须绕过静默的 `PausePolicy`**，主动向 C 下发 `(target_type=0, target_id=0, fire=false, free_fire=false)` 且强制置 `cue.valid = false`：
     - 非比赛阶段：`game_progress != 4`（赛前/赛后必须立即撤火）；
     - 自身阵亡：`hp == 0`（`!obs.alive`）；
     - 过洞 / 云台折叠中：`nav_phase == kNavPhaseTunnel (2)` 或 `(caps.has_fold && fold_state != kFoldUnfolded)`（遵循 `caps.has_fold` 配置，避免无折叠机构车被永久禁用）；
     - 尚未收到任何裁判包或触发数据源守卫（`!ref.valid`）。
  2. **优先级 2 — 异常 / 人工接管时自动交权自瞄自主开火（前提：未触发优先级 1 硬撤火）**：
     - **比赛中裁判链路断联**（`referee_alive == false && game_progress == 4`）：恢复原 `Standby::stop()` 策略，决策主动向 C 下发 `(0, 0, fire=true, free_fire=true)` 并置 `cue.valid = false`，交由自瞄自主自卫（同时不取消在途 B 导航）；
     - **操作手接管导航**（`nav_phase == kNavPhaseOperator (3)`）：只要处于可开火状态（比赛进行中、自身存活、不在洞里且未折叠），决策主动向 C 下发 `(0, 0, fire=true, free_fire=true)` 并置 `cue.valid = false`，让自瞄自主开火自卫；一旦操作手带车进洞或触发折叠/阵亡/非赛，立即由优先级 1 撤火。
  3. **优先级 3 — 正常比赛控制**：按固定开局或 HRL 决策提交 `AimCommand` 与 `aim_cue`；当 `allowed_targets` 为空且满足基本开火前提时允许 RL 选择 `free_fire = true`。

### 4.3 固定开局打前哨（`fixed_opening`）的毁站判据、开火切换与配置修复（第 3 项已全部闭环）

- **毁站退出判据（防单槽事件丢帧锁死）**：
  - 保留 `latest_event_id == 2`（敌方前哨摧毁事件）作为主判据；
  - 新增**防假零下降沿兜底**：在 `fresh && referee_alive` 条件下，本局内必须先明确观测到过 `outpost_enemy_hp > 0`，随后跌落并确认为 `outpost_enemy_hp == 0` 时，同样判定本局首次毁站已发生，立即撤一次开局火力并释放进入 HRL（彻底消除因单槽全局事件被覆盖或 `QoS(1)` 丢帧导致整局锁死在 `153` 的风险）。
- **开局途中遇敌自卫与到点切前哨（具体发送方与指令）**：
  - **发送方**：全部由决策节点的 `fixed_opening`（`submit_fixed_opening_aim`）经 C 执行器 `AimCommand` 发给本地自瞄 `rm_auto_aim`；
  - **前往 `153` 途中及低血/低弹恢复途中**（未触发优先级 1 硬撤火，即非过洞、未折叠、活着、有弹）：决策下发 **`(target_type=0, target_id=0, fire=true, free_fire=true)`** 且 **`cue.valid = false`**——不强行扭枪找人，仅当敌方进入相机视野时由自瞄自主反击自卫；
  - **进洞 / 云台折叠时**：立即由第 4.2 节优先级 1 硬安全撤火覆写为 `(0, 0, fire=false, free_fire=false)`；
  - **到达 `153` 且敌方前哨存活并为敌方控制（`control == 2`）时**：切换为 **`(target_type=2, target_id=1, fire=true, free_fire=false)`** + 敌方前哨预瞄流 `aim_cue`，专打敌方前哨（由自瞄结合 `±25°` 角度窗精准锁定）。
- **配置解析与实车折叠开关（已定）**：
  - 后续源码实施时修复 [config_loader.cpp](../src/sentry_decide/src/config_loader.cpp#L120-L166) 漏解析 [decision.yaml](../src/sentry_decide/config/decision.yaml#L21-L50) 中 5 个 `safety` 键的问题（包括 `rule_ammo_home_min / rule_ammo_resume_min / rl_reject_limit / rl_cooldown_s / rl_recover_samples`），确保修改 YAML 阈值真正生效；
  - 将 [decision.yaml](../src/sentry_decide/config/decision.yaml#L15) 中 `caps.has_fold` 默认改为 `true`（避免固定开局及中场恢复跨区卡死）。

### 4.4 已知无敌与重装保守禁火（Q91 / M6）及底盘交战自转（`CombatSpinController`）

1. **Q91 无敌禁火规则（已定，8a-1）**：
   - `enemy_major_status == 2/3`（无敌/无敌且虚弱）：将该敌车从 `allowed_targets` 逐目标剔除（禁火、不预瞄，保留其轨迹在 RL 观测中）；
   - `enemy_major_status == 0`（明确普通存活）：即使在对方装配区或补给区也正常开火；
   - 仅敌 1 号重装 `enemy_major_status == 255`（未知）且其有效坐标落入**对方补给区**（`x ∈ [24.49, 28.00], y ∈ [11.805, 15.00]`）或**对方装配区**（`x ∈ [14.08, 15.36], y ∈ [6.14, 7.42]`）时保守禁火（其余未知状态按正常条件判断）。
2. **底盘交战自转 $\omega$（`CombatSpinController`，已定）**：
   - **输入与输出**：复用 `/referee/state`、`aim_targets`、`/navigation_executor/phase`、`/fold_state` 及只读缓存 `/chassis_mode`（无超时，与 B 契约一致）；20 Hz 发布 `/sentry/spin_omega`（`std_msgs/msg/Float32`，`rad/s`，`KeepLast(1), Reliable, Volatile`）给导航栈合成 `(vx, vy, ω)`（导航超 `300 ms` 无新帧归零、过洞双钳位，电控仅 `ROTOR` 响应 $\omega$）。
   - **硬安全门控 → `omega = 0.0`**：`!ref.valid`、`game_progress != 4`、`remain_hp == 0`、`nav_phase == 2`、`caps.has_fold && fold_state != 4`、`chassis_mode != 2`。
   - **三态确定性控制（单调时钟）**：
     - 受击边沿 `hit_detected`：`referee_alive && alive` 且 `(injury_total_damage > last) || (remain_hp < last)`（新局/复活当帧仅同步基线）→ 触发 `UNDER_FIRE` 保持 `2.0 s`（`>= 0.8 s` 冷却换向，`dir * move_scale * (6.5 + 1.5*sin(2π*0.9*t))`）；
     - 主动交战 `ENGAGED`：视觉锁敌（`aim_age <= 300 ms`）、或 `out_of_combat == false && !opening_outpost_only`（开局在 `153` 纯拆前哨且未受击/无敌车时豁免）、或比赛中裁判断联 → 保持 `4.0 s`（`dir * move_scale * (4.5 + 1.0*sin(2π*0.5*t))`）；
     - 脱战 `IDLE`：输出 `0.0`（其中 `move_scale = (nav_state == RUNNING) ? 0.75 : 1.0`，参数统一置于 `decision.yaml` `combat_spin` 段；操作手接管未过洞时照常生效）。

---

## 5. 云台水平粗指向预瞄与通道拆分（已定案）

### 5.1 姿态参考与离散/流式双通道

- **姿态参考**：初始虚拟云台正轴由己方朝向对方，红蓝方向相反。`ahrs_quaternion` 表示相对于该轴的姿态。电控无需提供 `ahrs_yaw_offset`。
- **命令通道与预瞄流严格拆分**：
  - **离散命令通道（`AimCommand` + `AimReceipt`，低频状态变更才发）**：仅负责 `target_type, target_id, fire, free_fire` 的可靠送达与回执；
  - **连续预瞄流通道（`aim_cue`，高频连续发，无回执、只认最新帧）**：携带 **`(request_id, valid, target_yaw)`**（3 字段，**不传俯仰角 `target_pitch`**，云台俯仰运动完全由本地自瞄/云台自主负责），丢包不重传，避免回执风暴。

### 5.2 目标点解算、ID 映射与预瞄门控（已定）

1. **ID 映射闭环**：
   - `target_type == 1`（指定敌方地面车）：决策/C 侧使用官方车辆 ID（颜色指车辆所属阵营），查轨迹估计器对应槽位 `0..3`；发往本地自瞄时经统一映射表转为 `ArmorNumber`（`1/101→ONE(0)`、`3/103→THREE(2)`、`4/104→FOUR(3)`、`7/107→GUARD(6)`）。
   - `target_type == 2`（指定前哨）：决策/C 使用 `target_id = 0(己侧) / 1(敌侧)` 查 [decision.yaml](../src/sentry_decide/config/decision.yaml#L54) 前哨坐标；发往本地自瞄时映射为 `OUTPOST(5)`，并由自瞄以**预瞄 `target_yaw` 的 ±25° 角度窗**门控区分己侧/敌侧前哨。
2. **水平目标角解算（不建 3D 高程图，不传俯仰角）**：
   - `target_yaw` 为**绝对目标偏航角**（`rad`，范围 `[-π, π]`，零点为己方朝对方 `+X`，左正右负）：
     $$\psi_{\text{cmd}} = \operatorname{atan2}(y_t - y_s,\; x_t - x_s)$$
   - 决策侧不维护 3D 场地高程图、不解算也不下发俯仰角，云台垂直方向由本地自瞄/云台自行控制。
3. **预瞄硬门控**：当自身位姿无效、满足第 4.2 节任一硬停火条件、或目标轨迹非 `FRESH/COASTING`（或前哨不可打）时，置 `cue.valid = false`。

---

## 6. 独立 UDP 自瞄桥与本地自瞄改造方案

### 6.1 独立本机 `127.0.0.1` UDP 自瞄桥（`autoaim_bridge_node`）

维持现有 **8 个串口 LibXR 话题名**（6 上行 + 3 下行，含双向 `chassis_mode`）及 310 字节 `sentry_ref` 不变，且保持已修复的电控串口桥主程序 `bridge_node.cpp` 完全不动；另建独立节点 `autoaim_bridge_node`（可复用 `shared_topic` 库）承载本机 `127.0.0.1` UDP LibXR ↔ ROS 2 自瞄通道（**不走电控串口**）：
- 转发 `aim_command`（`/aim_executor/command`）、`aim_cue`（`/aim_executor/cue`，含 `request_id, valid, target_yaw`）、`aim_receipt`（`/aim_executor/receipt`）及 `aim_targets`（`/sentry/aim_targets`，含当前云台绝对偏航角 `gimbal_yaw` 及最多 5 个视觉目标，不捎带枪口热量）。
- （编码前仅余最终冻结 UDP 端口号与 4 条话题精确二进制结构体。）

### 6.2 本地自瞄 `rm_auto_aim` 改造（仅本地副本，严禁上传）

1. **运行时目标指定与前哨窗**：支持运行时按映射后的 `ArmorNumber` 动态锁定目标（`free_fire = true` 时允许 `Selector` 自主择优）；命中前哨时用预瞄方向 `±25°` 窗口过滤误识别到另一侧前哨。
2. **`fire_allowed` 外部硬门控**：`AimerFireGate` 增加外部 `aim_command.fire` 门控（`isfire = aim_command.fire && 原生弹道/对齐/热量条件`，不做额外断联自由开火切换）。
3. **多目标统一视觉回传**：从 `TrackSet` 导出全部处于跟踪中的敌方目标（最多 5 个），并随包附带当前云台绝对偏航角 `gimbal_yaw`（`rad`, `[-π, π]`，由 `ahrs_quaternion` 算出）及各目标 `BearingYaw = atan2(-x, y)`（相对云台前向 `0`、左正右负）与标准官方红蓝 ID 发布至 `/sentry/aim_targets`（供 `RobotTrackEstimator` 融合与观测消费）。
4. **200 Hz 云台四态仲裁与 ±15° 同格式摆扫**：
   - **状态 1 `VISUAL_TRACK`**：`target.tracking == true` 最高优先级接管，原生 TinyMPC 输出 `target_euler`；
   - **状态 2 `CUE_SLEW`**：无视觉目标且 `cue.valid` 新鲜时，强制 `isfire = false`，水平平滑转至绝对 `target_yaw`（俯仰角由云台/自瞄自主维持，防全零触发 `gimbal_online = false`，以 `|yaw_err| < 3°` 判到位）；
   - **状态 3 `CUE_HOLD_AND_SCAN`**：到位后保持 **1.0 s**；仍未见目标则在 `target_yaw ± 15°` 内以**与预瞄完全一致的 `target_euler` 绝对角流**平滑摆扫 1 个完整往返周期，仍无目标则退出当前查找周期直至目标显著变化或切换；任意时刻见目标在 5 ms 内无缝切回状态 1；
   - **状态 4 `IDLE`**：输出全零 `target_euler` 与 `isfire = false`。

---

## 7. 待完成实施与实机核对清单

1. **决策侧设计（已 100% 闭环）**：
   - 仓库文档与消息注释已全面对齐，接下来按本方案推动决策源码重构、`autoaim_bridge_node` 及 `RL I/O v2` 精确槽位表生成。
2. **实车联调核对（详见 [电控接口与配合清单](ec_interface_requirements_20261206.md)）**：
   - 实车电控固件核对（310 B `sentry_ref`、超 `1.0 s` 敌/友清 `NaN`、操作手保持 `(0,0)`、`65535/255` 未知哨兵、`sentry_ref` 实际频率、`ROTOR` 响应导航下发的 $\omega$）。
