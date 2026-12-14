# 决策如何调用 A、B、C

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

> **2026-12-06 唯一规范基线**：只保留完整 RL + 固定开局 `fixed_opening` + 三级开火安全优先级；保底、半 RL、旧 10s 采购路径与原 `Standby` 节点已全部移除。位置估计、RL I/O v2、开局自卫与云台预瞄总方案见 [gimbal_cue_and_track_estimator_design_20261206.md](gimbal_cue_and_track_estimator_design_20261206.md)。

更新日期：2026-12-06。本文按当前代码及已定 2026-12-06 方案说明决策层调用入口、返回含义与状态归属，作为下一轮修改决策的接入基线；消息字段以[通信约定](communication_design.md)为准，执行器实现状态见[README](../README.md)，后续业务见[实施规划](roadmap.md)，位置估计与云台粗指向预瞄总方案见 [gimbal_cue_and_track_estimator_design_20261206.md](gimbal_cue_and_track_estimator_design_20261206.md)，电控对接清单见 [ec_interface_requirements_20261206.md](ec_interface_requirements_20261206.md)。

## 1. 进程、树与调用层次

决策（D，`sentry_decide_node`）、A（`referee_executor_node`）、B（`navigation_executor_node`）、C（`aim_executor_node`）各自作为独立常驻进程启动（对齐 BBT 四进程架构），彼此仅经 ROS 话题 / action 交互。D 的 `Main` 树仅持有决策子树与 A 话题接口子树；C 由独立进程自驱 `AimExecutorSubTree` 与 20 ms 重传定时器；B 由独立进程自持导航、过洞执行树与 50 ms tick。

```text
Main（D 进程常驻；默认20 Hz）
└─ Parallel
   ├─ TickDecisionSubTree → DecisionTreeHost中的Decision（可替换）
   │  ├─ 三级开火安全优先级（独立硬撤火 / 断联与人工交权，见第 5 节）
   │  └─ ReactiveFallback「纯RL决策主树」
   │     ├─ ReactiveSequence：IsMatchRunning → BuildObservation → BuildMask
   │     │  → ReadRlDecision（首次毁站前由 fixed_opening 接管）→ GuardDecision → SubmitRlDecision
   │     └─ PausePolicy：无新鲜合法动作时暂停新提交，不替换在途B/A命令
   └─ KeepRunningUntilFailure → ForceSuccess → RefereeExecutorSubTree
      └─ ReadRefereeState → SubmitRefereeIntent → WaitRefereeResult

独立执行器进程（均经 ROS 接口与 D 解耦）：
├─ A节点（referee_executor_node）：独立33.3 ms发送与结果窗口
├─ B节点（navigation_executor_node）：独立执行树、Nav2、机构及人工接管
└─ C节点（aim_executor_node）：独立自驱 AimExecutorSubTree 与 20 ms 重传定时器；匹配回执即停止；高频预瞄流 aim_cue 由 D 无回执直发
```

A接口树负责D侧客户端读写；C的当前命令、回执、独立子树和重传定时器均完全隔离在 `aim_executor_node` 进程内，决策重建或暂停不影响A/B/C。

| 执行器 | 决策提交什么 | 决策侧入口 | 对外接口 | 返回信息实际表示什么 |
|---|---|---|---|---|
| A | 一次采购或姿态请求 | `SubmitRlDecision`经`RefereeClient::enqueue` | `/referee/intent`、`/referee/state`、`/referee/result` | 业务回读达到目标，或A窗口/参数失败 |
| B | 最终点ID及有序途经点ID | `SubmitRlDecision` → `Ports::nav_submit` | `/navigation_executor/navigate` action；`/navigation_executor/phase` | 已到最终决策点；取消由action表示 |
| C | 离散目标/开火意图（`target_type=0/1/2`）；及高频水平预瞄角流 | `SubmitRlDecision` / `fixed_opening` → `Ports::aim_set` → `AimClient`（及 `RobotTrackEstimator` + `GimbalCueSolver`） | `/aim_executor/intent`、`/aim_executor/result`（及 `/aim_executor/cue`） | 自瞄收到了当前编号，不能据此认定命中、击杀或任务完成 |

首次毁站前由 `fixed_opening` 控制，之后完整RL是唯一候选来源：`ReadRlDecision`读取联合动作，`GuardDecision`按观测与掩码校验后输出`safe`，由`SubmitRlDecision`统一调用执行器；无新鲜合法动作时对B/A暂停新提交，对C按第5节三级安全优先级处理。

## 2. 调用 A：采购与姿态

### 当前自动路径

```text
safe.ammo_mode / local_ammo_units / heal_mode / posture_action
→ SubmitRlDecision（按 obs_seq 去重）
→ ctx->submit_referee (RefereeClient::enqueue，分配request_id并记录decision_epoch)
→ Main的SubmitRefereeIntent发布/referee/intent
→ A按最新回读冻结累计目标，独立发送/ref_tx
→ /referee/result
→ RefereeClient按request_id及operation关联
→ WaitRefereeResult写根黑板referee_results
```

现行代码已完全移除旧 `Ports::buy_ammo(100)/buy_hp(1)` 10 秒规则节拍；`SubmitRlDecision` 直接按每次有效 RL 动作经 `RefereeClient::enqueue` 接入全部四种 `operation`（`REMOTE_AMMO`、`LOCAL_AMMO`、`REMOTE_HP`、`POSTURE 1..6`），其中本地购弹站点资格由 `business_arrival` 到位事实（见 [业务点到位记录](business_arrival_20261126.md)）判定。`SubmitRlDecision`提交失败不阻塞决策tick，不能把它作为购买成功条件。

| operation | 调用方有效载荷 | A自行生成的实际目标 |
|---|---|---|
| `REMOTE_AMMO` | 无增量字段 | 远程买弹成功次数+1 |
| `LOCAL_AMMO` | `ammo_amount`为正且是10的整数倍 | 非远程累计兑换弹量+增量 |
| `REMOTE_HP` | 无增量字段 | 远程买血成功次数+1 |
| `POSTURE` | 基础`posture`为1/2/3及`strengthened` | 对应姿态编码1..6 |

决策侧通过长期`ros_ports->referee_client()`调用`enqueue(intent)`；返回`optional<uint64_t>`，有值是本地接受并分配的ID，无值表示没有排入。下一步工作是如何消费 `/referee/result` 终态，而不是为此改A或直接发布`/ref_tx`。

A有ammo/hp/posture三槽FIFO；长期客户端每槽最多保留一笔，不能因A有FIFO就假定客户端能连续排多笔同槽请求。未发现A订阅者时保留未发布意图，由主树后续tick再提交。

### 反馈怎么读

`RefereeClient::state()`提供A最新业务观测；主树同时写入根黑板`referee_state`。`RefereeClient::results()`及根黑板`referee_results`提供当前代请求终态。等待时为RUNNING；本代仍有在途请求时`WaitRefereeResult`继续RUNNING，等待结束后有FAILED则返回FAILURE，外层ForceSuccess保证Main继续运行。

SUCCEEDED是回读目标达到：采购指成功累计已达到，不是“仅受理”，也不等待实际HP/弹量到账。FAILED含参数不可表达或首次发送后的1.1秒未达到目标；窗口外仍可能兑换成功。结果会保留到换代，不是读一次就消费的事件队列；后续决策须按`request_id + operation`记录已处理项，明确何时允许新请求。当前决策尚未按这些终态驱动任务策略。

## 3. 调用 B：目标点与路线

```text
safe.target_point
→ SubmitRlDecision
→ Ports::nav_submit(target_point_id, route_point_ids)
→ /navigation_executor/navigate（NavigationTarget action）
→ B自行查点、判区、选洞、驱动Nav2/模式/折叠、处理人工任务
→ action成功 + phase反馈
→ Ports::nav_state / nav_phase
```

现行`SubmitRlDecision`在 `nav_mode == 0` 时调用 `nav_submit(d.target_point, d.route_point_ids)`，已直接向 B 提交最多 0～4 个有序途经点；在 `nav_mode != 0` 时调用 `nav_clear()` 取消自己的目标。B的action和端口负责最终点、途经点与自行选洞逻辑。

| 决策操作或输入 | 当前行为 |
|---|---|
| 相同最终点和相同途经点数组 | 长期RosPorts去重，不逐帧创建action；已成功目标也不自动重发 |
| 更换点或途经点数组 | 取消自己的旧goal，提交新goal；旧回调用内部代数隔离 |
| `safe.target_point < 0` | `SubmitRlDecision`调用`nav_clear()`，取消自己提交的目标；不向B发负点ID，不发停车 |
| B action服务尚未就绪 | 本地保留目标，下一次`nav_submit`继续尝试 |
| 非法点ID | B在接受阶段拒绝，当前适配置Idle且不重发；不是B接受任务后的第三种终态，等待叶仍不返回FAILURE |
| 人工占用或当前洞尚未完成 | B保留最新决策目标；等待叶继续RUNNING，不把人工到点当决策成功 |
| B到达最终决策点 | `nav_state()==kGoalSuccess`，叶返回SUCCESS；外层装饰器使出口继续被推进 |

B的反馈phase：0空闲、1普通导航、2过洞（含模式/折叠/展开确认）、3人工占用。决策可从`Ports::nav_phase()`读取；现有Guard依赖这类执行事实禁火，下一轮修改应保留对应安全事实。B只向决策报告成功或取消，不让决策接管折叠、洞内阶段或底层速度。

## 4. 调用 C：目标、开火与水平预瞄角流

```text
离散意图（低频变更，带回执）：
safe.target_type (0无 / 1机器人 / 2前哨) / target_id / fire_allowed / free_fire
→ SubmitRlDecision / fixed_opening / 安全门控
→ Ports::aim_set(type, id, fire, free_fire)
→ 长期AimClient按四字段去重，内容变化生成新request_id
→ /aim_executor/intent → C缓存并 20 ms 重传 /aim_executor/command → 自瞄回执 /aim_executor/receipt → /aim_executor/result

高频水平预瞄流（2026-12-06 已定，仅 target_yaw，无回执只认最新帧）：
RobotTrackEstimator(FRESH / COASTING 敌车位置) + 前哨坐标
→ GimbalCueSolver（经硬安全门控）→ /aim_executor/cue → 独立 UDP 自瞄桥 autoaim_bridge_node → 本地自瞄
→ 本地自瞄在视觉未捕获时执行 CUE_SLEW → 到位保持 1.0 s → ±15° 同格式扫视；视觉捕获后 5 ms 内无缝接管
```

生产树由 `SubmitRlDecision`（以及毁站前的 `fixed_opening`、硬安全门控）直接调用 `Ports::aim_set`，`SubmitAimIntent` 仅用于独立联调测试（返回 `SUCCESS`）。`AimClient`只在四字段内容变化时生成新编号；同内容不重复发布已提交意图。未发现订阅者时保留待提交状态，后续`aim_set`再尝试发送。

**固定开局（`fixed_opening`）自瞄调用规则（2026-12-06 已定）**：前往 `153` 及低血/低弹恢复途中（非过洞、未折叠、活着有弹）下发 `(0,0,fire=true,free_fire=true)` 且 `cue.valid=false` 由自瞄遇敌自主自卫；进洞/折叠立刻由优先级 1 撤火；到达 `153` 且敌方前哨可打时切为 `(target_type=2, target_id=1, fire=true, free_fire=false)` 并同步输出敌方前哨预瞄流 `aim_cue`。

**`free_fire` 与视觉回传（2026-12-06 已定）**：只要 `allowed_targets`（`FRESH / COASTING / 相机跟踪`，剔除无敌 `2/3` 及对方装配/补给区未知敌重装）为空且满足基础开火前提，即允许 RL 选 `free_fire=true`（不再卡死在 `radar_state == kRadarLost`）。自瞄回传 `/sentry/aim_targets` 导出 `TrackSet` 最多 5 个视觉跟踪目标及当前云台绝对偏航角 `gimbal_yaw`（`rad`, `[-π, π]`），统一方位角为相对云台光轴前向 `0`、左正右负 `atan2(-x, y)`，不捎带枪口热量（热量直走 `sentry_ref → /referee/state`）；`aim_cue` 仅发 `(request_id, valid, target_yaw)`，不传俯仰角。此外，决策 `CombatSpinController` 复用现有裁判/视觉信号与无超时缓存的 `/chassis_mode`，20 Hz 发布 `/sentry/spin_omega`（`std_msgs/Float32`）给导航栈合成 `(vx, vy, ω)`。

C收到新编号后替换当前命令；重复当前编号不重启已完成流程，若已上报过终态回执则补发一次 `/aim_executor/result`（对齐 A 的幂等重放契约）；不匹配的receipt忽略。收到匹配receipt即停止定时发送，结果发布需等C进程树下一次tick。没有匹配receipt就一直重传，不产生失败、超时或置信度分支。

结果读取入口是`ros_ports->aim_client()->result()`，返回`optional<AimReceipt>`；新内容提交会清空旧缓存，旧编号结果不能完成新命令。`/result`与客户端缓存是同一条反馈链的发布端和接收端，当前没有根黑板`aim_results`键，也没有把该回执用于任务完成判定。

四个话题全部采用KeepLast(10)、reliable、volatile。旧`topics.*.aim_cmd`仍参加配置非空校验，但不控制C出口；旧`/sentry/attack_cmd`不再发布。`/sentry/aim_targets`仍是独立跟踪观测，与收件回执用途不同。

## 5. 重建、待机与停止的边界

2026-11-25 比赛结束清理：A 在收到非比赛阶段（`game_progress != 4`）后，将未完成请求以现有 FAILED 终态收尾，清空三个槽的活动请求与队列，并停止 `/ref_tx`。非比赛阶段的新业务请求以 FAILED 拒绝。`/referee/state` 继续按下位机实际回读发布，不人为清零观测。决策侧 RefereeClient 同时清空请求占槽、未提交意图及旧结果，并暂停提交。下一局阶段为 4 后恢复，购买目标从下位机已归零的新局累计回读生成；请求 ID 继续递增，A 保留旧 ID 的终态以防重复执行。此规则不用于普通 Decision halt/重建；B、C 和桥保持原行为。

| 场景 | A | B | C |
|---|---|---|---|
| 仅halt或重建Decision | 已发布请求继续，未发布旧代请求丢弃；旧代结果只释放槽 | 导航及当前洞继续，长期客户端不取消goal | 当前命令及重传继续，同内容保留编号 |
| 新Decision产生不同动作 | 仍须遵守每槽在途约束与新请求节拍 | 新点/路线替换目标，B决定洞中/人工交接时机 | 四字段变化生成新编号并替换当前命令，预瞄流平滑切换 |
| 触发优先级1硬撤火（非赛/阵亡/过洞折叠/未收裁判） | 非比赛阶段按上述规则清理并停发；过洞/阵亡期间既有A继续 | 保持原行为 | **必须绕过静默 PausePolicy**，显式提交 `(0,0,false,false)` 且置 `cue.valid=false` |
| 触发优先级2（断联 `referee_alive=false && game_progress=4` 或操作手接管 `nav_phase=3` 且可开火） | 断联时按A现有逻辑处理 | 人工或既有导航继续 | 显式提交 `(0,0,true,true)` 且置 `cue.valid=false`，交由自瞄自主开火自卫（一进洞/折叠立即切回优先级1撤火） |
| 软暂停（`PausePolicy`，缺新鲜RL动作等） | 不产生新请求，既有请求继续 | 不调用 `nav_clear`，保留在途导航 | B/A 不打断，C 按当时安全优先级维持或撤火 |
| 显式`nav_clear()` | 不受影响 | 取消调用方自己的目标，不发送速度命令 | 不受影响 |
| 决策tick抛异常 | 主树停止推进，A已发请求仍由节点处理 | `main.cpp` 停定时器并 `haltTree` | 已显式撤火 `(0,0,false,false)`、置 `cue.valid=false` 及 `spin_omega=0` |

`DecisionTreeHost`只替换局部树和局部黑板；Context、PlanState、帧序号、采购节拍、RosPorts、RefereeClient、AimClient及执行器实例长期保留。旧RL输出在重建时作废。以上是进程内重建保证，不能推定进程重启有持久恢复。

原 `Standby` 节点已从行为树删除；上述三级开火安全优先级（优先级 1 硬撤火 > 优先级 2 断联/人工自主自卫 > 优先级 3 正常控制）只在决策侧执行，不改变现有 A/B 消息或执行器。

## 6. 下一轮修改决策时的入口

| 想改的内容 | 当前入口 | 应保持的边界 |
|---|---|---|
| 比赛门控、观测构建与RL动作读取 | `trees/decision.xml`、`src/bt_nodes.cpp` | 只输出意图，执行器进度留在长期对象 |
| 最终动作及Guard | `Decision`类型、`src/core.cpp`、`GuardDecision` | 区分战略偏好与实际不可执行约束，保持洞中禁火等反馈 |
| RL动作时效、合法性Guard与暂停策略 | `ReadRlDecision`、`GuardDecision`、`PausePolicy`、`DecisionTreeHost` | 只有完整RL；无新鲜合法动作时暂停新提交，不替换在途命令 |
| A采购/姿态触发与结果消费 | `SubmitRlDecision`的A字段、既有`RefereeClient`入口 | 交易成功与发出请求分开，明确结果只处理一次与新ID条件 |
| B任务保持、结束和完整路线 | `SubmitRlDecision`的B字段及既有nav端口 | 使用点ID/途经点ID，显式取消，不接管洞内流程 |
| C目标、自由选择和许可开火 | `SubmitRlDecision`的C字段及既有aim端口 | 命令送达与战斗结果分开，重传继续归C |

先确定任务输入、输出、保持/结束/抢占、结果消费，再实施源码改造。后续待接入业务重点为：A 采购/姿态终态结果消费，以及按 [总设计方案](gimbal_cue_and_track_estimator_design_20261206.md) 落地三段卡尔曼轨迹、RL I/O v2、三级安全撤火与云台粗指向预瞄。只保留完整RL，保底、半RL及多模式仲裁不再实现，算法研究不自动构成实现或训练授权。转接桥与A/B代码、接口、执行树、运行配置继续受根目录 [AGENTS.md](../AGENTS.md) 约束。

代码定位：上述相对源码入口均位于`src/sentry_decide/`；消息位于`src/rm2027_interfaces/`。本次说明据代码核对，没有修改执行器。

## 坐标接口（当前实现）

A发布己方语义及己方坐标的 `/referee/state`；操作手目标也经A交给B。B独占map标定转换，发布 `/sentry_pose` 给决策。决策只使用固定战略ID与己方模板，不转换红蓝或map坐标。详见 [坐标处理约定](coordinate_pipeline.md)。
