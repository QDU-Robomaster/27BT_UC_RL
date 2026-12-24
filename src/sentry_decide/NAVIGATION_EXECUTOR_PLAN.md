# B 导航执行器（NavigationExecutor）完整设计

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

更新日期：2026-12-06（仅同步文档描述对齐现行 B 代码，未修改 B 源码、接口、执行树或运行配置）。本文保留B已确认设计，并同步当前实现状态；下一步修改决策的调用说明见[决策调用A/B/C](../../docs/decision_executor_contract.md)。

## 1. 背景与当前状态

项目为RoboMaster 2027哨兵上位机，ROS 2 Jazzy + BehaviorTree.CPP。B已从决策迁出，为独立常驻节点 `navigation_executor_node`，自行运行 `trees/navigation_executor.xml`。旧NavAction/TunnelAction、操作手60秒失效及/current_region订阅路径已移除；决策只通过action提交目标。

B是导航、模式切换与折叠的驱动方。决策负责战术选择，A负责裁判采购/姿态，C负责自瞄命令转发与回执。A/C随统一程序启动，B独立启动；C的独立子树由Main推进，不能据此把B的树也迁入Decision。

## 2. 当前实现与几何事实

- 45个点在 `config/geometry/points.yaml`，6条洞在 `config/geometry/tunnels.yaml`；`config/decision.yaml`引用几何真源并保留运行参数。
- 洞两端各有对正点及区域：own_road/own_near连接own_low↔mid，own_far连接mid↔own_high；敌侧对应结构镜像。
- `route_tunnels`按洞数优先搜索，`is_free_edge`恒false，跨区必过洞；同侧低区到高区经mid。
- B和决策适配分别由位姿自算所需区域；不从导航订阅/current_region。
- 区域划分、校验JSON和效果图位于 `config/geometry/`；已有45/45点标签一致的校验记录，未把文档目录当运行时真源。
- own_road洞中心(9.32,2.15)属于mid，入口侧(9.32,3.2)属于own_low；因此洞中冻结出发区域，出口后更新。
- 软件回归已覆盖导航、完整过洞、模式/机构持续发送、人工交还及重建；真实map标定、Nav2路径和机构联合验收仍待完成。

## 3. B 的职责边界

B 负责：查点表、判区、选洞与跨区路线、操作手坐标处理、下发导航目标、发折叠与展开指令、驱动完整过洞流程、按结果回传决策。

B 不负责：战术决策、开火、采购、自瞄、速度控制。**B 不发布任何速度指令，`/cmd_vel` 与 `Twist` 不属于 B。** B 也不判断车是否停稳——导航返回成功即代表已到点且已停住。

## 4. 三类"点"必须分清

| 名称 | 来源 | B 的用法 |
|---|---|---|
| 决策目标点 ID | 决策 | 查表得坐标，作为一次 `NavigateToPose` 的目标 |
| 决策有序途经点 ID | 决策 | **本质仍是导航目标点**，B 按顺序逐个发 `NavigateToPose` |
| 洞中心 | 洞配置 | 用于配置校验、选洞距离计算与离线标定；不作为导航目标下发 |

例：决策给 `target_point_id=203, route_point_ids=[28,40]`，B 依次导航到 28、40、203；每一段之间自行判区，必要时插入过洞。

## 5. 接口

### 5.1 决策 → B（ROS 2 action）

```text
Goal
  int32   target_point_id        # 最终目标点 ID
  int32[] route_point_ids        # 有序途经点 ID，按顺序先到，可为空

Feedback
  uint8 phase                    # 0 空闲 / 1 普通导航 / 2 过洞 / 3 操作手占用

Result
  (空)
```

- B 只有成功和取消两种结束方式，没有 FAILED。到达决策目标成功；决策换目标、比赛结束属于取消。非法最终点或途经点 ID 在接受阶段直接拒绝，不进入执行。Result 为空，因为只有成功和取消，不需要状态字段。
- 结果里不放 `status`、失败原因、到达点 ID、业务 `request_id`。action 自带调用身份。
- **没有 -1 之类表示停车的哨兵值，也没有停车指令。** 决策不发停车。
- `phase` 保留，正常决策据此在洞中或折叠过程中禁火。用户确认的唯一例外是下位机明确报告`referee_alive=false`且`game_progress=4`：决策待机直接向C交权，不等待B到点，也不检查B的`phase`；该例外不改变B的逻辑。

### 5.2 B 的订阅与发布

| 方向 | 接口 | 类型 | 用途 |
|---|---|---|---|
| 订阅 | `/odom` | `nav_msgs/Odometry` | map 系位姿，判区与区域记账；经 `T` 变换后发布 `/sentry_pose` |
| 订阅 | `/referee/state` | `rm2027_interfaces/RefereeState` | 由 A 发布的己方视角 `decision` 系业务状态：`has_operator_target / operator_target_x/y`、`referee_alive`、`out_of_combat`、`game_progress` |
| 发布 | `/sentry_pose` | `nav_msgs/Odometry` | 转换后的 `decision` 系自身位姿供决策订阅 |
| 订阅 | `/fold_state` | `std_msgs/UInt8` | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 |
| 发布 | `/fold_cmd` | `std_msgs/UInt8` | 1 折叠 / 2 展开 |
| Action 客户端 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | 对正点、穿洞出侧对正点、决策目标点、决策途经点、操作手点（兼容 `easynav_nav2_bridge`） |
| Action 服务端 | `/navigation_executor/navigate` | `rm2027_interfaces/NavigationTarget` | 决策提交目标、取消、拿结果 |
| 发布 | `/navigation_executor/phase` | `std_msgs/UInt8` | 决策持续读取阶段，0/1/2/3含义同feedback |
| 发布 | `/navigation_executor/nav_ready` | `std_msgs/Bool` | 只读辅助标志，表示 `/navigate_to_pose` 服务端是否在线；掉线恢复后自动重发当前目标，拒单或非主动 `ABORTED`/`CANCELED` 按 `nav_degrade.retry_backoff_sec`（默认 `2.0 s`）退避重发（不改无 `FAILED` 终态契约） |
| 发布/订阅 | `/chassis_mode_cmd` / `/chassis_mode` | `std_msgs/UInt8` | 模式请求及当前模式反馈，0 RELAX/1 INDEPENDENT/2 ROTOR/3 FOLLOW |

导航只用标准 Nav2 action。旧的 `/goal_pose`、`/nav_status`、`/nav_cancel`、`/cmd_vel` 不参与 B。

替换未完成的导航时，取消的是 B 自己那个 goal（按 goal handle 取消），不要用全局 cancel 话题：跨话题发送顺序不保证，全局 cancel 可能把刚下发的新目标一起清掉。

B 是独立节点，自带执行树与 tick，不挂在决策树下；决策重建不影响 B。

## 6. 区域判定

### 6.1 算法

```text
odom(map 系) → 统一相似变换 T → decision 坐标 → 发布 /sentry_pose
            → 查分层多边形(含红蓝镜像层) → region
```

`T` 来自 `decision.yaml` 的 `map_calibration` 或 `nav_to_field` 标定；红蓝阵营换边由 A 在 `/referee/state` 中完成（蓝方旋转 `S(x,y) = (28-x, 15-y)`），B 对红蓝统一只执行同一 `T: map → decision` 变换及逆变换。

分类方法：按 `coverage_layers` 的 `order` 递增依次匹配，后匹配的层覆盖前面的；每层同时匹配原多边形和镜像多边形，镜像命中取该层的 `mirror_region`；镜像变换为 `p → (28-x, 15-y)`。该划分是全覆盖的，任意场内点都能得到唯一 region，不存在"未知"。

操作手坐标与机器人自身位姿**共用同一个判区函数**。

### 6.2 洞中例外

车正在穿越时必须冻结区域：以上洞时记录的出发侧为准，导航到出口成功后再一次性改成出口侧。理由是 6.1 实测到的翻面现象——若在洞中用几何判区，"区域变了"会误触发重规划。

### 6.3 已完成的迁移

已删除对 `/current_region` 的订阅与使用，按6.1自算。

## 7. 跨区路由

用洞表两端 `align_region` 做区域图搜索，洞数最少优先。已保证 `own_low↔own_high`、`enemy_low↔enemy_high` 必经 `mid`，无需额外限制。起点区域取 6.1/6.2 的当前区域，终点区域取目标点或操作手点所属区域。

## 8. 过洞流程

以"去 P2，中途过两洞"为例：

开局由电控设置 ROTOR。B 在每洞出口确认恢复 ROTOR 后，再导航到下一洞入口。

1. 保持 ROTOR，`NavigateToPose` 到本侧对正点，等导航成功。
2. 持续发 `/chassis_mode_cmd=3`，直到最近一次 `/chassis_mode=3`（FOLLOW）。
3. 持续发 `/fold_cmd=1`，直到 `/fold_state=2`（已折叠）。
4. 一次 `NavigateToPose` 到对侧对正点，等导航成功（兼容 `easynav_nav2_bridge`，不再下发洞中心）。
5. 持续发 `/fold_cmd=2`，直到 `/fold_state=4`（已展开）。
6. 持续发 `/chassis_mode_cmd=2`，直到 `/chassis_mode=2`（ROTOR）。
7. 完成本洞并更新出口区域。以 ROTOR 去下一洞入口，逐洞重复，最后去目标点。

没有"等待停稳"、"发零速度"、"在洞中心停车"这些步骤。入口对正点必须取**绑定到当前区域的那个**，不能按距离就近选。

## 8.1 底盘模式闭环

过洞阶段使用电控实际模式反馈。B 在入口对正点导航成功后持续发布 `/chassis_mode_cmd=3`（FOLLOW），直到收到 `/chassis_mode=3`。随后持续发布 `/fold_cmd=1`，直到 `/fold_state=2`。穿洞成功并收到 `/fold_state=4` 后，B 持续发布 `/chassis_mode_cmd=2`（ROTOR），直到收到 `/chassis_mode=2`，然后才完成本洞。

这些等待节点都是 StatefulActionNode，只返回 RUNNING 或 SUCCESS。命令在反馈确认前每个 tick 重发，没有超时失败、重试上限或失败终态。连续多个洞在每个洞之间重复完整的 FOLLOW、折叠、穿洞、展开、ROTOR 流程。

反馈采用最近一次缓存值，连续状态帧和单次完成反馈均可驱动。各命令节点先检查目标状态，未达到时每 tick（20 Hz）发送，达到后返回 SUCCESS。过洞全程使用有记忆的 Sequence，使展开和恢复 ROTOR 期间不会重新执行已完成的折叠与 FOLLOW 节点。


## 9. 操作手接管与交还

### 9.1 有效性判定

三条同时成立才算有效指令：

1. `referee_alive == 1`；
2. `map_target_x` 与 `map_target_y` 不同时为 0（协议规定 0 表示发送的是机器人 ID 而非坐标）；
3. 坐标与上一次记录的不同。

第三条即去重。协议规定 0x0303 在触发后先补发 4 次、此后以 1 Hz 持续重发最后一个包，坐标相同只可能是重发，忽略即可。操作手实际不会发出完全相同的坐标。

### 9.2 任务生命周期

- 首次收到有效坐标即建立人工任务。
- 记录"上一次坐标"与"当前人工任务"要分开存。释放人工任务时只清任务，不清坐标记录，否则下一秒重发的同一点会被误判为新点击。
- **没有超时。** 人工任务只在两种情况下结束：操作手给出不同坐标，或到达后连续脱战满 10 秒。
- 到点后看裁判给的 `out_of_combat`：连续为 1 累计满 10 秒才释放；中途变为 0 则清零重计。计时只更新时间戳，不因裁判数据更新而重发导航目标。
- 出现新的操作手坐标时，到达计时与脱战计时一并清零。

### 9.3 与决策冲突

| 场景 | B 的行为 |
|---|---|
| 人工任务生效中，决策提交新目标 | 记为待执行的最新决策目标，不执行；决策的 action goal 保持未完成 |
| 人工任务生效中，决策目标恰好等于当前人工点 | 仍不释放、不提前成功 |
| 洞外收到新的操作手坐标 | 取消当前导航，改去新点；新点同样判区、必要时过洞 |
| 洞中收到新的操作手坐标 | 只记最新一条；当前洞照常走到对侧对正点、展开和ROTOR确认之后再去新点 |
| 洞中决策换目标 | 同上，只记最新，展开和ROTOR确认后执行 |
| 连续脱战满 10 秒 | 释放人工任务，取当时最新的决策目标按正常流程执行 |

交还后不判断"目标是否已满足"，直接把最新决策点交给导航；已经在点上时导航会立刻成功。

操作手到达人工点**不向决策发送任何成功通知**。

## 10. 返回语义

决策的一次导航调用只有成功和取消两种结束方式：

- 到达决策给的最终点 → action SUCCEEDED，等待节点返回 SUCCESS。
- 决策换目标、主动撤销或比赛结束 → action CANCELED，由发起取消的一方处理。
- 结果回来之前 → 等待节点一直返回 RUNNING，包括人工占用、尚未开始、普通导航、等折叠/展开确认和过洞。

B 没有 FAILED 终态，决策等待节点没有失败分支，不返回 FAILURE。操作手到点不代表决策到点，不报告决策成功。

折叠或展开始终不确认，B 保持在当前阶段，feedback.phase 始终为 2（过洞）；这属于卡住等待人工处理，B 持续发送当前目标命令直到反馈确认。

## 11. B 的树结构与节点类型

```text
ReactiveSequence(BRoot)
├─ ReadInputs                     SyncAction      读 odom/裁判/折叠/目标，更新运行时状态
└─ ReactiveFallback(比赛门控)
   ├─ ReactiveSequence(比赛中)
   │  ├─ MatchRunning             Condition
   │  ├─ ObserveOperator          SyncAction      只更新"已到点"与脱战计时
   │  ├─ ReactiveFallback(TargetPriority)
   │  │  ├─ Sequence(OperatorTask)
   │  │  │  ├─ HasOperatorTask            Condition
   │  │  │  ├─ ReactiveFallback(ReleaseOrKeep)
   │  │  │  │  ├─ ForceFailure(Sequence): OperatorClear10s → ConsumeOperator
   │  │  │  │  └─ Sequence: HasOperatorTask → SelectOperatorTarget
   │  │  └─ Sequence(DecisionTask): SelectDecisionTarget
   │  └─ ReactiveFallback(ExecuteTarget)
   │     ├─ ReactiveSequence(跨区过洞)
   │     │  ├─ NeedsTunnel        Condition       目标区 ≠ 当前区，或穿越未完成
   │     │  ├─ PrepareTunnel      SyncAction      算洞路线、定入口出口、校验折叠状态
   │     │  └─ Sequence(过洞全程)
   │     │     ├─ NavigateEntry          StatefulAction
   │     │     ├─ SetFollow              StatefulAction
   │     │     ├─ ReactiveFallback: Folded → RequestFold(StatefulAction)
   │     │     ├─ TraverseTunnel         StatefulAction
   │     │     ├─ ReactiveFallback: Unfolded → RequestUnfold(StatefulAction)
   │     │     ├─ SetRotor               StatefulAction
   │     │     └─ CompleteTunnel         SyncAction
   │     └─ ReactiveSequence(普通导航): HasTarget → SubmitOrMonitorNavigation
   └─ Standby                    常驻节点        不在比赛时取消自己的导航
```

节点类型的选择依据：

| 类型 | 用于 | 原因 |
|---|---|---|
| `SyncActionNode` | `ReadInputs`、`ObserveOperator`、`PrepareTunnel`、`CompleteTunnel`、`ConsumeOperator`、`Select*Target` | 单 tick 内完成，不跨帧保存状态 |
| `StatefulActionNode` | `NavigateEntry`、`TraverseTunnel`、`SetFollow`、`SetRotor`、`RequestFold`、`RequestUnfold`、`NavigateToPoint` | 需跨帧等待 action 结果或计时，等待期返回 RUNNING |
| `Condition` | `MatchRunning`、`HasOperatorTask`、`NeedsTunnel`、`Folded`、`Unfolded` | 只判断，返回 SUCCESS/FAILURE 控制分支 |
| 控制节点 | 各级 `ReactiveSequence` / `ReactiveFallback` / `ForceFailure` | 表达优先级与条件变化后的即时改道 |

`ForceFailure` 包住"释放人工任务"那一支，作用是释放完成后本帧继续往下走，而不是让 Fallback 判定成功。

仲裁不写在某个节点内部，就是 `TargetPriority` 这个 Fallback 的**分支顺序**：操作手分支在前，条件满足就进入；不满足才落到决策分支。人工任务的建立与释放分别由 `ReadInputs` 与 `ConsumeOperator` 完成，状态存在 B 的运行时数据里。

## 12. 运行时状态

B 自己持有，不放在树节点成员里，这样树被 halt 也不丢进度：

- 当前区域（含穿越期冻结标记）
- 人工任务：是否激活、目标坐标、到达时刻、连续脱战起点
- 上一次操作手坐标（用于去重，独立于人工任务）
- 当前导航：用途（普通/进洞/穿洞）、目标、goal handle、下发时刻
- 待执行的决策目标（人工占用期间暂存的最新一条）
- 待执行的操作手坐标（洞中暂存的最新一条）

## 13. 与 BBT 的差异（参考而非照抄）

沿用 BBT 的做法：几何判区思路、`point_inside_tunnel`、仅发出口对正点（`navigate_to_pose`）、按 goal UUID 取消、用 generation 区分同点重发、穿越开始后忽略新目标。

不照抄的四处：

| BBT 做法 | 本方案 | 原因 |
|---|---|---|
| `explicit_stop()` 发 `base_stop`、`base_spin(0)` 后再折叠/展开 | 不发速度，导航 SUCCESS 后直接折叠/展开 | 导航到点即停，速度接口要删 |
| 普通导航发 `/goal_pose` 看 `/nav_status`，仅穿洞用 action | 两者都用 Nav2 action | 统一接口，结果/取消/身份都明确 |
| `region_for_position` 在区域公共边界返回 -1，未知即拒绝 | 全覆盖分区，任意点有唯一 region | 已认可分区经 5 mm 网格校验，无空白 |
| `commit_target` 在 B 内部再做换点防抖；`HomeLatched` 也能释放人工任务 | B 不做防抖；释放条件只有连续脱战 10 秒 | 决策侧已有换点防抖；释放规则按本项目定义 |

## 14. 文件与配置布局

几何真源放 `src/sentry_decide/config/geometry/`（属于运行时要读的配置，不放 `docs/`）：

- `rmuc2027-region-partition.yaml`（区域划分，B 判区读它）
- `rmuc2027-region-validation.json`（生成时校验结果）
- `rmuc2027-region-map.png`、`rmuc2027-region-map.svg`（同一份数据的图）
- `points.yaml`、`tunnels.yaml`（已使用；对正点随洞配置保存，不依赖额外align_points.csv）

文件名保持原样，因为校验 json 里记录的是这三个文件的哈希。

配置迁移已完成：点、洞、区域从geometry加载，decision.yaml保存引用、战术参数和运行标定配置，不另维护内联点/洞副本。

## 15. 已完成的软件实施步骤

1. 建立 `config/geometry/`，搬入区域划分与点表、洞表，逐点核对。
2. 实现 B 节点：判区、路由、操作手处理、Nav2 action 客户端、折叠控制。
3. 实现 B 的执行树与 11 节的节点。
4. 实现决策 ↔ B 的 action 接口与决策侧等待节点。
5. 决策侧删除迁移后的旧路径：`NavAction`、`TunnelAction`、`op_goal`、`/current_region` 订阅、`operator_cmd_timeout_s`、以及 `Standby` 中直接取消导航和发速度的副作用。
6. 补回归测试并更新项目文档。

上述为已完成工作记录；后续主要为实机联合验收。当前Decision叶只传最终点和空途经数组，完整路线的决策编码尚待接入，B接口能力与策略接线须区分。

## 16. 验收

- 同区导航到点返回 SUCCESS，决策侧等待节点由 RUNNING 转 SUCCESS。
- 跨区过洞走完整流程：对正点→FOLLOW确认→折叠确认→`[中心, 出口]`→展开确认→ROTOR确认；洞中心不停车、不结束。
- `own_low→own_high` 实际经过两洞且中间经 `mid`。
- 45 个点位判区与点表 region 一致；蓝方镜像后名称语义不变。
- 洞中收到新决策点或新操作手点，当前洞照常走完、展开和ROTOR确认后才切换。
- 操作手占用期间决策目标只暂存、不执行、不误报成功。
- 到点后连续脱战满 10 秒交还决策；中途脱战中断则重新计时。
- 决策树重建不影响 B 正在执行的导航或过洞。
- B 全程不发布任何速度指令。

## 17. 明确不做

- 不设 FAILED 终态；不做失败重试、冷却、兜底路线。实车导航只有成功或运行中，B 不自行放弃任务。
- 折叠或展开始终未确认时，只保持当前机构状态，不自动来回切换。
- 不判断车位是否停稳，不补发速度。
- 不修改导航栈、A、C。
- 不恢复操作手 60 秒超时机制。
- 不新增任何"停车"语义的字段或指令。
