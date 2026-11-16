# B 导航执行器（NavigationExecutor）完整设计

## 1. 背景

项目为 RoboMaster 2027 哨兵上位机，ROS 2 Jazzy + BehaviorTree.CPP。当前导航与过洞逻辑散落在决策树里（`src/sentry_decide/src/bt_nodes.cpp` 的 `NavAction`、`TunnelAction`），区域靠订阅 `/current_region` 得到。本方案把导航物理执行整体迁出，形成一个独立的常驻执行器 B，决策只提交目标。

B 是导航与折叠的唯一驱动方。决策负责战术选择，A 负责裁判采购执行，C 负责自瞄。本次只做 B。

## 2. 已验证的现状事实

- 点表 45 个、洞表 6 条，都在 `src/sentry_decide/config/decision.yaml`。
- 洞的两端各有对正点，各绑定一个区域：`own_road` 与 `own_near` 连接 `own_low↔mid`，`own_far` 连接 `mid↔own_high`，`enemy_road` 与 `enemy_near` 连接 `enemy_low↔mid`，`enemy_far` 连接 `mid↔enemy_high`。
- 现有 `route_tunnels` 已经是"洞数优先"的最少洞搜索，且 `is_free_edge` 恒为 false，所有跨区移动都必须过洞。所以 `own_low→own_high`、`enemy_low→enemy_high` 必然经 `mid` 中转，这条不需要新增逻辑。
- 决策侧现在订阅 `/current_region` 作为当前区域（`src/sentry_decide/src/ports_adapter.cpp`）。这个来源是错的：导航只提供位姿，不提供区域。
- 旧代码有 `operator_cmd_timeout_s: 60.0`（`decision.yaml`、`rule_planner.cpp`），含义是操作手点 60 秒后失效。本方案删除。
- 已认可的区域划分在 `docs/field/rmuc2027-region-partition.yaml`，配套校验 `rmuc2027-region-validation.json` 与效果图。用它逐一校验现有 45 个点位的 region 标签，**45/45 全部一致**。
- 实测该划分的一个性质：`own_road` 洞中心 (9.32, 2.15) 属于 `mid`，而入口侧 (9.32, 3.2) 属于 `own_low`。也就是说**车在洞体内部时几何判区会中途翻面**。

## 3. B 的职责边界

B 负责：查点表、判区、选洞与跨区路线、操作手坐标处理、下发导航目标、发折叠与展开指令、驱动完整过洞流程、按结果回传决策。

B 不负责：战术决策、开火、采购、自瞄、速度控制。**B 不发布任何速度指令，`/cmd_vel` 与 `Twist` 不属于 B。** B 也不判断车是否停稳——导航返回成功即代表已到点且已停住。

## 4. 三类"点"必须分清

| 名称 | 来源 | B 的用法 |
|---|---|---|
| 决策目标点 ID | 决策 | 查表得坐标，作为一次 `NavigateToPose` 的目标 |
| 决策有序途经点 ID | 决策 | **本质仍是导航目标点**，B 按顺序逐个发 `NavigateToPose` |
| 洞中心 | 洞配置 | 全流程中**唯一真正的 Nav2 途经点**，只作为 `NavigateThroughPoses` 的中间位 |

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
- `phase` 保留，因为决策要据此禁火：在洞中或折叠过程中不能开火。

### 5.2 B 的订阅与发布

| 方向 | 接口 | 类型 | 用途 |
|---|---|---|---|
| 订阅 | `/odom` | `nav_msgs/Odometry` | map 系位姿，判区与区域记账 |
| 订阅 | `/referee/summary` | `rm2027_interfaces/RefereeSummary` | `map_target_x/y`、`referee_alive`、`out_of_combat`、`game_progress` |
| 订阅 | `/fold_state` | `std_msgs/UInt8` | 0 未知 / 1 折叠中 / 2 已折叠 / 3 展开中 / 4 已展开 |
| 发布 | `/fold_cmd` | `std_msgs/UInt8` | 1 折叠 / 2 展开 |
| Action 客户端 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | 对正点、决策目标点、决策途经点、操作手点 |
| Action 客户端 | `/navigate_through_poses` | `nav2_msgs/NavigateThroughPoses` | 穿洞，位姿数组 `[洞中心, 出侧对正点]` |
| Action 服务端 | 见 5.1 | 自定义 action | 决策提交目标、取消、拿结果 |

导航只用标准 Nav2 action。旧的 `/goal_pose`、`/nav_status`、`/nav_cancel`、`/cmd_vel` 不参与 B。

替换未完成的导航时，取消的是 B 自己那个 goal（按 goal handle 取消），不要用全局 cancel 话题：跨话题发送顺序不保证，全局 cancel 可能把刚下发的新目标一起清掉。

B 是独立节点，自带执行树与 tick，不挂在决策树下；决策重建不影响 B。

## 6. 区域判定

### 6.1 算法

```
odom(map 系) → 己方红: T⁻¹  /  己方蓝: T⁻¹∘S  →  referee_field 坐标
            → 查分层多边形 → region
```

`T` 来自 `decision.yaml` 的 `nav_to_field` 标定，`S(x,y) = (28-x, 15-y)`。

分类方法：按 `coverage_layers` 的 `order` 递增依次匹配，后匹配的层覆盖前面的；每层同时匹配原多边形和镜像多边形，镜像命中取该层的 `mirror_region`；镜像变换为 `p → (28-x, 15-y)`。该划分是全覆盖的，任意场内点都能得到唯一 region，不存在"未知"。

操作手坐标与机器人自身位姿**共用同一个判区函数**。

### 6.2 洞中例外

车正在穿越时必须冻结区域：以上洞时记录的出发侧为准，导航到出口成功后再一次性改成出口侧。理由是 6.1 实测到的翻面现象——若在洞中用几何判区，"区域变了"会误触发重规划。

### 6.3 旧代码要改的地方

删除对 `/current_region` 的订阅与使用，改为 6.1 自算。

## 7. 跨区路由

用洞表两端 `align_region` 做区域图搜索，洞数最少优先。已保证 `own_low↔own_high`、`enemy_low↔enemy_high` 必经 `mid`，无需额外限制。起点区域取 6.1/6.2 的当前区域，终点区域取目标点或操作手点所属区域。

## 8. 过洞流程

以"去 P2，中途过两洞"为例：

1. `NavigateToPose` 到第一洞**本侧**对正点，等结果。
2. 结果 SUCCESS（已到点且已停），立刻发 `/fold_cmd=1`。
3. 等 `/fold_state == 2`（已折叠）。
4. 一次 `NavigateThroughPoses`，位姿数组 `[洞中心, 对侧对正点]`。中心只约束路径走向，不在中心结束、不在中心做判断、不在中心停车。
5. 结果 SUCCESS，立刻发 `/fold_cmd=2`。
6. 等 `/fold_state == 4`（已展开），把当前区域改成出口侧，本次穿越结束。
7. 重复 1–6 过第二洞。
8. `NavigateToPose` 到 P2。

没有"等待停稳"、"发零速度"、"在洞中心停车"这些步骤。入口对正点必须取**绑定到当前区域的那个**，不能按距离就近选。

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
| 洞中收到新的操作手坐标 | 只记最新一条；当前洞照常走到对侧对正点、展开确认之后再去新点 |
| 洞中决策换目标 | 同上，只记最新，展开后执行 |
| 连续脱战满 10 秒 | 释放人工任务，取当时最新的决策目标按正常流程执行 |

交还后不判断"目标是否已满足"，直接把最新决策点交给导航；已经在点上时导航会立刻成功。

操作手到达人工点**不向决策发送任何成功通知**。

## 10. 返回语义

决策的一次导航调用只有成功和取消两种结束方式：

- 到达决策给的最终点 → action SUCCEEDED，等待节点返回 SUCCESS。
- 决策换目标、主动撤销或比赛结束 → action CANCELED，由发起取消的一方处理。
- 结果回来之前 → 等待节点一直返回 RUNNING，包括人工占用、尚未开始、普通导航、等折叠/展开确认和过洞。

B 没有 FAILED 终态，决策等待节点没有失败分支，不返回 FAILURE。操作手到点不代表决策到点，不报告决策成功。

折叠或展开始终不确认，B 保持在当前阶段，feedback.phase 始终为 2（过洞）；这属于卡住等待人工处理，B 不自行解开、不回退、不重试。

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
   │     │  └─ ReactiveFallback(过洞执行)
   │     │     ├─ ReactiveSequence(已到出口): Unfolded → CompleteTunnel
   │     │     ├─ ReactiveSequence(进洞): NavigateEntry → Folded → RequestFold
   │     │     └─ TraverseTunnel  SyncAction      发 [中心, 出口] 并等待
   │     └─ ReactiveSequence(普通导航): HasTarget → SubmitOrMonitorNavigation
   └─ Standby                    常驻节点        不在比赛时取消自己的导航
```

节点类型的选择依据：

| 类型 | 用于 | 原因 |
|---|---|---|
| `SyncActionNode` | `ReadInputs`、`ObserveOperator`、`PrepareTunnel`、`TraverseTunnel`、`CompleteTunnel`、`ConsumeOperator`、`Select*Target` | 单 tick 内完成，不跨帧保存状态 |
| `StatefulActionNode` | `NavigateEntry`、`SubmitOrMonitorNavigation`、`OperatorClear10s` | 需跨帧等待 action 结果或计时，等待期返回 RUNNING |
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

沿用 BBT 的做法：几何判区思路、`point_inside_tunnel`、`nav_through_poses` 提交洞内位姿、按 goal UUID 取消、用 generation 区分同点重发、穿越开始后忽略新目标。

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
- 后续并入的 `points.yaml`、`tunnels.yaml`、`align_points.csv`

文件名保持原样，因为校验 json 里记录的是这三个文件的哈希。

配置迁移分两步：先搬文件并逐点核对，确认 45 个点坐标与 region 完全一致；再在实现 B 时把 `decision.yaml` 里的内联点表、洞表改成引用这份真源，`decision.yaml` 只保留战术参数（阈值、阶段、掩码等）。中间不保留两份真源。

## 15. 实施顺序

1. 建立 `config/geometry/`，搬入区域划分与点表、洞表，逐点核对。
2. 实现 B 节点：判区、路由、操作手处理、Nav2 action 客户端、折叠控制。
3. 实现 B 的执行树与 11 节的节点。
4. 实现决策 ↔ B 的 action 接口与决策侧等待节点。
5. 决策侧删除迁移后的旧路径：`NavAction`、`TunnelAction`、`op_goal`、`/current_region` 订阅、`operator_cmd_timeout_s`、以及 `Standby` 中直接取消导航和发速度的副作用。
6. 补回归测试并更新三份项目文档。

## 16. 验收

- 同区导航到点返回 SUCCESS，决策侧等待节点由 RUNNING 转 SUCCESS。
- 跨区过洞走完整流程：对正点→折叠确认→`[中心, 出口]`→展开确认；洞中心不停车、不结束。
- `own_low→own_high` 实际经过两洞且中间经 `mid`。
- 45 个点位判区与点表 region 一致；蓝方镜像后名称语义不变。
- 洞中收到新决策点或新操作手点，当前洞照常走完、展开后才切换。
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