# 观测结构复核与 v2 候选

> 实现收口：2026-11-25 用户要求一次性完成设计。当前实现默认值与训练预算统一以 [完整 HRL 首版总方案](rl_training_implementation_spec.md) 及其配套 JSON 为准；本文保留先前讨论和来源记录，若有“待定”或旧值冲突，以总方案为准。设计收口不表示代码、运行验收或正式训练已经完成。
2026-11-25 最新决定：连续数值直接保留观测合同定义的原值和原单位，坐标保留原坐标；不做额外缩放、归一化、标准化或数值裁剪。此前的固定尺度、区间和尺度常数提案全部取消。枚举 one-hot、二值/有效位、未知值识别继续保留；现有合同已单独定义的热量比例字段保持其定义，不额外缩放。此决定不授权改变既有坐标转换、外部观测合同或受保护执行器。


更新日期：2026-11-24。

状态：用户已确认 v10-105 观测方案作为下一版设计基线；模型 schema 尚未实现或部署。本文档记录方案，不授权继续修改 A/B/C、转接桥或运行配置。

## 1. 当前分层与主要问题

### 1.1 当前实际链路

1. **当前稳定状态**：桥接收 310 字节、116 个数据字段的 `sentry_ref` 快照并发布给 A；A 的 `/referee/state` 提供己方视角业务状态，含己方 17mm 热量、热量上限、基础冷却率和冷却增益。当前观测 schema 为 `sentry-obs-v10-105`（105 维）。见 `src/ros2_libxr/include/ros2_libxr/referee_pack.hpp`、`src/rm2027_interfaces/msg/RefereeState.msg` 和 `src/sentry_decide/config/observation_schema.json`。
2. **最近事件**：payload 末尾只有 latest_event_id、param_1、param_2，表示最近一次全局事件；没有事件序号、来源时间、到达时间或待处理队列。见 docs/communication_design.md:48-49、:167-169 和 src/rm2027_interfaces/msg/RefereeState.msg:543-552。
3. **命令回执**：A 按 request_id 返回业务终态；B 的 action feedback/result 表示导航阶段和最终到达/取消；C 的 receipt 只表示收到命令。见 docs/communication_design.md:184、:203、:219-226、:442。
4. **奖励与评估真值**：RL I/O v1 明确不定义奖励；奖励必须由真实事件归因，不能用到点、靠近或重复发意图代替。见 docs/rl_io_contract.md:3、docs/roadmap.md:135。
5. **模型入口**：RL I/O v1 把 A/B/C 输出组合成五帧观测，A 的当前值、最近事件和最近 A 结果仍位于同一层。见 docs/rl_io_contract.md:5-135。

### 1.2 主要问题

- **当前事实与事件快照混用**：latest_event_* 连续重复不能计作多次事件；它也缺少可靠游标，无法证明两个采样之间没有漏事件。见 docs/rl_io_contract.md:178。
- **整帧有效不等于逐字段有效**：referee_alive=false 时其他字段可能是最后已知值，当前合同只能整帧失效，不能表达部分字段陈旧。见 src/rm2027_interfaces/msg/RefereeState.msg:15-16 和 docs/rl_io_contract.md:137。
- **来源新鲜度不可得**：A 状态不传服务器同步时间、桥发布时间或事件接收时间；适配层本地接收年龄不代表服务器源年龄，且旧雷达序号和源年龄已删除。见 src/rm2027_interfaces/msg/RefereeState.msg:7 和 docs/communication_design.md:175。
- **位置未知表达不足**：协议没有位置置信度、position_known 或 visible；当前网络时间戳也不能替代来源年龄。见 src/rm2027_interfaces/msg/RefereeState.msg:261 和 docs/communication_design.md:175。
- **前哨控制在现行 A 消息中不是完整五态**：两端各只有己方视角 0/1/2，而事件参数给出红/蓝临时或完全；仅凭“本队未控制”不能区分对方完全、对方临时或中立。见 src/rm2027_interfaces/msg/RefereeState.msg:207-217、:507-515。
- **建筑生命周期与控制权需分开**：HP、实体归属、控制状态和机制是不同事实，HP=0 不能单独触发恢复或结束任务。见 docs/roadmap.md:118。
- **回执与成功语义容易越界**：A SUCCEEDED 不能证明兑换由该请求独立造成，FAILED 也不能证明窗口外不会成功，target_value=0 还不一定代表真正下发零目标。见 docs/communication_design.md:203-205。
- **终局结果并非当前字段**：game_progress=5 只表示结算阶段，当前 112 字段没有胜负、比分或正式赛果。见 src/rm2027_interfaces/msg/RefereeState.msg:24-25 与 docs/communication_design.md:61-169。
- **持久开局事实没有独立命名空间**：固定开局和首次毁站事实需跨切档、复活保持；现行稳定状态没有已实现的本局持久字段。见 docs/roadmap.md:117。
- **本地执行状态不能冒充物理事实**：C receipt 不是命中、射速或实际开火；B 成功只表示最终决策点到达。见 docs/communication_design.md:442 和 docs/roadmap.md:13。

## 2. 推荐四层命名空间

四层都必须带 contract_version 和独立有效性；任何一层都不能改写另一层的含义。

| 命名空间 | 内容 | 更新方式 | 可否直接进入模型 | 关键约束 |
|---|---|---|---|---|
| stable_state | A 当前业务快照、B 当前位姿/阶段、可用时的 C 当前命令状态 | 周期采样或状态变化 | 通过白名单、mask 和年龄门控后可 | 只表示当前可确认事实或明确的最后已知值 |
| recent_events | 最近事件快照；有上游游标时扩展为有界、去重的事件序列 | 事件追加 | 仅可作上下文，不直接当奖励 | 不以重复快照制造事件；无法证明完整时标 history_complete=false |
| command_ledger | request_id/generation、发送、A/B/C 回执或终态、observed_value | 按请求生命周期写入 | request_id 和原始时间不进入；规范化状态可进 | 回执只证明消息边界内的既定语义，不自动成为物理成功或奖励 |
| reward_truth | 正式赛果、官方事件、规则计算结果及来源 | 独立事件/赛后结果写入 | 不作为当时状态特征；供奖励、评估和训练标签使用 | 缺证据即 invalid，不由 HP、位置、回执或策略意图反推 |

实现优先级固定为：先保证四层不混写，再补来源元数据和 mask，最后才增加特征。模型适配器应只接收 stable_state 和经过语义定义的事件上下文；command_ledger 与 reward_truth 通过关联 ID 分别供业务完成判断和奖励计算。

## 3. 最小 v2 观测候选与字段分组

下面是合同形状，不是要立刻新增 ROS 消息。可由决策侧适配器生成的部分可先实现；标为“新数据源”的字段必须等上游提供，当前保持 absent/null，不能以 0 代替。

~~~text
ObservationBundleV2
├─ meta
│  ├─ contract_version
│  ├─ bundle_seq                    # 本地观测序号，仅排序/去重
│  ├─ received_monotonic_ns
│  └─ frame_mask
├─ stable_state
│  ├─ source                         # REFEREE_A / B / C / ELECTRIC_TELEMETRY
│  ├─ source_seq? source_time_ns?    # 有来源才填，否则 null
│  ├─ received_time_ns, age_ms       # 本地接收；不得冒称源年龄
│  ├─ field_mask                     # 标量及数组逐元素
│  ├─ frame
│  ├─ self
│  ├─ allies[3]                      # id=1,3,4
│  ├─ enemies[4]                     # id=1,3,4,7
│  ├─ outposts[2]                    # physical_side=R,B
│  ├─ bases
│  ├─ economy_damage
│  └─ operator_target
├─ recent_events
│  ├─ latest_snapshot{id,param_1,param_2,valid,source_seq?,source_time_ns?}
│  └─ observed_ring[]                # 有游标才可称为完整事件序列
├─ command_ledger
│  ├─ a_requests[]                   # request_id,operation,target,terminal,observed,mask
│  ├─ b_requests[]                   # generation,phase,terminal
│  └─ c_requests[]                   # generation,receipt_ack
└─ reward_truth
   ├─ provenance                     # OFFICIAL_RESULT / OFFICIAL_EVENT / RECONSTRUCTED
   ├─ official_outcome
   ├─ reward_events[]
   └─ valid, match_key?
~~~

### 3.1 stable_state：A 可基于已有数据整理的稳定状态

这些字段已存在于 A 当前语义中，适配层只能分组、规范化和维护 mask，不能补造新物理量：

- frame：game_progress、stage_remain_time、referee_alive。见 src/rm2027_interfaces/msg/RefereeState.msg:12-26。
- self：level、HP/max HP、弹量、姿态、强化、六个姿态计时、脱战、经济、购买资格和累计兑换。见 src/rm2027_interfaces/msg/RefereeState.msg:28-86。
- allies：id=1/3/4 的位置、HP、剩余累计弹量；id=7 的 HP 使用 self.remain_hp，不重复。见 src/rm2027_interfaces/msg/RefereeState.msg:89-101、:238-253、:325-331 和 docs/rl_io_contract.md:171。
- enemies：id=1/3/4/7 的位置、HP、弹量、Buff、主要状态和姿态。见 src/rm2027_interfaces/msg/RefereeState.msg:255-315。
- outposts：R/B 的 HP、增益点、控制、机制及时间；原始字段必须保留。见 src/rm2027_interfaces/msg/RefereeState.msg:106-112、:193-217、:369-391。
- bases：双方基地 HP、防御状态、阵地控制、护盾、机制和操作手目标。见 src/rm2027_interfaces/msg/RefereeState.msg:89-103、:333-365、:554-558。
- economy_damage：金币、控制度、双方总伤害、科技核心和 Buff。见 src/rm2027_interfaces/msg/RefereeState.msg:119-131、:283-331、:393-447。

规范化规则：离散值保持类别；已知 0 保持有效；未知哨兵转 valid=false；位置没有 valid 来源时 position_valid=false。已知 65535 和 255 的语义见 src/rm2027_interfaces/msg/RefereeState.msg:274、:278、:305、:309。

### 3.2 recent_events

- 当前阶段只保证 latest_evenate 单值快照；准确的字段名是 latest_event_id/param_1/param_2，无 event_seq/source_time。
- 适配层可维护“观察到过的快照 ring”并去重，但必须设 history_complete=false；它不能作为奖励完整事件源。
- v2 只有上游提供 event_seq、source_time 和跨重连的稳定游标后，才允许 ring 参与失序拒绝、漏事件检测和奖励归因。
- 事件参数按事件 ID 解析；前哨控制变化事件是 5/6，参数 1/2/3/4 分别是红临时、红完全、蓝临时、蓝完全。见 src/rm2027_interfaces/msg/RefereeState.msg:507-515。

### 3.3 command_ledger

- A：保留 request_id、operation、target_value、observed_value、SUCCEEDED/FAILED；增加 target_valid 和 failure_reason_known（当前通常为 false），不得把状态 0 默认值解释成发送过零目标。
- B：保留 goal/generation、phase、RUNNING/SUCCEEDED/CANCELLED；SUCCEEDED 只代表最终决策点到达。
- C：保留 command generation 和 receipt，receipt_ack 只能是 ACK/NONE；实际开火、射击状态和命中另属新遥测/奖励证据。

C 的命令、回执和接口现状见 docs/communication_design.md:425-446；B 的阶段与终态见 docs/communication_design.md:219-226。

### 3.4 reward_truth

奖励/评估记录应至少包含 truth_type、match_key、event_id、actor_id、physical_side、target_id、source_seq/source_time（可用时）、valid 和规则版本。正式赛果与奖励事件必须来自上游正式来源；RECONSTRUCTED 只能用于分析，输入训练前需另行批准。

## 4. 必须补充的阻断项

### 4.1 双方两座前哨的五态与 UNKNOWN

候选控制枚举为：OWN_FULL、OWN_TEMP、ENEMY_TEMP、ENEMY_FULL、NEUTRAL、UNKNOWN。这里的 OWN/ENEMY 以当前机器人为参照，physical_side 始终是 R/B。

这不是说当前字段已经能无损派生它：

- 当前 A 的每个物理侧只有己方视角 0/1/2；“2=己方未控制”不能自动判成中立，也不能区分对方临时与对方完全。见 src/rm2027_interfaces/msg/RefereeState.msg:207-217。
- EVENT_R/B_OUTPOST_CONTROL_CHANGED 能给出红/蓝临时/完全，但当前只有最新一条事件，缺少事件序号和时间。见 src/rm2027_interfaces/msg/RefereeState.msg:507-515、:543-552。
- 因此 v2 在任何证据冲突、链路失效或事件可能漏收时输出 control_state=UNKNOWN，control_valid=false；保留 raw_control、gain_state、hp、mechanism_* 供诊断。
- 若赛事语义不存在 NEUTRAL，该枚举在 schema 中保留但永不产生，避免以后版本兼容性改动；不得把 raw 2 自动填成 NEUTRAL。

### 4.2 前哨生命周期

生命周期使用 ACTIVE、DESTROYED、STOPPED、UNKNOWN，与控制五态正交。证据来源分别是 HP、EVENT_OUTPOST_DESTROYED 和 EVENT_ENEMY_OUTPOST_STOPPED。见 src/rm2027_interfaces/msg/RefereeState.msg:499、:535。

必须遵守：

- HP=0 不能单独结束恢复或阵地任务，也不能在没有生命周期事件/明确约定时直接推导 DESTROYED。见 docs/roadmap.md:118。
- 新局恢复、复活、重连后由事件重放或权威快照恢复生命周期；证据不足时从 UNKNOWN 开始，不从上一局沿用。

### 4.3 正式赛果

增加 official_outcome{valid,winner,ally_score,enemy_score,rule_version,source_seq?,source_time_ns?}。当前 game_progress=5 只表示结算，不等于已经有正式胜负；现有字段表也没有胜负和可比分的完整结果。见 src/rm2027_interfaces/msg/RefereeState.msg:24-25、docs/communication_design.md:61-169。

缺少正式赛果时 valid=false，禁止从最终 HP、最后事件、得分代理或各方回执推断训练真值。官方终局数据需新数据源。

### 4.4 字段有效性与年龄

统一使用 ValidValue 语义：value 为 null、valid=false，或逐元素 mask=false。现行哨兵值在适配层转换，但不得改写线上字段语义。

- frame：referee_alive=false 视为当前动态字段整帧失效；若保留最后已知值，必须标 stale。见 src/rm2027_interfaces/msg/RefereeState.msg:15-16、docs/rl_io_contract.md:137。
- entity：HP、弹量、主要状态、姿态和位置分别要 mask，不能用一个 valid 覆盖整台机器人。见 docs/rl_io_contract.md:175-176。
- source：source_seq/source_time_ns 只有来源提供时才有效，分别用于乱序拒绝和源年龄。见 src/rm2027_interfaces/msg/RefereeState.msg:7。
- age：received_time_ns 和 age_ms 可由适配层根据本地单调时钟计算，只表示本地协议/传输年龄；source_age_ms 仅在来源时间可信时计算。当前 local age 不能支持服务器新鲜度结论，见 docs/communication_design.md:175。

### 4.5 持久开局事实

增加本局作用域的 opening_facts：

~~~text
opening_facts
├─ match_key? / session_provenance
├─ initial_enemy_physical_side
├─ required_initial_route
├─ first_destroy_event_ref?
├─ first_destroy_confirmed
├─ opening_complete
└─ valid
~~~

事实应跨决策树切档和复活保持；只有明确新局边界才能清空。到点、开机 HP=0 和阵地控制码不能代替首次毁站证据。见 docs/roadmap.md:117-119。

当前没有正式 match_id，不能用进程启动或时间戳伪造官方局标识。无官方 match_key 时只能生成明确标为 LOCAL_SESSION 的临时 key；跨进程持久化启用前必须得到可解释的新局边界或新数据源。current 116 字段不足以证明跨进程重连仍属同一局。

## 5. 高价值补充与明确不进模型

### 5.1 高价值补充

1. **基地分组**：将 HP、防御状态、阵地控制、护甲/护盾、机制分开并逐字段 mask；当前己方和敌方字段方向不同，不能只合并成单一“基地状态”。见 src/rm2027_interfaces/msg/RefereeState.msg:333-365。
2. **队友/敌方结构化**：使用稳定 ID 数组和逐元素 mask；不能把缺项压缩后错位。当前数组顺序见 src/rm2027_interfaces/msg/RefereeState.msg:5-6、:238-315。
3. **执行器 generation**：B/C 的旧 generation 回执晚到必须被拒绝；只允许当前 request 更新 command_ledger。B/C 语义见 docs/communication_design.md:219-226、:442-446。
4. **己方武器热量**：A 已收到 `self_17mm_barrel_heat`、`self_shooter_barrel_heat_limit`、`self_shooter_barrel_cooling_value`、`self_cooling_buff`。v10-105 只使用当前 17mm 热量与热量上限，编码为有效位和热量比例；冷却率、冷却增益由 A 继续接收但不进入首版模型。未知值约定见第 8 节。射速和实际开火不能由 C 回执推导，见 docs/communication_design.md:442。

### 5.2 明确不进模型

- request_id、generation、source_seq 和原始时间戳只用于关联、去重、排序和 mask；不得成为策略特征。
- referee_alive 作为整帧门控，不作为普通奖励或独立战术特征；见 docs/rl_io_contract.md:137。
- latest_event_* 的快照重复不作为新事件；没有完整事件游标时不能作奖励真值。
- A/B/C 回执、到达成功和命令发送成功不得作为即时奖励或物理成功标签。见 docs/roadmap.md:13、:135。
- official_outcome 和 reward_truth 只在评估、回放和奖励计算使用，不回灌为当时策略可用的未来信息。
- 未知队友/敌方位置不输入伪造坐标；未知 HP/弹量/状态不输入语义零值。见 docs/rl_io_contract.md:175-176。
- 重复量不重复输入：`ally_7_hp` 使用 `remain_hp`；不输入 `damage_difference`，以双方总伤害为完整来源。见 docs/rl_io_contract.md:171。
- 冷却率和冷却增益、底盘功率、缓冲能量、电容、复活进度、实际射速和实际射击状态首版不进入模型。热量数据未知时必须由有效位屏蔽，不能作为有效零值进入训练数据；v10-105 语义见第 8 节。

## 6. 迁移与回放验收

### 6.1 迁移顺序

1. 先建立 v10-105 适配层和并行输出，保持 v1 原语义；不得给旧字段换标签冒充 v2。见 docs/roadmap.md:84。
2. 在现有 A/B/C 消费侧整理 stable_state、recent_events、command_ledger；这些操作不改变受保护接口。
3. 本地计算 received_time/age 和已知 sentinel 的 mask，先验证输入不伪新鲜、不伪零。
4. 对 outposts 先保留 raw 三值控制并输出 control_state=UNKNOWN；只有权威事件游标或确认后的规则能证明时，才产生具体态。
5. 接入 opening_facts 时先限定为内存本局事实；跨进程持久化等待明确 match key/新局边界证据。
6. 正式赛果、完整事件序列、队友位置来源 age 和其余新电控遥测分别作为新数据源立项；不能把它们写成 A 已能提供的字段。热量四字段已由 A 接收，但 v10-105 模型适配仍待实现和验收。
7. 最后才训练/评估。正式训练仍暂停；已确认的奖励设计 v1 作为当前基线，任何奖励变更和训练配置仍需单独明确。见 docs/roadmap.md:95、:135、[rl_reward_design.md](rl_reward_design.md)。

### 6.2 回放验收矩阵

| 用例 | 输入 | 必须观察 |
|---|---|---|
| 帧失效 | referee_alive=true 后接 false | stable_state 动态字段标记 stale/invalid；旧值不成为新事实 |
| 字段 mask | 敌 HP 为 0 和 65535 各一槽；状态为 255 | HP=0 valid=true 且数值为零；哨兵值分别 valid=false |
| 位置未知 | 四敌位中一槽无 position_known | 只该槽及坐标 invalid，其他槽不受影响 |
| 源年龄 | 旧 source_time 的新到达帧；未来时间帧；无 source_time 帧 | 前两者拒绝/失效；无来源时只报告 local age，source_age 为 unknown |
| 事件重复 | 连续五帧同一 event tuple | 新事件计数为 0；快照可保持但 reward_event 不追加 |
| 事件乱序/漏失 | event_seq 回退；event_seq 跳号 | 回退拒绝；跳号标 history_complete=false，相关奖励 invalid |
| 前哨五态 | 两种视角、R/B、四类参数、raw 2 冲突、未知链路 | 五态只在证据充分时产生；raw 2 不自动成为 NEUTRAL；冲突输出 UNKNOWN |
| 前哨生命周期 | HP=0 无事件；destroy/stopped 事件；新局 | 无事件不造 DESTROYED；事件按物理侧更新；新局清空 |
| A 回执 | SUCCEEDED、FAILED、target_value=0、迟到成功 | 不将 A 成功独立记为奖励；不可表达的 target 标 target_valid=false；迟到结果只更新原 request |
| B/C generation | 旧 generation 的 B result 与 C receipt 晚到 | 当前 action/ack 不变；旧结果进入审计而非完成当前请求 |
| 正式赛果 | 进入结算但无 outcome；outcome 重复/乱序；rule_version 不同 | valid=false 不推断；重复去重；版本不符拒绝或隔离 |
| 持久开局 | 首次毁站后切档、复活、树重建；决策进程重启且无 match_key | 前三种保持 opening_complete；无官方 match_key 不得宣称安全跨进程恢复 |
| 武器热量未知 | 热量或上限无效、热量上限为 0、或裁判帧失效 | `self_weapon_heat_known=0`；比例槽只是占位，不解释成冷却完成或有效零热量 |
| 其余新遥测缺失 | 不提供冷却率/增益、功率、缓冲、电容、复活进度、射速、射击状态 | 这些字段不进入 v10-105 模型，也不以 0 伪造状态 |

### 6.3 验收门槛

- 所有 replay 结果必须能指出输入来源、adapter 版本、事件游标状态、输出 mask 和拒绝原因。
- 同一输入重复执行必须产生相同 stable_state、command_ledger 终态和 reward_truth 去重结果。
- v1 与 v2 可并行比较；任何 v1 未定义语义不得被 v2 补造。
- 只有 source seq/time 可用的通道才能声称乱序检测或服务器年龄；否则验收结果必须明确标为 LOCAL_ONLY。

## 7. 受保护模块边界与另行授权

本文件只新增设计文档。根规则明确禁止在无单独授权时修改转接桥 src/ros2_libxr、A/B 执行器及其接口、执行树和运行配置；见 AGENTS.md:5-9，docs/communication_design.md:175 附近的保护提示以及 docs/roadmap.md:7。

因此：

1. 本轮仅记录观测方案，不改 RefereeState/RefereeSummary、桥载荷、A/B/C 接口、执行树、配置或测试夹具。四个己方武器热量字段已在先前明确授权后接入 A；该次授权不代表继续修改受保护模块。
2. 若先在决策适配层落地，只能消费现有发布字段并使用本地 mask/age；这也需要该适配层修改得到明确任务授权。
3. 若要向上游增加 source_seq/source_time、完整事件序列、正式赛果、match key 或新的电控遥测，应先形成具体 wire/schema 提案，逐项取得授权；不得把本文候选当作接口批准。
4. 若需要改变 A 的输出字段或 B/C feedback/result，须按模块分别说明兼容性、升级顺序、回滚方法和电控/真实执行器验收，再次取得用户明确授权。
5. 正式赛果、奖励定义、训练配置和训练数据导出不属于本次文档授权；仍按 docs/roadmap.md:95、:135 单独审批。

## 8. 已确认的观测版本：v10-105

2026-11-24 至 2026-11-25，用户确认以下字段选择与编码作为下一版观测设计基线：“确认”限定于观测语义；现行 `sentry-obs-v9-103` 不变，RL I/O Contract v1 继续冻结。v10 将旧 schema 的 `damage_difference` 替换为 v1 列出的 `total_damage_ally`、`total_damage_enemy`，移除 v1 未列出的 `in_combat`，再追加两个武器热量字段。新版本需要单独实现、训练和验收。

### 8.1 维度与顺序

[连续字段尺度候选表](rl_preprocessing_scales.md)已撤回，不再作为待确认配置。

2026-11-25，用户确认单字段缺失处理：连续字段未知时，模型数值输入填 `0`，同时对应 `valid/known=0`；真实零值对应 `valid/known=1`。枚举未知时使用独立 `UNKNOWN` 类别。优先复用已有有效位；缺少有效位的字段先列清单，再确定编码，不自动增加外部观测槽位。先识别缺失，已知值保留原值，不能把 `-1`、`65535` 等未知哨兵当正常值裁成端点。有效位必须来自字段定义或可靠来源，不能凭默认零值推断。

用户随后确认：连续字段缺少有效位时，允许在模型预处理阶段由明确哨兵或可靠来源追加有效位，不新增外部序列化槽位。必须明确派生来源、特征展开顺序及模型版本；若现有输入无法判断缺失，则保留为接入缺口，不凭默认值猜测。

2026-11-25，用户最终决定取消数值缩放，取代此前固定尺度及超界裁剪的讨论结论。

| 字段组 | 可复用的有效性来源 / 待核对事项 |
|---|---|
| 自身位置 | `pose_known`；具体覆盖的字段须按编码来源核对 |
| 队友相对位置 | `mate_*_position_known`；不自动用作队友 HP 有效位 |
| 敌方相对位置 | `enemy_*_known`；不把 `visible` 当位置有效位的替代 |
| 前哨 HP/控制 | 已有 `own_outpost_known`、`enemy_outpost_known`；各位覆盖范围须核对，不自动扩大 |
| 武器热量比例 | `self_weapon_heat_known` |
| 距离、数据年龄 | 缺少统一显式有效位；逐字段核对未知哨兵及其来源，暂不新增槽位 |
| 队友 HP、其余连续遥测 | 无配套有效位的字段逐项核对；整帧有效不自动保证每个字段有效 |
| 自瞄目标槽 | `aim_count`、槽索引和 `tracking` 的具体语义须核对；槽存在不自动保证距离/方位均有效 |


- 现有 schema 有 103 个槽位；`damage_difference` 原来占一个槽，按 RL I/O v1 替换成 `total_damage_ally`、`total_damage_enemy` 两个字段后增加一个槽；移除 `in_combat` 减少一个槽；再追加两个热量字段，序列化宽度为 105（索引 0..104）。
- 索引 103：`self_weapon_heat_known`。热量、上限有效，上限大于 0，且裁判帧有效时为 1，否则为 0。
- 索引 104：`self_17mm_heat_ratio`，定义为 `self_17mm_barrel_heat / self_shooter_barrel_heat_limit`。保留大于 1 的值表示超限；不把比例硬截到 1。
- 最近 5 帧序列化张量为 `5 x 105`。索引 0、1 的 `seq`、`stamp_ms` 继续只作元数据，不作为策略特征；因此 one-hot 和派生有效位展开前每帧有 103 个策略字段，基础张量为 `5 x 103`；这不是最终 MLP 输入宽度。展开后的五帧按从旧到新顺序拼接，再附加当前 Goal one-hot；实际宽度须按版本化特征清单计算。不额外注入速度、变化率或冷却斜率。
- schema 标识为 `sentry-obs-v10-105`。模型包、训练数据、预处理和推理端必须使用同一 schema hash；v9 模型不得接收 v10 向量。
- 输入 MLP 前，枚举字段按类别 one-hot；二值字段和 known/valid 标志保持 `0/1`。连续数值保留原值和原单位，不做额外缩放、归一化、标准化或裁剪；不使用训练运行均值/方差。已定义的热量比例保留大于 `1`。one-hot 会扩展网络实际接收的输入宽度，但不改变 105 个序列化槽位及其顺序。
- v10 保留现有 schema 中不变字段的相对顺序；在 `enemy_control_degree` 后放置 v1 的双方总伤害字段，移除 `in_combat`，前两个元数据槽仍在索引 0、1。字段按序如下（索引 0..104）：

```text
0 seq                    1 stamp_ms               2 t_match_s
3 phase_remain_s         4 phase                  5 hp
6 hp_max                 7 shots                  8 coins
9 alive                 10 pose_known            11 pos_x
12 pos_y                13 region                14 nav_state
15 ref_age_ms           16 radar_state           17 radar_age_ms
18 aim_age_ms            19 own_base_hp           20 enemy_base_hp
21 ally_control_degree   22 enemy_control_degree  23 total_damage_ally
24 total_damage_enemy    25 posture               26 posture_strengthened
27 posture_remain_s      28 out_of_combat         29 fortress_allowance
30 team_allowance_exchangeable 31 remote_ammo_times 32 remote_hp_times
33 supply_zone_active    34 small_energy_state    35 big_energy_state
36 highland_gain         37 supply_rfid           38 own_outpost_rfid
39 enemy_outpost_rfid    40 base_rfid             41 fortress_rfid
42 dist_home             43 dist_nearest_enemy    44 action_age_s
45 switch_count_5s       46 own_outpost_known    47 own_outpost_hp
48 own_outpost_control   49 enemy_outpost_known  50 enemy_outpost_hp
51 enemy_outpost_control 52 mate_1_position_known 53 mate_1_hp
54 mate_1_dx_map         55 mate_1_dy_map        56 mate_3_position_known
57 mate_3_hp             58 mate_3_dx_map        59 mate_3_dy_map
60 mate_4_position_known 61 mate_4_hp             62 mate_4_dx_map
63 mate_4_dy_map         64 enemy_1_known        65 enemy_1_visible
66 enemy_1_dx_map        67 enemy_1_dy_map       68 enemy_3_known
69 enemy_3_visible       70 enemy_3_dx_map       71 enemy_3_dy_map
72 enemy_4_known         73 enemy_4_visible      74 enemy_4_dx_map
75 enemy_4_dy_map        76 enemy_7_known        77 enemy_7_visible
78 enemy_7_dx_map        79 enemy_7_dy_map       80 aim_count
81 aim_0_tracking        82 aim_0_robot_id       83 aim_0_distance_m
84 aim_0_bearing_camera  85 aim_1_tracking      86 aim_1_robot_id
87 aim_1_distance_m      88 aim_1_bearing_camera 89 aim_2_tracking
90 aim_2_robot_id        91 aim_2_distance_m     92 aim_2_bearing_camera
93 aim_3_tracking        94 aim_3_robot_id       95 aim_3_distance_m
96 aim_3_bearing_camera  97 aim_4_tracking      98 aim_4_robot_id
99 aim_4_distance_m     100 aim_4_bearing_camera 101 faction
102 purchase_pending    103 self_weapon_heat_known
104 self_17mm_heat_ratio
```

- 上述列表以现有 `src/sentry_decide/config/observation_schema.json` 为顺序基线，按冻结的 RL I/O v1 将 `damage_difference` 映射成两个双方总伤害字段，并移除 `in_combat`；随后追加两个热量字段。

### 8.2 来源与有效性

- 两个特征来自 A 已收到的 `self_17mm_barrel_heat` 和 `self_shooter_barrel_heat_limit`。原始值继续保留在 A；不把 `self_shooter_barrel_cooling_value` 或 `self_cooling_buff` 加入 v10-105 模型。
- 当前 ROS 字段为 `uint16`，下位机还需明确未收到首个有效裁判值时如何表示。只有确认合法值不可能为 `65535` 后，才能约定 `65535` 为未知哨兵；否则应由上游提供有效位。未确认该约定前，不得把默认 0 当成有效新鲜热量。
- `self_weapon_heat_known=0` 时比例槽填 0 仅作占位，由有效位屏蔽。已知热量为 0 且上限有效时，比例 0 是有效状态。
- `referee_alive=false` 时热量输入无效；不能沿用最后值并当作当前状态。

### 8.3 奖励与动作边界

- 奖励保持不变：正式赛果胜 `+1`、平 `0`、负 `-1`，加两侧前哨控制势函数反馈；不奖励低热量、`fire=true`、C 回执、射速、伤害或击杀。
- C 的 `fire` 仍是持续开火许可；动作头、动态动作掩码和执行器接口不变。热量比例可帮助策略撤销开火许可或转移任务，但不是强制过热保护。是否将热量加入确定性 `allow_fire` 安全掩码属于独立规则决定。
- 冷却率和冷却增益仍由 A 接收，作为日志和未来独立实验候选。实际射速/开火状态、装甲耐久、底盘功率、缓冲能量、电容和复活进度不进入 v10-105。

### 8.4 验收

- 以 v9-103 为基线，用同样的动作定义、奖励、训练预算、对手池和配对种子评估 v10-105。
- 主指标报告胜、平、负及 `P(胜)-P(负)`；同时报告两侧前哨控制、热量比例轨迹、策略 `fire` 许可与热量的关系、热量未知比例和仿真中的实际战斗结果。C 回执不得当作实际开火证据。
- 只有赛果和字段有效性可结算时，才能判断新增观测是否有效。若未提升或导致过拟合/动作抖动，保留 v9；若需要过热时强制禁火，另行决定安全掩码，不靠奖励塑形代替。
