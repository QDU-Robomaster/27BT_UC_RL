# 决策如何调用 A、B、C

> 2026-11-26 最新指令：只保留完整RL，不保存保底、半RL或多模式仲裁；桥及A/B/C不改。决策侧第一批实现与验收范围见[纯RL迁移记录](pure_rl_migration_20261126.md)。下文旧模式、旧树和旧采购路径描述保留为历史材料，不作为继续实现这些路径的要求。完整HRL、观测与训练仍须按总方案验收，不能把动作接线当作RL已完成。

更新日期：2026-11-18。本文按当前代码说明决策层调用入口、返回含义与状态归属，作为下一轮修改决策的接入基线；消息字段以[通信约定](communication_design.md)为准，执行器实现状态见[README](../README.md)，后续业务见[实施规划](roadmap.md)。

## 1. 进程、树与调用层次

`sentry_decide_node` 在 `main.cpp` 创建 `sentry_decide`、`referee_executor`（A）、`aim_executor`（C）三个普通 ROS 节点，放入同一个 `SingleThreadedExecutor`。B由 `navigation_executor_node` 独立启动，自己持有执行树和tick。单线程中的回调依次运行；下面的并行指行为树分支共同推进，不保证阻塞回调期间定时器仍能执行。

```text
Main（常驻；默认20 Hz）
└─ Parallel
   ├─ TickDecisionSubTree → DecisionTreeHost中的Decision（可替换）
   │  ├─ 比赛门控、规则事实、候选生成、仲裁、Guard → safe
   │  ├─ PrepareRefereeIntent → 长期RefereeClient排队
   │  └─ Parallel
   │     ├─ KeepRunningUntilFailure → NavigateToTarget → B action
   │     └─ SubmitAimIntent → 长期AimClient → C intent
   ├─ KeepRunningUntilFailure → ForceSuccess → RefereeExecutorSubTree
   │  └─ ReadRefereeState → SubmitRefereeIntent → WaitRefereeResult
   └─ KeepRunningUntilFailure → ForceSuccess → AimExecutorSubTree
      └─ ReadAimIntent → ForwardAimCommandUntilReceived → ReportAimReceipt

A节点：独立33.3 ms发送与结果窗口
B节点：独立执行树、Nav2、机构及人工接管
C节点：独立20 ms ROS timer重传；匹配回执即停止
```

A接口树负责客户端读写；C子树通过C节点的缓存与方法推进发送和上报。决策到A/C仍经ROS话题提交，C的当前命令、回执和重传定时器均不属于Decision。

| 执行器 | 决策提交什么 | 决策侧入口 | 对外接口 | 返回信息实际表示什么 |
|---|---|---|---|---|
| A | 一次采购或姿态请求 | 当前为`PrepareRefereeIntent`；完整能力为`RefereeClient::enqueue` | `/referee/intent`、`/referee/state`、`/referee/result` | 业务回读达到目标，或A窗口/参数失败 |
| B | 最终点ID及有序途经点ID | `NavigateToTarget` → `Ports::nav_submit` | `/navigation_executor/navigate` action；`/navigation_executor/phase` | 已到最终决策点；取消由action表示 |
| C | 目标类型、目标编号、fire、free_fire | `SubmitAimIntent` → `Ports::aim_set` → `AimClient` | `/aim_executor/intent`、`/aim_executor/result` | 自瞄收到了当前编号，不能据此认定命中、击杀或任务完成 |

模型和规则均应先生成自己的候选，再由当前决策链输出`safe`，由统一出口调用执行器。当前仍为旧profile仲裁；三种模式互斥的新版决策尚未实现。

## 2. 调用 A：采购与姿态

### 当前自动路径

```text
safe.buy_ammo / safe.buy_hp
→ PrepareRefereeIntent（当前C++类名BuySupply）
→ Ports::buy_ammo / buy_hp
→ RosPorts::request_purchase
→ RefereeClient::enqueue（分配request_id并记录decision_epoch）
→ Main的SubmitRefereeIntent发布/referee/intent
→ A按最新回读冻结累计目标，独立发送/ref_tx
→ /referee/result
→ RefereeClient按request_id及operation关联
→ WaitRefereeResult写根黑板referee_results
```

当前端口仅接受远程买弹参数100、远程买血参数1，分别映射`REMOTE_AMMO`、`REMOTE_HP`；这两个参数是当前适配调用约定，不是让决策计算裁判累计目标。两类采购各有10秒节拍，时间保存在长期Context；成功入队才更新时间。`PrepareRefereeIntent`返回SUCCESS仅表示本帧检查完成，入队失败也不阻塞决策，不能把它作为购买成功条件。

### 已具备但当前Decision尚未自动调用的能力

| operation | 调用方有效载荷 | A自行生成的实际目标 |
|---|---|---|
| `REMOTE_AMMO` | 无增量字段 | 远程买弹成功次数+1 |
| `LOCAL_AMMO` | `ammo_amount`为正且是10的整数倍 | 非远程累计兑换弹量+增量 |
| `REMOTE_HP` | 无增量字段 | 远程买血成功次数+1 |
| `POSTURE` | 基础`posture`为1/2/3及`strengthened` | 对应姿态编码1..6 |

决策侧可通过长期`ros_ports->referee_client()`取得既有客户端，调用`enqueue(intent)`；返回`optional<uint64_t>`，有值是本地接受并分配的ID，无值表示没有排入。此处是现有能力说明，主动姿态和LOCAL_AMMO何时触发仍需在决策中实现，不需要为此改A或直接发布`/ref_tx`。

A有ammo/hp/posture三槽FIFO；长期客户端每槽最多保留一笔，不能因A有FIFO就假定客户端能连续排多笔同槽请求。未发现A订阅者时保留未发布意图，由主树后续tick再提交。

### 反馈怎么读

`RefereeClient::state()`提供A最新业务观测；主树同时写入根黑板`referee_state`。`RefereeClient::results()`及根黑板`referee_results`提供当前代请求终态。等待时为RUNNING；本代仍有在途请求时`WaitRefereeResult`继续RUNNING，等待结束后有FAILED则返回FAILURE，外层ForceSuccess保证Main继续运行。

SUCCEEDED是回读目标达到：采购指成功累计已达到，不是“仅受理”，也不等待实际HP/弹量到账。FAILED含参数不可表达或首次发送后的1.1秒未达到目标；窗口外仍可能兑换成功。结果会保留到换代，不是读一次就消费的事件队列；后续决策须按`request_id + operation`记录已处理项，明确何时允许新请求。当前规则尚未按这些终态驱动任务策略。

## 3. 调用 B：目标点与路线

```text
safe.target_point
→ NavigateToTarget
→ Ports::nav_submit(target_point_id, route_point_ids)
→ /navigation_executor/navigate（NavigationTarget action）
→ B自行查点、判区、选洞、驱动Nav2/模式/折叠、处理人工任务
→ action成功 + phase反馈
→ Ports::nav_state / nav_phase
```

现有`NavigateToTarget`传入的是`nav_submit(safe.target_point, {})`，所以当前Decision只提交最终点，途经点数组为空。B的action和端口已支持有序`route_point_ids`，将来完整路线如何编码为这些点仍需在决策层明确，不能把支持数组等同于已经实现0～4次有向过洞动作合同。

| 决策操作或输入 | 当前行为 |
|---|---|
| 相同最终点和相同途经点数组 | 长期RosPorts去重，不逐帧创建action；已成功目标也不自动重发 |
| 更换点或途经点数组 | 取消自己的旧goal，提交新goal；旧回调用内部代数隔离 |
| `safe.target_point < 0` | `NavigateToTarget`调用`nav_clear()`，取消自己提交的目标；不向B发负点ID，不发停车 |
| B action服务尚未就绪 | 本地保留目标，下一次`nav_submit`继续尝试 |
| 非法点ID | B在接受阶段拒绝，当前适配置Idle且不重发；不是B接受任务后的第三种终态，等待叶仍不返回FAILURE |
| 人工占用或当前洞尚未完成 | B保留最新决策目标；等待叶继续RUNNING，不把人工到点当决策成功 |
| B到达最终决策点 | `nav_state()==kGoalSuccess`，叶返回SUCCESS；外层装饰器使出口继续被推进 |

B的反馈phase：0空闲、1普通导航、2过洞（含模式/折叠/展开确认）、3人工占用。决策可从`Ports::nav_phase()`读取；现有Guard依赖这类执行事实禁火，下一轮修改应保留对应安全事实。B只向决策报告成功或取消，不让决策接管折叠、洞内阶段或底层速度。

## 4. 调用 C：目标与开火意图

```text
safe.target_type / target_id / fire_allowed / free_fire
→ SubmitAimIntent
→ Ports::aim_set(type, id, fire, free_fire)
→ 长期AimClient按四字段去重，内容变化生成新request_id
→ /aim_executor/intent（AimCommand）
→ C缓存最新命令，20 ms重复/aim_executor/command
→ 自瞄回/aim_executor/receipt（AimReceipt，只有request_id）
→ C匹配当前编号后立即停止发送
→ Main的ReportAimReceipt发布一次/aim_executor/result
→ AimClient关联并缓存匹配结果
```

`SubmitAimIntent`始终RUNNING，是为每帧读取新意图，并不等待回执；如果在当前Parallel中返回SUCCESS，后续tick会被跳过。AimClient只在四字段内容变化时生成新编号；同内容不重复发布已提交意图。未发现订阅者时保留待提交状态，后续`aim_set`再尝试发送。

C收到新编号后替换当前命令；重复当前编号不重启已完成流程；不匹配的receipt忽略。收到匹配receipt即停止定时发送，结果发布需等C子树下一次tick。没有匹配receipt就一直重传，不产生失败、超时或置信度分支。

结果读取入口是`ros_ports->aim_client()->result()`，返回`optional<AimReceipt>`；新内容提交会清空旧缓存，旧编号结果不能完成新命令。`/result`与客户端缓存是同一条反馈链的发布端和接收端，当前没有根黑板`aim_results`键，也没有把该回执用于规则任务完成判定。

四个话题全部采用KeepLast(10)、reliable、volatile。旧`topics.*.aim_cmd`仍参加配置非空校验，但不控制C出口；旧`/sentry/attack_cmd`不再发布。`/sentry/aim_targets`仍是独立跟踪观测，与收件回执用途不同。

## 5. 重建、待机与停止的边界

2026-11-25 比赛结束清理：A 在收到非比赛阶段（`game_progress != 4`）后，将未完成请求以现有 FAILED 终态收尾，清空三个槽的活动请求与队列，并停止 `/ref_tx`。非比赛阶段的新业务请求以 FAILED 拒绝。`/referee/state` 继续按下位机实际回读发布，不人为清零观测。决策侧 RefereeClient 同时清空请求占槽、未提交意图及旧结果，并暂停提交。下一局阶段为 4 后恢复，购买目标从下位机已归零的新局累计回读生成；请求 ID 继续递增，A 保留旧 ID 的终态以防重复执行。此规则不用于普通 Decision halt/重建；B、C 和桥保持原行为。

| 场景 | A | B | C |
|---|---|---|---|
| 仅halt或重建Decision | 已发布请求继续，未发布旧代请求丢弃；旧代结果只释放槽 | 导航及当前洞继续，长期客户端不取消goal | 当前命令及重传继续，同内容保留编号 |
| 新Decision产生不同动作 | 仍须遵守每槽在途约束与新请求节拍 | 新点/路线替换目标，B决定洞中/人工交接时机 | 四字段变化生成新编号并替换当前命令 |
| 显式进入Standby | 比赛阶段4时不生成新采购、既有请求继续；非比赛阶段按上述规则清理并停发 | Standby本身不调用nav_clear；比赛状态由B自行处理 | 下位机明确报告`referee_alive=false`且`game_progress=4`时提交`(0,0,true,true)`，其余提交`(0,0,false,false)`，由C完成送达 |
| 显式`nav_clear()` | 不受影响 | 取消调用方自己的目标，不发送速度命令 | 不受影响 |
| 决策tick抛异常 | 主树停止推进，A已发请求仍由节点处理 | 当前异常处理显式调用nav_clear | 当前异常处理显式提交禁火；C定时器仍处理命令，主树停止期间不推进结果上报 |

`DecisionTreeHost`只替换局部树和局部黑板；Context、PlanState、帧序号、采购节拍、RosPorts、RefereeClient、AimClient及执行器实例长期保留。旧RL输出在重建时作废。以上是进程内重建保证，不能推定进程重启有持久恢复。

Standby的裁判死亡例外直接交出目标选择和开火权，不等待导航到点、不增加过洞或折叠门控。未收到裁判数据、被实车仿真数据源守卫拦截，以及其他比赛阶段仍禁火；正常比赛的Guard规则不变。该判断只在决策侧执行，不改变A/B/C消息或执行器。

## 6. 下一轮修改决策时的入口

| 想改的内容 | 当前入口 | 应保持的边界 |
|---|---|---|
| 比赛门控、规则优先级和任务组合 | `trees/decision.xml`、`src/bt_nodes.cpp`、`src/rule_planner.cpp` | 只输出意图，执行器进度留在长期对象 |
| 最终动作及Guard | `Decision`类型、`src/core.cpp`、`GuardDecision` | 区分战略偏好与实际不可执行约束，保持洞中禁火等反馈 |
| 模式互斥、观测权限及RL失效恢复 | `Context`、仲裁节点、`src/main.cpp`、`DecisionTreeHost` | 现有profile不是三模式，不能直接改名宣称完成 |
| A采购/姿态触发与结果消费 | `PrepareRefereeIntent`、既有`RefereeClient`入口 | 交易成功与发出请求分开，明确结果只处理一次与新ID条件 |
| B任务保持、结束和完整路线 | `NavigateToTarget`及既有nav端口 | 使用点ID/途经点ID，显式取消，不接管洞内流程 |
| C目标、自由选择和许可开火 | `SubmitAimIntent`及既有aim端口 | 命令送达与战斗结果分开，重传继续归C |

先确定任务输入、输出、保持/结束/抢占、结果消费和模式交接，再修改规则或模型接线。主动姿态、LOCAL_AMMO、完整路线与任务反馈仍属于决策待接入业务；三模式的权限和切换应按用户后续确认推进，算法研究不自动构成实现或训练授权。转接桥与A/B代码、接口、执行树、运行配置继续受根目录AGENTS约束。

代码定位：上述相对源码入口均位于`src/sentry_decide/`；消息位于`src/rm2027_interfaces/`。本次说明据代码核对，没有修改执行器。

## 下一版坐标接口（2026-11-19 开发快照）

下文记录本地开发实现，未随本文档提交。当前分支的代码仍按 `12cea0a` 的坐标接口运行。

A发布己方语义及己方坐标的 `/referee/state`；操作手目标也经A交给B。B独占map标定转换，发布 `/sentry_pose` 给决策。决策只使用固定战略ID与己方模板，不转换红蓝或map坐标。详见 [坐标处理约定](coordinate_pipeline.md)。
