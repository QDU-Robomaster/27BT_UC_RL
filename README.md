> 当前HRL实施与接手入口：[HRL_CONTINUE.md](docs/HRL_CONTINUE.md)。含最新授权、实际完成范围、证据、未完成事项和下一步；首局真实训练尚未完成。

# 02 A / B / C执行器与完成状态

> 后续更正：已按用户确认用当前具体业务点导航成功推导到位，移除“缺RFID导致全部HRL关闭”的门禁。参见[业务点到位记录](docs/business_arrival_20261126.md)；下文相关缺口描述为历史状态。固定开局与训练验收仍未完成。

> **版本说明（2026-11-29）**：本文与当前工作区代码同步。裁判载荷为 310 字节/116 字段，线布局见[通信约定](docs/communication_design.md)；A/B 坐标职责和 `/sentry_pose` 为当前实现，坐标链路见[坐标处理约定](docs/coordinate_pipeline.md)。

更新日期：2026-11-29。三份项目总览文档为：[通信约定](docs/communication_design.md)、本文、[实施规划](docs/roadmap.md)。本文区分已实现代码与待实现目标；下一步转向决策本身，调用入口详见[决策调用A/B/C](docs/decision_executor_contract.md)。后续安排以实施规划为准。

## 后续修改边界

用户已于2026-11-16明确要求：非用户明确要求，不得更改转接桥与A、B执行器。长期协作指令及范围见根目录 [AGENTS.md](AGENTS.md)。本轮只修改决策侧裁判失效待机行为，未修改桥、A、B或C代码。

## 系统职责与当前结构

电控处理裁判系统通信，向上位机提供具名业务数值。`ros2_libxr`只做LibXR↔ROS 2转发。决策选择任务并生成意图，A负责购买和姿态执行，B负责导航及完整过洞，C负责自瞄适配。复活由电控自动处理。

决策、A和C由统一程序在同一个SingleThreadedExecutor中长期持有；B为独立常驻节点，自带行为树与tick。切换或重建决策子树保留执行器实例。当前结构如下：

```text
Main（常驻，trees/main.xml）
└── Parallel
    ├── TickDecisionSubTree → DecisionTreeHost持有的Decision
    │   ├── 比赛门控、规则任务、旧RL仲裁与Guard
    │   ├── PrepareRefereeIntent → A客户端
    │   ├── NavigateToTarget → B 的 NavigationTarget action
    │   └── SubmitAimIntent → /aim_executor/intent
    ├── KeepRunningUntilFailure
    │   └── ForceSuccess
    │       └── RefereeExecutorSubTree
    │           └── ReactiveSequence
    │               ├── ReadRefereeState
    │               ├── SubmitRefereeIntent
    │               └── WaitRefereeResult
    └── KeepRunningUntilFailure
        └── ForceSuccess
            └── AimExecutorSubTree
                └── ReactiveSequence
                    ├── ReadAimIntent
                    ├── ForwardAimCommandUntilReceived
                    └── ReportAimReceipt
```

| 模块 | 已完成 | 尚未完成 |
|---|---|---|
| 桥 | 具名字段转发、310字节载荷、两项远程uint16次数、折叠转发 | 电控配套与实机联合验收 |
| A | 消息、三槽FIFO、去重、常驻发送、结果判定、树接线、旧采购迁移 | 结果驱动的策略消费、主动姿态/增益点购买的业务接线及实机收尾 |
| B | 独立节点和执行树、Nav2 action、判区与过洞、操作手接管、成功/取消终态 | 实车定位标定、导航与机构联合验收 |
| 完整RL | 纯RL决策树、完整联合动作接收与现有A/B/C调用；暂停不产生替代动作 | Manager/Worker推理与训练、奖励及整局验收 |
| C | 独立ROS节点和执行树、20 ms重传、按ID回执、决策重建隔离 | 自瞄侧命令/回执接口实机联调 |

2026-11-26 用户确认只保留完整RL，删除保底、半RL及旧profile仲裁。当前节点只接收完整RL v1动作；没有新鲜合法动作时暂停新提交，不替换在途命令。桥及A/B/C实现、消息和运行配置未改。本次实现状态与后续缺口见[纯RL迁移记录](docs/pure_rl_migration_20261126.md)。

v10-105 观测与共享预处理已接入：原值 float64、枚举 one-hot/有效位、10 Hz 五帧窗口。当前每帧209维、窗口1045维（未含Goal），来源缺口与运行入口见[v10观测实施记录](docs/rl_observation_v10_implementation_20261126.md)。原六头推理入口已退役；当前观测适配器只发布输入，不产生动作，不表示完整HRL或训练已完成。

Goal调度、完整条件动作和Manager/Worker成对TorchScript部署推理已实现，见[HRL运行时记录](docs/hrl_runtime_implementation_20261126.md)。无模型不发动作；当前生产包因本地购弹资格缺口仍明确禁止HRL放行，固定开局路线也尚未验收。诊断模型ROS测试通过不代表生产可运行或完成训练。

## A：裁判业务执行器

A使用独立`RefereeExecutor` ROS Node，订阅`/referee/summary`和`/referee/intent`，发布`/referee/state`、`/referee/result`和完整`/ref_tx`。统一`sentry_decide_node`在同一SingleThreadedExecutor中长期持有决策节点和A；树客户端与A仅经话题交互。消息及全部线字段见[通信约定](docs/communication_design.md)。

### 请求与队列

一条请求包含request_id、operation和该动作有效载荷。三条独立FIFO为ammo/hp/posture，每槽一个活动请求，槽内串行、槽间并行；不是总共只容纳三条请求。

| operation | 槽 | 队首激活时生成一次的目标 |
|---|---|---|
| REMOTE_AMMO | ammo | remote_buy_bullet_times = exchanged_bullet_times + 1 |
| LOCAL_AMMO | ammo | buy_bullet_num = exchanged_bullet_num + ammo_amount |
| REMOTE_HP | hp | remote_buy_hp_times = exchanged_blood_times + 1 |
| POSTURE | posture | state = posture + (strengthened ? 3 : 0) |

远程买弹和增益点买弹通过operation区分。队首激活时按最新回读冻结目标；不会在排队时提前计算，也不会每次重发继续加一。LOCAL_AMMO增量须为正且为10的整数倍。次数为uint16，不设15次上限、不模16回绕；仅超出接口类型容量时失败。

电控保证基础姿态回读`current_state`始终为1进攻/2防御/3移动，开局默认3移动；0没有“未知”或“保持”的接口含义。A按这一前提合成1..6命令。现有编码函数未额外校验回读范围，人为输入0时会算出0（未强化）或3（强化）；这是违反输入约定的测试场景，不作为正常电控输入下的缺陷，也不据此新增默认切姿态策略。

同request_id同有效载荷不重复入队；已终态则重发原结果；同ID改载荷忽略并警告。去重记录当前仅进程内保存、不淘汰，进程重启不保留历史。

### 发送与判定

首份summary前请求可排队，但不发命令、不计时。比赛阶段为4时每33.3ms发送完整四字段，空闲仍发；活动字段用冻结目标，其余取最新回读。非比赛阶段清理未完成任务（FAILED收尾）及队列，停止命令发送，但继续转发裁判状态；新局按下位机归零后的回读重新开始。决策侧A客户端同步清理跨局请求和结果。发送与树tick解耦，普通决策重建不停止A。

窗口从首次发布`/ref_tx`起计1.1秒，排队时间不计。购买至少发送一次后，观察到相应成功累计值≥目标即SUCCEEDED；姿态须基础姿态与强化标志都匹配，已匹配可直接幂等成功。超时或参数不可表达为FAILED。收到新summary时先结束已超时请求，迟到回读不能改写终态。

成功累计表示电控确认兑换扣费完成，含操作手购买；不等待实际HP或弹量到账。SUCCEEDED不证明交易来源。六项姿态剩余秒仅原样提供，不据其递减量判断成功。

请求超时FAILED后，A移除该活动请求，停止继续维持它的固定目标。若本槽没有后继请求，相关命令字段恢复为最新回读值；若已有后继请求，则按最新回读激活后继并发送新目标。例如回读买血5次、请求目标6次，超时且没有后继时，后续命令恢复为5。这只是A后续发送值的变化，不代表电控已取消此前收到的请求，也不表示已完成的扣费会撤回；窗口外仍可能兑换成功，原FAILED终态不改写。A无自动重试，决策如需再请求必须用新编号，并先考虑最新反馈。

参数非法或累计目标超出字段容量时，A在生成有效目标前拒绝请求，返回`FAILED、target_value=0`。这里的0是失败报告中“未生成有效目标”的默认值，不能解释为累计目标清零，也不会作为该请求的零目标下发电控；已经生成并发送目标的请求若超时，FAILED报告仍携带原固定目标。容量极值属于类型边界测试，不是对比赛实际购买次数的判断，不作为实战计数缺陷。接收方应结合失败场景解释target_value，不能仅凭它为0就认定发生了购买或清零。

### 已迁移的采购路径与缺口

```text
完整RL动作 → GuardDecision → SubmitRlDecision → 既有RefereeClient::enqueue
→ RefereeClient分配ID/暂存 → SubmitRefereeIntent发布一次
→ A固定目标并持续发送 → /referee/result → 按ID关联到根黑板
```

旧RosPorts不再发布`/ref_tx`或`/sentry/buy_*`，旧重复发送和等待6秒到账的执行逻辑已移除；A是生产代码中唯一`/ref_tx`发布者。采购只按新的RL动作序号提交一次；没有10秒规则采购循环。金币/脱战等合法性由决策核对，客户端只返回是否接受排入。

客户端支持四种operation；完整RL动作已接入远程买弹/买血、LOCAL_AMMO和六种姿态映射。LOCAL_AMMO缺可靠站点占用事实时拒绝，不猜测资格。结果已关联并进入根黑板，但规则/模型如何利用失败、避免不明终态后的重复购买、何时允许新请求，仍须在决策层接入时明确，不把“已发意图”冒充业务成功。

客户端本地每槽最多一笔，A的FIFO不受此总量描述替代。未匹配订阅者时保留未提交意图，不自加超时或重试；重建丢弃未提交旧意图，已提交旧请求等待A终态后释放槽，旧结果不进入新代结果视图。

## 常驻状态与重建

应用长期持有根黑板、Context、RosPorts及其RefereeClient/AimClient；`DecisionTreeHost`只重建Decision局部树和局部黑板。

| 数据 | 归属及重建行为 |
|---|---|
| 配置、观测记账、比赛记忆、seq、已消费动作序号 | Context保留，新局按比赛门控重置相应比赛状态 |
| request_id | 客户端的进程级原子递增分配器，时间种子启动，跨树不复用；不承诺跨机器持久唯一 |
| context / decision_epoch / referee_state / referee_results | 根黑板公共键；局部黑板仅显式映射这四项 |
| obs / mask / raw / safe | 新局部黑板初始化，不继承旧动作 |
| RL输出与恢复缓存 | 重建作废；以当前seq为界拒收旧观测的迟到输出 |
| A队列、固定目标、计时、去重历史 | A独立保存，重建不取消在途请求 |
| B物理进度与导航客户端 | B独立持有导航、洞内和人工状态；长期RosPorts保留goal，Decision重建不取消 |
| C命令、编号及回执 | AimClient与AimExecutor长期保留；重建不提交禁火、不重启同内容请求；回执缓存尚未映射根黑板 |

候选树先构造成功才halt旧树和增加epoch，构造失败保留原实例。A树分支空闲返回成功后仍持续tick；业务FAILED保留在结果中，不停止整个应用。`WaitRefereeResult`是非阻塞StatefulActionNode。

```bash
ros2 service call /sentry/reload_decision_tree std_srvs/srv/Trigger '{}'
```

这是当前Decision重建验证入口，返回decision_epoch，不是完整/半RL模式选择服务。B独立持有过洞进度；重建决策不会取消B目标，也不再因过洞拒绝重建。

## B：导航与完整过洞

B已实现为独立常驻节点 `navigation_executor_node`，执行树为 [navigation_executor.xml](src/sentry_decide/trees/navigation_executor.xml)。已确认的完整设计放在包内 [NAVIGATION_EXECUTOR_PLAN.md](src/sentry_decide/NAVIGATION_EXECUTOR_PLAN.md)，几何数据的唯一真源位于 [config/geometry](src/sentry_decide/config/geometry/)，不放docs。

B接口通过 `/navigation_executor/navigate` 接受最终点ID与有序途经点ID；当前 `NavigateToTarget` 只提交最终点，途经点数组为空。途经点ID逐个作为普通导航目标；洞中心只用于Nav2的 `NavigateThroughPoses` 中间位。A将官方红蓝数据转换到己方决策系；B订阅map系位姿，标定后自行判区并发布`/sentry_pose`给决策；所有跨区路线都走洞，同侧低区到高区必须经mid。

开局由电控设置 ROTOR。过洞顺序由行为树表达：ROTOR到本侧对正点→导航成功→FOLLOW确认→折叠确认→一次提交[中心,对侧对正点]→导航成功→展开确认→ROTOR确认。导航成功就代表到点且停住，B不另等停稳、不发速度。模式和折叠/展开未确认时每个tick（20 Hz）持续发送对应命令，phase=2，直到最近一次反馈达到目标状态。

操作手优先；人工任务期间决策只保留最新请求，持续RUNNING。洞中新点只暂存，当前洞到对侧对正点、展开及ROTOR确认后才换。人工点到达后连续脱战满10秒交还，交战则重计；无60秒超时。交还后重新提交最新决策点给导航，不能拿人工到点替决策报告成功。

B只有成功和取消两个action终态，Result为空；非法最终点或途经点ID在接受阶段拒绝。决策等待节点只返回RUNNING或SUCCESS，没有失败分支。决策换点或比赛结束是取消。B发布phase（0空闲/1普通/2过洞/3人工），供决策在洞中禁火。

以下是代码基线 `12cea0a` 的 B 启动命令（与决策指定同一阵营和配置；实车标定前保留 `nav_to_field.enabled=false`）。下一版的启动参数见[坐标处理约定](docs/coordinate_pipeline.md)：

```bash
ros2 run sentry_decide navigation_executor_node --ros-args -p own_team:=red -p config:=/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml
```

## C：自瞄执行器

C已实现为普通 `rclcpp::Node`（节点名 `aim_executor`），由 `main.cpp` 与决策、A一起创建。主树调用独立 [aim_executor.xml](src/sentry_decide/trees/aim_executor.xml)，Decision只保留 `SubmitAimIntent`，不持有C的执行状态。

```text
sentry_decide → /aim_executor/intent → C → /aim_executor/command → 自瞄
sentry_decide ← /aim_executor/result ← C ← /aim_executor/receipt ← 自瞄
```

决策侧长期 `AimClient` 按目标类型、目标编号、fire、free_fire去重；内容变化才生成新的request_id。同一内容逐帧提交不会重复发布意图，DDS尚未发现C时保留待提交命令。`SubmitAimIntent`保持RUNNING以持续读取Parallel中的新决策，但不等待回执。重建/halt本身不提交禁火；显式进入Standby时通常提交禁火意图；仅下位机明确报告`referee_alive=false`且`game_progress=4`时，立即提交`(0,0,true,true)`交由自瞄自主选目标和开火，不等待到点或机构状态。未收到裁判数据或被数据源守卫拦截时仍禁火。

C缓存最新命令，用独立20 ms ROS timer持续重传，不依赖Decision或主树tick。`ForwardAimCommandUntilReceived`在tick时也尝试发送，与定时器共用发送节拍；匹配回执到达即停止发送，`ReportAimReceipt`在独立子树下一次推进时上报一次result。新request_id替换旧命令；不匹配回执直接忽略，相同ID重复意图不重启已完成请求。回执仅表示自瞄“收到”，没有失败、超时或置信度判断。

四个话题全部使用KeepLast(10)、reliable、volatile；完整消息字段见[通信约定](docs/communication_design.md)。旧 `topics.*.aim_cmd` 字段为配置兼容而保留，C不再使用它，也不发布旧 `/sentry/attack_cmd`；该兼容字段当前仍须通过配置非空校验。自瞄跟踪观测 `/sentry/aim_targets` 保留原用途。

统一程序已包含C。单独调试C（不要与统一程序同时运行）：

```bash
ros2 run sentry_decide aim_executor_node
```

## 代码入口、运行和验证

| 入口 | 文件 |
|---|---|
| 常驻应用树 | [main.xml](src/sentry_decide/trees/main.xml) |
| 当前决策子树 | [decision.xml](src/sentry_decide/trees/decision.xml) |
| A接口子树 | [referee_executor.xml](src/sentry_decide/trees/referee_executor.xml) |
| 根黑板与重建 | [application.cpp](src/sentry_decide/src/application.cpp) |
| A意图/结果客户端 | [referee_client.cpp](src/sentry_decide/src/referee_client.cpp) |
| 决策调用契约 | [decision_executor_contract.md](docs/decision_executor_contract.md) |
| C节点与客户端 | [aim_executor.cpp](src/sentry_decide/src/aim_executor.cpp)、[aim_client.cpp](src/sentry_decide/src/aim_client.cpp) |
| C独立执行树与节点 | [aim_executor.xml](src/sentry_decide/trees/aim_executor.xml)、[aim_bt_nodes.cpp](src/sentry_decide/src/aim_bt_nodes.cpp) |
| A发送、队列、判定 | [referee_executor.cpp](src/sentry_decide/src/referee_executor.cpp) |
| 桥字段与转发 | [referee_pack.hpp](src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)、[bridge_node.cpp](src/ros2_libxr/src/bridge_node.cpp) |
| B执行树与ROS接线 | [navigation_executor.xml](src/sentry_decide/trees/navigation_executor.xml)、[navigation_ros.cpp](src/sentry_decide/src/navigation_ros.cpp) |
| 点位/洞与区域真源 | [geometry](src/sentry_decide/config/geometry/)，[decision.yaml](src/sentry_decide/config/decision.yaml)引用此目录 |

ROS 2 Jazzy：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to ros2_libxr sentry_decide --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select rm2027_interfaces ros2_libxr sentry_decide --event-handlers console_cohesion+
colcon test-result --verbose
```

统一程序同时启动决策、A、C，B需单独启动。部署前核对人工阵营和导航标定配置：

```bash
ros2 run sentry_decide sentry_decide_node --ros-args -p own_team:=red -p config_file:=/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml
```

独立`referee_executor_node`只用于单独调试，不能与统一程序同时启动A。桥按[bridge.launch.py](src/ros2_libxr/launch/bridge.launch.py)及[bridge.yaml](src/ros2_libxr/config/bridge.yaml)启动。

最近一次C代码交付中，rm2027_interfaces与sentry_decide依赖构建成功，sentry_decide包14项测试全部通过，包括A/B既有回归、C的20 ms重传/回执/去重/重建和统一程序接线；安装后的独立C命令/回执/结果闭环也通过。几何已有45点/6洞核验记录；软件桩不代表实车导航、机构、电控或自瞄已验收。本轮只更新文档，验证链接、代码事实与差异，不将上次测试表述为本轮重跑。正式训练保持暂停。

坐标职责、一次六洞标定和启动参数见 [坐标处理约定](docs/coordinate_pipeline.md)。决策不再自行转换 `/odom`；B 从 A 读取操作手目标。
