# 02 A / B / C执行器与完成状态

更新日期：2026-11-14。仓库只保留三份项目文档：[通信约定](docs/communication_design.md)、本文、[实施规划](docs/roadmap.md)。本文区分已实现代码与待实现目标；规划顺序以第三份为准。

## 系统职责与当前结构

电控处理裁判系统通信，向上位机提供具名业务数值。`ros2_libxr`只做LibXR↔ROS 2转发。决策选择任务并生成意图，A负责购买和姿态执行，B负责导航及完整过洞，C负责自瞄适配。复活由电控自动处理。

目标结构是常驻应用并行推进决策与A/B/C接口子树，切换模式只替换决策子树，公共状态和执行器实例持续存在。当前已落地如下：

```text
Main（常驻，trees/main.xml）
└── Parallel
    ├── TickDecisionSubTree → DecisionTreeHost持有的Decision
    │   ├── 比赛门控、规则任务、旧RL仲裁与Guard
    │   ├── PrepareRefereeIntent → A客户端
    │   └── 旧NavAction / TunnelAction / AimAction（待迁移）
    └── KeepRunningUntilFailure
        └── ForceSuccess
            └── RefereeExecutorSubTree
                └── ReactiveSequence
                    ├── ReadRefereeState
                    ├── SubmitRefereeIntent
                    └── WaitRefereeResult
```

| 模块 | 已完成 | 尚未完成 |
|---|---|---|
| 桥 | 具名字段转发、335字节快照、两项远程uint16次数、折叠转发 | 电控配套与实机联合验收 |
| A | 消息、三槽FIFO、去重、常驻发送、结果判定、树接线、旧采购迁移 | 结果驱动的策略消费、主动姿态/增益点购买的业务接线及实机收尾 |
| B | 保留既有导航/过洞实现作为迁移基础 | 独立B子树、意图与结果、操作手接管、常驻物理状态 |
| 半RL | 保留旧观测、模型及规则基础 | 独立权限、互斥模式与生命周期基本框架 |
| 完整RL | 保留旧模型通路作为迁移基础 | 独立完整信息权限、任务/路线及交接基本框架 |
| C | 保留旧AimAction和ROS适配 | 最终本地LibXR契约与轻量适配；排最后 |

现有`profile=0/1/2`是旧仲裁档位，不等于保底/半RL/完整RL三种模式。当前仍会构建规则与RL候选；尚不能宣称三模式互斥已经完成。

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

首份summary前请求可排队，但不发命令、不计时。之后每33.3ms发送完整四字段，空闲仍发；活动字段用冻结目标，其余取最新回读。发送与树tick解耦，决策重建不停止A。

窗口从首次发布`/ref_tx`起计1.1秒，排队时间不计。购买至少发送一次后，观察到相应成功累计值≥目标即SUCCEEDED；姿态须基础姿态与强化标志都匹配，已匹配可直接幂等成功。超时或参数不可表达为FAILED。收到新summary时先结束已超时请求，迟到回读不能改写终态。

成功累计表示电控确认兑换扣费完成，含操作手购买；不等待实际HP或弹量到账。SUCCEEDED不证明交易来源。六项姿态剩余秒仅原样提供，不据其递减量判断成功。

请求超时FAILED后，A移除该活动请求，停止继续维持它的固定目标。若本槽没有后继请求，相关命令字段恢复为最新回读值；若已有后继请求，则按最新回读激活后继并发送新目标。例如回读买血5次、请求目标6次，超时且没有后继时，后续命令恢复为5。这只是A后续发送值的变化，不代表电控已取消此前收到的请求，也不表示已完成的扣费会撤回；窗口外仍可能兑换成功，原FAILED终态不改写。A无自动重试，决策如需再请求必须用新编号，并先考虑最新反馈。

参数非法或累计目标超出字段容量时，A在生成有效目标前拒绝请求，返回`FAILED、target_value=0`。这里的0是失败报告中“未生成有效目标”的默认值，不能解释为累计目标清零，也不会作为该请求的零目标下发电控；已经生成并发送目标的请求若超时，FAILED报告仍携带原固定目标。容量极值属于类型边界测试，不是对比赛实际购买次数的判断，不作为实战计数缺陷。接收方应结合失败场景解释target_value，不能仅凭它为0就认定发生了购买或清零。

### 已迁移的采购路径与缺口

```text
safe购买标志 → PrepareRefereeIntent → RosPorts::buy_ammo/buy_hp
→ RefereeClient分配ID/暂存 → SubmitRefereeIntent发布一次
→ A固定目标并持续发送 → /referee/result → 按ID关联到根黑板
```

旧RosPorts不再发布`/ref_tx`或`/sentry/buy_*`，旧重复发送和等待6秒到账的执行逻辑已移除；A是生产代码中唯一`/ref_tx`发布者。既有10秒采购请求节拍存于Context，重建不重置。金币/脱战等资格仍属决策策略，客户端只返回是否接受排入。

客户端支持四种operation；现有决策只自动生成远程买弹/买血标志，主动姿态和LOCAL_AMMO策略尚未接入。结果已关联并进入根黑板，但规则/模型如何利用失败、避免不明终态后的重复购买、何时允许新请求，仍须在A收尾时明确，不把“已发意图”冒充业务成功。

客户端本地每槽最多一笔，A的FIFO不受此总量描述替代。未匹配订阅者时保留未提交意图，不自加超时或重试；重建丢弃未提交旧意图，已提交旧请求等待A终态后释放槽，旧结果不进入新代结果视图。

## 常驻状态与重建

`DecisionTreeHost`长期持有根黑板、Context、RefereeClient，只重建Decision局部树和局部黑板。

| 数据 | 归属及重建行为 |
|---|---|
| 配置、PlanState、比赛记忆、seq、采购节拍 | Context保留，新局按比赛门控重置相应比赛状态 |
| request_id | 客户端的进程级原子递增分配器，时间种子启动，跨树不复用；不承诺跨机器持久唯一 |
| context / decision_epoch / referee_state / referee_results | 根黑板公共键；局部黑板仅显式映射这四项 |
| obs / mask / rule_sense / fallback / raw / safe | 新局部黑板初始化，不继承旧动作 |
| RL输出与恢复缓存 | 重建作废；以当前seq为界拒收旧观测的迟到输出 |
| A队列、固定目标、计时、去重历史 | A独立保存，重建不取消在途请求 |
| B物理进度 | 尚未独立，当前仍有旧过洞状态；迁移前洞中拒绝重建 |

候选树先构造成功才halt旧树和增加epoch，构造失败保留原实例。A树分支空闲返回成功后仍持续tick；业务FAILED保留在结果中，不停止整个应用。`WaitRefereeResult`是非阻塞StatefulActionNode。

```bash
ros2 service call /sentry/reload_decision_tree std_srvs/srv/Trigger '{}'
```

这是当前Decision重建验证入口，返回decision_epoch，不是完整/半RL模式选择服务。过洞锁有效时暂时拒绝替换，待B常驻迁移后再实现统一交接。

## B：导航与完整过洞

B的已确认输入方向为`NavigationIntent{source, request_id, goal_point_id, route_point_ids[]}`：决策给目标点ID及有序途经点ID，不给洞ID；操作手坐标由B从桥直接接收。最终ROS消息、路由策略和细节需在B阶段冻结。

B承担点ID查表、场地坐标转NAV、过洞路线推导、入口对正、折叠确认、中心穿越、出口对正、停车展开确认及任务结果。跨区必须走合法洞，不能直连穿越。路径规划与速度闭环属于导航，决策层不直接发速度。

对外状态方向为IDLE/RUNNING/SUCCEEDED/FAILED/SUPERSEDED，按request_id对应，不暴露内部阶段。操作手优先级最高；洞中不换任务，操作手和决策分别保留最新待处理请求，覆盖过期目标。出口对正、停车、展开确认后才能交接。操作手完成后是否恢复旧决策目标等边界在B阶段确认，不擅自补策略。

当前`NavAction`、`TunnelAction`、操作手点读取和旧ROS适配仍在Decision内，独立NavigationExecutor子树尚不存在。不能将旧过洞测试当作新B验收通过。

## C：自瞄轻量适配

C的目标是将完整RL的允许开火、指定对象/自由选择、目标类型与编号转换到自瞄接口，再取回对应任务的数字状态和实际目标。它不承担战略决策，不经过电控桥；采用上位机本地LibXR线程通信，具体话题、结构体、同线程或独立线程形式最后确定。

保底与半RL不向C下发通用战略指定对象；固定开局仍有攻击初始对方前哨的业务要求，该目标如何交给自瞄需确认衔接。完整RL指定对象具有约束力，自瞄不能私自换机器人；暂时不发射不等于任务失败，迟到旧失败不能覆盖新任务。

当前旧AimAction与ROS话题只是待迁移基础，不代表最终C已定义或实现。

## 代码入口、运行和验证

| 入口 | 文件 |
|---|---|
| 常驻应用树 | [main.xml](src/sentry_decide/trees/main.xml) |
| 当前决策子树 | [decision.xml](src/sentry_decide/trees/decision.xml) |
| A接口子树 | [referee_executor.xml](src/sentry_decide/trees/referee_executor.xml) |
| 根黑板与重建 | [application.cpp](src/sentry_decide/src/application.cpp) |
| 意图/结果客户端 | [referee_client.cpp](src/sentry_decide/src/referee_client.cpp) |
| A发送、队列、判定 | [referee_executor.cpp](src/sentry_decide/src/referee_executor.cpp) |
| 桥字段与转发 | [referee_pack.hpp](src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)、[bridge_node.cpp](src/ros2_libxr/src/bridge_node.cpp) |
| 点位/洞及部署配置 | [decision.yaml](src/sentry_decide/config/decision.yaml) |

ROS 2 Jazzy：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to ros2_libxr sentry_decide --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select rm2027_interfaces ros2_libxr sentry_decide --event-handlers console_cohesion+
colcon test-result --verbose
```

统一程序用`ros2 run sentry_decide sentry_decide_node`，部署前需核对人工阵营和导航标定配置。独立`referee_executor_node`只用于单独调试，不能与统一程序同时启动A。桥按[bridge.launch.py](src/ros2_libxr/launch/bridge.launch.py)及[bridge.yaml](src/ros2_libxr/config/bridge.yaml)启动。

本轮代码验证：三个包已编译；最新sentry_decide构建通过，11项测试全通过，工作区累计13项结果零失败，`git diff --check`通过。覆盖A大次数/溢出/FIFO/去重/迟到反馈、实际Main XML、A独立发送、树重建、旧结果隔离、公共状态与采购节拍保留、未提交请求丢弃及洞中拒绝重建。尚未完成实机扣费、折叠、导航、自瞄和三模式联合验收，正式训练继续暂停。

三份文档的本地链接及内嵌电控结构体C11/C++17检查通过。首次DeepSeek文档复核使用`timeout --signal=TERM --kill-after=5s 120s pnpm dsh --profile headless`，因120秒外层限时退出124，未形成结论。随后使用`timeout --signal=TERM --kill-after=5s 1800s pnpm dsh --profile headless`完成只读复核，核对README与通信约定中A执行器、队列/结果、树重建及通信字段并对照实现，未修改文件；待实现的规划项未纳入本次复核。

复核提出的三处已逐项澄清：电控保证基础姿态1..3且开局默认移动，零姿态仅属违约输入测试；超时后A停止维持旧目标，空闲字段恢复回读，但此前请求仍可能迟到成功；参数拒绝时失败报告的target_value为0，表示未生成有效目标，容量极值测试不代表实际比赛次数。这三处按上述接口前提与现有行为说明，不再统称为三个待修代码缺陷；本次澄清未修改代码。
