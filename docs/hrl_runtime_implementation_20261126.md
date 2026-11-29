# Goal 调度与 Manager/Worker 部署推理实施记录

> 后续更正：已按用户确认用当前具体业务点导航成功推导到位，移除“缺RFID导致全部HRL关闭”的门禁。参见[业务点到位记录](business_arrival_20261126.md)；下文相关缺口描述为历史状态。固定开局与训练验收仍未完成。

2026-11-26，接续纯 RL 动作接收和 v10-105 五帧观测。用户要求继续，桥及 A/B/C 不改。本批实现部署运行时，不修改训练仓库或仿真仓库、不训练、不部署真实模型、不解除 PAUSE。

## 已实现的部署模块

| 模块 | 行为 |
|---|---|
| `tools/hrl_goals.py` | 读取固定13 Goal目录、核对点表哈希及ID；按部署可得状态计算资格/合法最终点，维护Goal生命周期 |
| `tools/hrl_actions.py` | 完整A/B/C条件动作词表与掩码、合法逐条件argmax、显式RNG诊断抽样、真实前缀log-prob及重算、18整数wire |
| `tools/hrl_runtime.py` | 同一版本成对加载Manager/Worker TorchScript、组合输入、调度和暂停/故障控制，不创建或初始化生产策略 |
| `tools/hrl_inference_node.py` | 订阅原子观测包，单调时钟100ms推进，发布`/sentry/rl/decision`及`/sentry/rl/inference_trace` |
| `config/hrl_goal_catalog.json` | 与设计目录相同的13个Goal及点组；运行时读取副本，避免依赖未安装的docs路径 |

旧 `rl_inference_node.py` 继续明确拒绝启动旧六头路径，错误信息指向新入口，不保留旧模型加载或混合模式。

## Goal 输入与生命周期

观测仍是原值float64五帧1045维。Goal三字段分别one-hot：意图8类（含NONE）、目标组9类、关联实体4类（NONE/1/3/4），共21维，因此当前两层输入为 **1066维**。NONE是无活动任务输入状态，不是Manager可选的第14个动作。

- Manager对合法的13 Goal做一个masked categorical，部署并列logits按Goal编号顺序取首项。输入为采样前Goal；Worker输入为该步实际生效Goal。
- 常规间隔20个有效基础取样步。Goal完成/失控/恢复结束后置NONE，等待原定常规边界；期间没有Worker新动作，不发CANCEL或替代意图。
- 活动Goal失去全部合法最终点，下一有效步立即重选，并从该步重计20步；与常规时刻重合只选一次。
- 全局无候选时不调用两层模型、不清有效五帧窗口；恢复候选后立即选新Goal，不复用旧Goal。
- 观测中断、人工接管、代次/新局/进程变化等使窗口重新收帧，并重置活动Goal；恢复收齐后重选。死亡状态不生成会被现有Guard拒绝的导航动作，复活后重选。
- 候选资格按已定控制码、HP/弹量和部署已知性；不添加前哨优先级或回家偏好。生产manifest中不可用的队友位置仍未知，不能选协同Goal；测试不冒称它在生产可用。

目前只实现调度事实和动作推理，**没有两层奖励区间、暂停奖励归账、GAE、PPO或跨批次闭合采集器**。日志中的Manager/Worker概率是实际提出动作的概率，不表示执行器已接受、更不表示奖励/比赛结果。

## 完整条件动作

固定词表保存所有当前点ID，点/实体按ID升序，STOP为途经词表第一项（内部值-1）；四槽采满后不再采STOP。每个激活条件因子保留head/value/logp；未激活的units、目标ID和路线槽不增加概率因子。提供保存前缀重算接口，拒绝缺因子、多因子或不匹配条件路径。

A、B、C三支不互相输入前缀。A内部：ammo_mode → 条件units → heal_mode → posture；B内部：nav_mode → 条件终点 → 最多4途经点；C内部：target_type → 条件target_id → fire → free_fire。C无目标且fire=1时，只有现有掩码允许的free_fire=1完成路径可选，禁止采样后再偷偷把fire改成0。

A条件掩码核对聚合busy、远程资格、uint16累计容量、金币/队伍额度共享预算，以及明确的本地采购资格与姿态集合。同一动作的ammo和heal不能两头重复承诺同一笔金币。缺合同则报错/暂停，不在采样后修正为另一动作。B的终点受当前Goal点组约束，途经点只受已有合法点集合约束，允许重复/绕行；Goal变化本身不发取消。C角色ID在wire端按己方阵营还原为官方敌方编号一次。

## TorchScript 成对加载合同

生产运行时只加载受信任本地目录中的 `manifest.json`、`manager.pt`、`worker.pt`，不在缺模型时生成随机网络或保底策略。

manifest需包含：

- format=`sentry-hrl-torchscript-v1`、非空pair_id、dtype=`float64`；
- 当前`policy_contract.preprocessing_provenance()`、Goal目录hash、action manifest hash、点表hash及完整有序point词表；
- input_dim=1066、hidden=[256,256]、activation=SiLU、conditional_embedding_dim=16；
- manager_sha256、worker_sha256，与两个文件的实际字节一致。

Manager调用为 `forward(x[1,1066]) -> (logits[1,13], value[1])`。
Worker调用为 `encode(x[1,1066]) -> (hidden[1,256], value[1])`，随后调用 `head(hidden, head_id, prefix_indices[1,N]) -> logits[1,V]`。head顺序由action manifest固定，prefix是实际激活分支的固定词表索引，embedding及每个条件头位于导出的Worker模型内部。模型参数/浮点buffer和输出必须已经是float64，不通过加载时转换掩盖错配。

加载器校验文件/元数据、输入和输出shape/dtype/有限性。架构描述来自导出manifest，**不是对任意TorchScript内部架构的形式化证明**；训练端未来仍须按已定独立256×256 SiLU、策略价值共享、16维条件embedding实现并导出。当前仓库没有新增训练器或宣称已有训练好的两层网络。值/概率非有限或条件合同不匹配会锁存故障，无新动作，不自动换模型/重启。

运行入口（需要已有经过核验的真实模型对、完整合法性与开局合同）：

```bash
python3 /home/chengdong/27BT-UC/src/sentry_decide/tools/hrl_inference_node.py \
  --ros-args -p model_directory:=/absolute/path/to/verified_pair
```

本机系统Python没有torch；通过已有 `/home/chengdong/rl_workspace/.venv/bin/python` 验证了TorchScript调用，没有安装依赖或改变该环境。部署环境须同时能导入torch与ROS；空模型目录只输出no_model诊断，不产生动作。

## 当前生产门禁：仍不能开始正式对局/训练

本批不是绕过观测来源缺口的许可。决策原子包增加 `legality` 和 `opening` 元数据供调度/合法性使用，它们不进入网络特征，也没有改执行器消息。

1. **本地购弹资格不可确认。** 当前A没有可靠的当前机器人站点占用字段。生产包明确 `legality.a_ready=false`、`local_ammo_eligibility_known=false`，并说明原因；运行时暂停为`legality_unavailable`。不把LOCAL永久默默屏蔽后冒充完成完整动作合同。要解除该门禁，需取得部署可用、可核对的资格来源/语义并验证同一条件掩码；本批不改桥/A/B/C补字段。
2. **固定开局路线尚未核验。** 当前指定“左近洞→初始对方前哨”的完整点ID路线约束还没有完成决策侧实现与验证。运行时在自由决策未开放时暂停为`fixed_opening_not_verified`，不会用普通贪心路线替代固定开局，亦未实现资源恢复例外作为已验收开局流程。
3. **首次毁站事实仅保守记录实际观察。** 决策侧记录本局首次新观察到的明确敌方前哨摧毁事件（事件2，参数为敌方实体11或111），首份快照只建立基线，不凭启动时HP=0/阵地控制码/旧事件快照放行。该事实跨普通树重建保持，新局清除。没有事件游标与源时间，未观察到事件就不推测已发生；进程重启不恢复旧局事实。它不补齐上述固定开局路线验证。
4. **没有真实模型、训练器和验收证据。** 下一步仍需两层训练实现/成对导出、权威奖励账本、可暂停采集、策略池及整局/小更新验收。当前临时诊断模型只用于测试，没有部署或用于训练。

因此，**部署侧Goal/条件动作推理模块可在完整合同的诊断输入上运行；当前生产输入仍如实拒绝放行**。不能将测试fixture的完整资格或opening=true值直接用于生产配置。

## 验证

- 构建成功，新增Goal/action/runtime测试进入CTest；全量 **16/16通过**。
- 15项Python运行时用例覆盖：Goal完成等待/20步周期、终点全失效、全局空候选保窗、恢复重选、真实前缀重算、四途经无多余STOP、重复点、共享预算、无目标开火条件、三支前缀隔离、模型故障锁存、死亡暂停，以及Manager输入Goal和Worker生效Goal分离。
- 临时TorchScript诊断对实际前向/加载测试：float64、两层输入/值、条件头调用、保存再加载同输入一致、旧dtype与文件hash错配拒绝。fixture在测试临时目录生成并清理，不是正式训练模型。
- 独立ROS诊断同时验证无模型无动作、加载临时模型对后输出18整数、真实Goal和条件动作、人工接管暂停/五帧恢复、缺资格和开局门禁。这不替代真实生产合同或整局仿真验收。
- 既有生产节点集成测试核对生产包明确标记资格缺失、只凭新明确毁站事件记录放行事实，且普通决策树重建不清本局该事实。
- 本轮62个受保护文件快照无变化；桥、A/B/C实现/接口/执行树、原运行配置和Ports均未改。训练/仿真仓库与暂停门禁未改。

命令和日志位于 `/tmp/hrl-runtime-20261126/`：`build.log`、`ctest.log`、`final-python.log`、`ros-inference-final.log`、保护核对与Harness日志。Torch诊断命令为 `PYTHONDONTWRITEBYTECODE=1 /home/chengdong/rl_workspace/.venv/bin/python src/sentry_decide/test/hrl_torch_test.py`；ROS诊断在source现有ROS/安装环境后用同一解释器执行`hrl_inference_integration_test.py`。没有执行训练更新。

## DeepSeek协作

按用户级deepseek-collaboration技能，从 `/home/chengdong/deepseek-harness` 运行 `timeout 100s pnpm dsh --profile headless`，限定只读总方案Goal节与目录，返回六项边界验收建议，退出0；Codex自行核对并实现上述测试。建议中涉及奖励/跨批次的部分不当作本批已完成。

另一次 `timeout 90s pnpm dsh --profile headless` 限定只读`hrl_goals.py`进行窄范围复核，超时退出124，未形成最终报告，不计作完成的独立审查；过程中的推测未代替Codex判断。架构、核心实现与最终验收均由Codex负责。

最终独立ROS复核已通过。复跑中发现并修正测试对跨话题DDS到达顺序的过强假设：动作与trace分别有序，但不保证两者先后，测试改为排空trace回调后核对；Goal输入/生效语义仍由独立纯逻辑测试精确断言。推理ROS进程的CPU单帧执行显式用1个torch线程，避免默认线程池抢占100ms采样周期；共享加载器不修改训练线程设置。修正后真实TorchScript/ROS测试正常退出0。
