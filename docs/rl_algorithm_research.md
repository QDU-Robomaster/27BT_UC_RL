# 完整 RL 算法研究与首版选择

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

> 实现收口：2026-11-25 用户要求一次性完成设计。当前实现默认值与训练预算统一以 [完整 HRL 首版总方案](rl_training_implementation_spec.md) 及其配套 JSON 为准；本文保留先前讨论和来源记录，若有“待定”或旧值冲突，以总方案为准。设计收口不表示代码、运行验收或正式训练已经完成。
2026-11-25 最新决定：连续数值直接保留观测合同定义的原值和原单位，坐标保留原坐标；不做额外缩放、归一化、标准化或数值裁剪。此前的固定尺度、区间和尺度常数提案全部取消。枚举 one-hot、二值/有效位、未知值识别继续保留；现有合同已单独定义的热量比例字段保持其定义，不额外缩放。此决定不授权改变既有坐标转换、外部观测合同或受保护执行器。


资料核对日期：2026-11-17；首版选择更新于 2026-11-25。本文记录一手资料、库限制与已确认选择，不表示训练已获批准，也不冻结尚未确定的训练参数。本轮用户已确认存在可重置、可批量跑对局的交互仿真，并明确先讨论完整 RL，半 RL 不作为本轮前置。

## 当前执行器基线

截至2026-11-17，A、B、C的软件接口与独立执行状态已落地。当前旧版 Decision 只自动生成 A 远程采购、向 B 提交最终点和空途经数组、向 C 提交目标/开火意图；LOCAL_AMMO、A 姿态、完整路线和策略消费反馈尚未接入当前决策层。这些是实现进度，不改变完整 RL 已确认沿用的 A/B/C 合同。

“执行反馈”必须区分 A 业务回读终态、B 到最终点、C 仅收到命令；C 没有任务失败、命中或击杀消息，不能把其收件回执作为这些训练奖励事件。完整 RL 的策略接入和训练尚未实现；半 RL 与保底也不是当前已存在的模式。原算法资料与版本核对结论保持原义。

## 当前问题与参考项目的边界

完整 RL 首版采用 Manager/Worker HRL：Manager 选择 Goal，Worker 选择现有点、完整路线，并生成完整 A/B/C 联合动作；A、B、C 均沿用现有接口、动作语义和合法性门控。路线须保留有序途经点语义，不能用短期 XY 位移代替完整路线。观测/反馈与仿真适配的核对仍在进行；详细 Goal 和动作边界见 [HRL 实现设计](hrl_implementation_design.md)。

[SentryWeave 的离线 RL 文档（固定提交）][sentry] 明确写的是：BC、IQL、Decision Transformer；73 维观测；最长 5 秒后的归一化 XY 位移；动作从日志轨迹构造，属于代理标签，**不是真实导航命令**。在线模型参与可行规则候选的效用混合，再仅细化已胜出的非紧急 SUPPORT/DEFEND 任务的目标坐标；不能自行改变胜出任务类型、区域或关联机器人。因此可以参考其数据分组、泄漏检查、未知值处理及离线对照方法，不能据此认定本项目应照搬离线算法、73 维观测、连续位移动作或规则仲裁权限。

## 候选适配表

下表描述核对版本的现成实现能力；“原生不支持”不等于算法在理论上无法扩展。

| 候选实现 | 离散高层动作 | 部分可观测 / 记忆 | 动作合法性掩码 | 对完整 RL 的含义 |
|---|---|---|---|---|
| **sb3-contrib MaskablePPO** | Discrete、MultiDiscrete、MultiBinary；无 Box 动作 | 官方明确不支持循环策略；可在输入中提供获准历史和显式任务态，但是否足够要实测 | 现成支持；True 表示合法 | 适合先验证离散动作与掩码闭环；关联动作不能仅靠独立 MultiDiscrete 头完整表达 [1][2] |
| **sb3-contrib RecurrentPPO** | 支持 Discrete / MultiDiscrete / MultiBinary，也支持 Box | 原生 LSTM；线上需跨步维护 state，并在 episode 边界正确复位 | 官方类没有 action_masks 接口 | 可作为记忆增强方向；与 MaskablePPO 不是两个可直接叠加的开关 [3][4] |
| **SB3 DQN** | 仅 Discrete；不支持 MultiDiscrete | 无原生循环策略 | 无现成 action_masks 接口 | 可作小型固定离散动作的对照；组合动作枚举及完整掩码改造需要额外工作 [5][6] |
| **SB3 SAC** | 仅 Box 连续动作 | 无原生循环策略 | 无离散候选掩码接口 | 与本轮离散高层任务/点/路线选择不直接匹配；这只是该实现的限制，学术上存在离散 SAC [7][8] |
| **官方 MAPPO / R_MAPPO** | 官方代码有离散及其他分布分支 | 循环 actor/critic 可选；核对代码用 GRU | Discrete 分支支持 available_actions；不可泛化为所有分支均已支持 | 主要服务合作多智能体学习；单车策略控制、其他队友仅作为观测，不自动需要 MAPPO [9][10] |

## 决定实现成本的细节

**关联动作是完整 RL 的主要选型约束之一。** 例如任务改变合法目标，起点和前一步过洞方向改变后续合法路线，采购还可能与资源和状态相关。MaskablePPO 的 MultiDiscrete 分布是各分量分别 softmax、分别掩码，再合并 log-prob；一个分量的静态掩码不能直接表达“选完本次任务后另一个分量才允许某点”的全部联合约束。合法组合枚举、条件动作头或自回归解码属于需要比较的实现选择，均不是标准 MaskablePPO 自带能力 [2]。

**掩码要贯穿采样、训练和部署。** MaskablePPO 的 rollout 保存当时掩码，更新时用同一批掩码计算 log-prob；官方要求评估使用专用 MaskableEvalCallback / evaluate_policy，推理显式传入 action_masks [1][4]。这里“一致”指合法性定义及每个决策处的应用一致，不是不同状态的掩码数组相同。若实现条件动作，应核对整组动作的概率和 PPO ratio 是否对应实际采样过程。不能只在模型输出后替换非法动作，却声称训练优化的是替换后的策略。

Actor 的候选集合和合法掩码也属于观测通道：不能利用部署时不可获得的仿真真值生成候选或掩码，从而间接泄漏情报。当前任务、首次毁站等业务事实应显式保存，不依赖 RNN 自行记住；记忆网络不取代已有业务状态合同。

**循环记忆有独立生命周期。** RecurrentPPO 的 state、episode_start 参数在 API 上都有默认值；持续利用记忆时应传回上一步 state，并在正确 episode 边界复位。用户已确认首版不使用循环网络，策略使用最近五帧与 Goal 条件输入。若后续经对照再加入 LSTM/GRU，新局、HRL 进程重启及人工接管结束时的处理沿用已定的清空/重选规则；未来可能出现的模式切换合同另行确定。循环网络能利用历史，不保证恢复从未观测到的信息；未来信息、未获准字段也不能因为进入历史而变成可用观测 [3]。

**DQN 掩码不能只修推理。** 核对源码中，epsilon 探索直接 action_space.sample()，训练 target 对全部 next-state Q 取 max。若选择改造 DQN，应同时处理探索、贪心动作和 bootstrap 的合法动作集合，并在 replay 中保留或正确重建所需上下文；否则非法动作仍可能污染目标值 [6]。

**MAPPO 的 mask 名字不可混用。** 官方 R_Actor 的 masks 用于复位 RNN，available_actions 才表示动作可用性。官方 ACTLayer 的 Discrete 路径传入 available_actions，而本次核对的 MultiDiscrete 路径没有传入；不能仅看到函数签名就认定各种动作组合都已覆盖。集中 critic 可以读取训练期额外状态，但执行 actor 的输入权限仍须独立成立 [10]。

## 基于当前训练条件的候选建议

2026-11-25，用户确认完整 RL 首版采用 **PPO family**。已有交互仿真支持边交互边迭代策略，不必先把公开轨迹代理标签当作本车真实战略动作。

首版策略采用自定义 **conditional masked PPO**：Manager 和 Worker 使用完全独立的前馈 MLP，各自有策略/价值头，都以最近五帧和当前 Goal 为条件输入，并应用动态合法掩码。Goal 的意图、目标组和实体分别 one-hot，缺省值使用 `NONE` 类别；观测枚举字段也 one-hot，二值/known 标志保持 `0/1`，连续有效值保留原值和原单位，不做额外缩放、归一化、标准化或裁剪；已定义的热量比例保留大于 `1`。one-hot 展开不会改变观测 schema 的序列化槽位数。这不是 SB3 某个现成类可直接替代的能力。用户确认首版不使用循环网络；只有同观测历史消融显示明确短板时，才把 LSTM/GRU 作为后续对照。

如果目前只有一个可训练、可控制的哨兵策略，先按单智能体问题建模更直接；队友和敌方的存在本身不是采用 MAPPO 的充分条件。只有明确要同时训练多个合作决策体，并能提供相应多智能体环境、奖励与训练信息合同，才有必要把 MAPPO 提升为主候选。

BC / IQL 可作为日志利用和离线对照支线；SentryWeave 的 DT 是一个实现参考，尚无本项目证据支持将 DT 作为第一版。离线拟合误差、FQE 或反事实回放均不能代替交互仿真的闭环收益验证 [sentry]。用户已确定 HRL、团队奖励、PPO 系列、条件掩码、无循环首版、两层独立前馈 MLP 和按批更新；仿真真实性验收、超参数和正式训练方案仍未确定。

连续值不再设置缩放常量；所有连续有效字段保留原值和原单位（与 [RL I/O v2 观测结构与有效性规范](observation_structure_review.md) 一致）。

单字段缺失规则已确认：连续值未知时数值填 `0`，同时对应 `valid/known=0`；真实零值保持有效；枚举未知使用独立 `UNKNOWN` 类别。已有有效位复用；缺少有效位的连续字段允许从明确哨兵或可靠来源派生模型侧有效位，不新增外部观测槽位。不能判定缺失的字段列为接入缺口，具体展开顺序须版本化。未知哨兵须先识别，不能直接缩放裁剪。

最低方案仍需确认：逐字段有效性来源、缺少有效位时的编码；仿真宏动作时长、终止/截断和执行反馈；固定对手、地图和种子的验收指标。两层使用同一整局团队奖励，首版不启用 Worker 场景预训练，见 [奖励设计 v1](rl_reward_design.md)。Goal 重置、人工接管后的重选、进程重启后的清空、首版不使用循环记忆，以及两层按批固定版本并分别更新均已确定。

2026-11-25，用户确认两层策略的 MLP 隐藏层首版使用 SiLU；尚未进行本任务激活函数对照实验，不能声称 SiLU 已实测最优。用户随后确认 Manager、Worker 各使用两个 256 宽隐藏层，彼此不共享参数；用户确认各自内部的策略头和价值头共用两层隐藏层，再分别输出动作 logits 与标量价值。动作 logits 和价值标量输出不统一附加 SiLU。

2026-11-25，用户确认两层各自使用 Adam、固定学习率 `1e-4`、PPO clip `0.2`、每批最多 4 轮更新、全局梯度 L2 范数上限 `0.5`，target KL 为 `0.01`，实测超过 `0.015` 提前结束该层本批更新。两层独立检查与停止，γ 保持 `1`。这些是首版优化起点，未实测最优；剩余损失、采样及验收配置另定，不启动训练。详细配置见 [HRL 实现设计](hrl_implementation_design.md)。

2026-11-25，用户进一步确认每批累计 32768 条真实 Worker 动作样本，Manager 使用同期真实决策样本；Worker/Manager 更新小批量分别为 1024/256，尾批保留。非终局批次截断保留环境、Goal 和五帧历史并续接价值；每次小批量更新后检查 KL，超过 0.015 停止该层本批更新；出现非有限损失、梯度或参数则停止更新并保留诊断，不静默改配置重跑。并行环境数、上层未闭合转移及剩余训练设置另定。

2026-11-25，用户确认 GAE，λ 按每 100 ms 基础步 0.99、跨 k 步使用 `0.99^k`；优势不额外标准化或裁剪。价值损失采用均方误差、系数 0.5、不做价值裁剪；两层熵系数各 0.01，仅统计实际激活且合法的条件动作分布。奖励不额外缩放或裁剪，γ 保持 1。以上是首版配置，未运行训练或验证稳定性。

## 已验证与未验证

- **已验证：** 上表的官方文档声明、指定源码分支的动作分布和接口；SentryWeave 固定提交的公开数据/动作/权限说明；DeepSeek 一次文本复核正常结束。源码只下载至 `/tmp/rl_algorithm_research_20261117`，未安装库或执行训练代码。
- **未验证：** 本项目仿真的具体 API、规则/对手/延迟覆盖、动作映射与奖励正确性；本地安装版本；ONNX/运行时对循环和条件解码的支持；任何算法的闭环胜率、收益、泛化、样本需求及实车效果。本文没有运行算法实验或回归测试。
- **建议冻结后再验证：** 所有合法组合及全非法集合语义、采样与 log-prob 对应关系、训练/评估/推理的掩码合同、episode 与记忆复位、单次宏动作的时长和折扣、可复现对手/地图/种子与数据分组。它们是算法比较所需条件，未在本文定值。

## DeepSeek 独立复核记录

类型：有限文本 review；工作目录 `/home/chengdong/deepseek-harness`；只提供公共算法事实，禁止工具、联网、读取文件、修改代码/配置或训练。下列为实际调用，终端 exec session 为 **55476**，进程 **exit 0**；未返回另一个 Harness 会话 ID。启动时提示 SOCKS 型 all_proxy 不受支持、该 scheme 直连，随后正常返回，因此未修网关、重试或切换 API。

```bash
pnpm dsh --profile headless 'Goal: 对下列公共算法事实做一次独立技术复核，指出有实质影响的错误与过度推断。Workspace and allowed files: /home/chengdong/deepseek-harness；这是纯文本 review，仅使用本消息，不读取项目、凭据或其他文件。Allowed actions / side-effect limits: 只输出分析；不调用工具、不联网、不读写文件、不修改代码或配置、不启动训练。待核对事实：1. sb3-contrib MaskablePPO 支持 Discrete/MultiDiscrete/MultiBinary 动作，原生不支持循环策略；掩码 True 表示合法，训练、评估和线上推理需一致使用。2. sb3-contrib RecurrentPPO 用 LSTM，支持离散动作；predict 需要传 state 与 episode_start；官方实现没有 MaskablePPO 的 action_masks 接口，不能仅将两个类开关组合得到循环加掩码。3. SB3 DQN 仅支持 Discrete 动作、无原生循环策略或动作掩码接口；若自定义掩码，随机探索、贪心选择及 next-state Bellman 最大化均应限制合法动作。4. SB3 SAC 仅支持 Box 连续动作，不能直接用来选离散目标点；这不代表学术上不存在离散 SAC。5. 官方 marlbenchmark/on-policy MAPPO 面向合作多智能体，可用集中训练 critic、分散 actor，R_MAPPO 代码有循环 actor 与离散 available_actions。只有一个可训练哨兵、队友作为观测，不自动构成需要 MAPPO 的问题。6. LSTM 可利用历史但不保证找回未知信息；动作掩码只声明不可执行动作，不应自动夹带未确认的战术偏好。Acceptance checks: 逐条检查适配与限制，严格区分实现限制和算法原理，不编造项目效果、实验结论或项目决策。Return format: 最多 800 中文字；列重大修正、可接受结论、仍需验证；明确本次没有运行实验。'
```

Codex 独立验收：采纳其“state / episode_start 是可选参数，但持续记忆与边界必须正确维护”的措辞修正，并核对 MAPPO 的 RNNLayer 为 GRU。未采纳其对当前 MultiBinary 支持的推测：官方文档与源码明确支持一维 MultiBinary(n)，对应每个二值分量的两个取值；多维 MultiBinary 需先展平 [1][2]。复核不构成项目测试或训练结果；Harness 输出自述未读文件、未联网、未做实验，本次执行日志也未出现工具调用记录。

## 一手来源及版本

文档页面为检索当日的 master，可能随上游变化。重要源码已用固定 SHA 重新下载并确认与本次读取内容相同：SB3 `0cdcd200deef06b9ad0af72f6ddfb07c06c6df39`；sb3-contrib `a8af63682070df0bda9707400b2e971055600910`；MAPPO `de66d7a4b23fac2513f56f96f73b3f5cb96695ac`。SentryWeave 固定为 `6320ddc0fc28ce2ce2bffac077dadebf220788ab`。

1. [sb3-contrib MaskablePPO 官方文档][1]；[invalid action masking 原论文](https://arxiv.org/abs/2006.14171)。
2. [sb3-contrib 掩码分布源码：分量独立性及 MultiBinary 支持][2]。
3. [sb3-contrib RecurrentPPO 官方文档][3]；[RecurrentPPO 源码](https://github.com/Stable-Baselines-Team/stable-baselines3-contrib/blob/a8af63682070df0bda9707400b2e971055600910/sb3_contrib/ppo_recurrent/ppo_recurrent.py)；[继承的 predict 接口](https://github.com/DLR-RM/stable-baselines3/blob/0cdcd200deef06b9ad0af72f6ddfb07c06c6df39/stable_baselines3/common/base_class.py#L537)。
4. [MaskablePPO rollout / predict / train 源码][4]。
5. [SB3 DQN 官方文档][5]；[DQN 原论文](https://arxiv.org/abs/1312.5602)。
6. [DQN 探索与 target 最大化源码][6]。
7. [SB3 SAC 官方文档][7]；[SAC 原论文](https://arxiv.org/abs/1801.01290)。
8. [Soft Actor-Critic for Discrete Action Settings，作者论文][8]，说明不能把 SB3 SAC 的动作空间限制推广为所有 SAC 变体。
9. [MAPPO 作者仓库][9]；[MAPPO 原论文](https://arxiv.org/abs/2103.01955)。
10. [MAPPO 动作分支源码][10]；[循环 actor](https://github.com/marlbenchmark/on-policy/blob/de66d7a4b23fac2513f56f96f73b3f5cb96695ac/onpolicy/algorithms/r_mappo/algorithm/r_actor_critic.py)；[GRU 实现](https://github.com/marlbenchmark/on-policy/blob/de66d7a4b23fac2513f56f96f73b3f5cb96695ac/onpolicy/algorithms/utils/rnn.py)；[离散 available_actions 实现](https://github.com/marlbenchmark/on-policy/blob/de66d7a4b23fac2513f56f96f73b3f5cb96695ac/onpolicy/algorithms/utils/distributions.py#L64)。

[sentry]: https://github.com/yelle233/SentryWeave/blob/6320ddc0fc28ce2ce2bffac077dadebf220788ab/docs/offline-rl.md
[1]: https://sb3-contrib.readthedocs.io/en/master/modules/ppo_mask.html
[2]: https://github.com/Stable-Baselines-Team/stable-baselines3-contrib/blob/a8af63682070df0bda9707400b2e971055600910/sb3_contrib/common/maskable/distributions.py
[3]: https://sb3-contrib.readthedocs.io/en/master/modules/ppo_recurrent.html
[4]: https://github.com/Stable-Baselines-Team/stable-baselines3-contrib/blob/a8af63682070df0bda9707400b2e971055600910/sb3_contrib/ppo_mask/ppo_mask.py
[5]: https://stable-baselines3.readthedocs.io/en/master/modules/dqn.html
[6]: https://github.com/DLR-RM/stable-baselines3/blob/0cdcd200deef06b9ad0af72f6ddfb07c06c6df39/stable_baselines3/dqn/dqn.py
[7]: https://stable-baselines3.readthedocs.io/en/master/modules/sac.html
[8]: https://arxiv.org/abs/1910.07207
[9]: https://github.com/marlbenchmark/on-policy/tree/de66d7a4b23fac2513f56f96f73b3f5cb96695ac
[10]: https://github.com/marlbenchmark/on-policy/blob/de66d7a4b23fac2513f56f96f73b3f5cb96695ac/onpolicy/algorithms/utils/act.py
