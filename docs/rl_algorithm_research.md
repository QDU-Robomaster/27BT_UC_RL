# 完整 RL 算法研究笔记，非已批准方案

核对日期：2026-11-17。本文记录一手资料、库限制与候选建议，不冻结奖励、网络、训练参数或项目接口，不启动训练。本轮用户已确认存在可重置、可批量跑对局的交互仿真，并明确先讨论完整 RL，半 RL 不作为本轮前置。

## 当前执行器基线

截至2026-11-17，A、B、C的软件接口与独立执行状态已落地，下一步转向决策本身；接入基线见[决策调用A/B/C](decision_executor_contract.md)。当前Decision只自动生成A远程采购，向B提交最终点和空途经数组，并向C提交目标/开火意图。LOCAL_AMMO、主动姿态、完整路线编码和策略消费反馈仍需在决策层接入。

研究中的“执行反馈”必须区分A业务回读终态、B到最终点、C仅收到命令；C没有任务失败、命中或击杀消息，不能把其收件回执作为这些训练奖励事件。三模式、新版动作合同及网络建议尚未因执行器落地而获得实现或训练批准；原算法资料与版本核对结论保持原义。

## 当前问题与参考项目的边界

当前讨论的完整 RL 面向本车的高层决策，包括任务、目标点、完整有向过洞路线、协同、采购和姿态等权限；具体动作合同仍需冻结。路线讨论包括 0～4 次有向过洞、允许重复绕行，不能用一个短期 XY 位移代替完整路线。现有 [roadmap](roadmap.md) 中 T4 也要求先确认权限和动作、观测、执行反馈合同。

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

**循环记忆有独立生命周期。** RecurrentPPO 的 state、episode_start 参数在 API 上都有默认值；持续利用记忆时应传回上一步 state，并在正确 episode 边界复位。进程重启、人工接管、模式切换是否清空或保留记忆须另定合同。LSTM/GRU 能利用历史，不保证恢复从未观测到的信息；未来信息、未获准字段也不能因为进入历史而变成可用观测 [3]。

**DQN 掩码不能只修推理。** 核对源码中，epsilon 探索直接 action_space.sample()，训练 target 对全部 next-state Q 取 max。若选择改造 DQN，应同时处理探索、贪心动作和 bootstrap 的合法动作集合，并在 replay 中保留或正确重建所需上下文；否则非法动作仍可能污染目标值 [6]。

**MAPPO 的 mask 名字不可混用。** 官方 R_Actor 的 masks 用于复位 RNN，available_actions 才表示动作可用性。官方 ACTLayer 的 Discrete 路径传入 available_actions，而本次核对的 MultiDiscrete 路径没有传入；不能仅看到函数签名就认定各种动作组合都已覆盖。集中 critic 可以读取训练期额外状态，但执行 actor 的输入权限仍须独立成立 [10]。

## 基于当前训练条件的候选建议

已有交互仿真，使 **PPO family 成为完整 RL 的合理主线候选**；它支持边交互边迭代策略，不必先把公开轨迹代理标签当作本车真实战略动作。

候选策略可共同编码观测，按依赖关系产生任务及其参数、目标和路线，并逐步施加对应合法集合。此处的 **conditional masked PPO 是待设计的策略实现，不能宣称是 SB3 的某个现成类**。小型 LSTM 可作为优先验证的记忆候选，同时保留动作合同、信息权限相同的无记忆 PPO 对照。历史消融、同观测不同历史案例及部署状态生命周期检查应决定记忆的实际收益；不能直接承诺某种网络最优。需要循环和掩码同时工作时，选择自定义 masked recurrent PPO 或已核对的其他实现。

如果目前只有一个可训练、可控制的哨兵策略，先按单智能体问题建模更直接；队友和敌方的存在本身不是采用 MAPPO 的充分条件。只有明确要同时训练多个合作决策体，并能提供相应多智能体环境、奖励与训练信息合同，才有必要把 MAPPO 提升为主候选。

BC / IQL 可作为日志利用和离线对照支线；SentryWeave 的 DT 是一个实现参考，尚无本项目证据支持将 DT 作为第一版。离线拟合误差、FQE 或反事实回放均不能代替交互仿真的闭环收益验证 [sentry]。上述均为研究建议，未替用户确定奖励、仿真真实性验收、网络规模、决策周期、超参数或正式训练方案。

最低方案仍需确认：完整 RL 的具体权限与关联动作合同；观测白名单、未知值、合法历史及记忆复位；仿真单步与宏动作时长、终止/截断和执行反馈；奖励目标与禁止的投机行为；固定对手、地图和种子的验收指标。本文不为这些项目擅自定值。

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
