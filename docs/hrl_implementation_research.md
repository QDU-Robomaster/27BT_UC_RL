# HRL 实现机制研究，候选设计依据

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

核对日期：2026-11-19。本文只研究实现机制，**不冻结架构、算法、Goal 词表、奖励、网络或持续时长，不开始训练**。论文事实、实现推论与项目待决策事项分别说明；论文中的实验收益不作为本项目效果承诺。

当前项目约束以最新 [RL I/O Contract v2](rl_io_contract.md) 为准（本文为 2026-11-19 机制研究笔记）：外部观测仅为 A/B/C 最近 5 帧；最终动作仍为 A 采购/姿态、B 最终点及 0..4 个途经点组成的完整路线/取消、C 目标/开火。现有 A/B/C 执行器继续作为动作接收方；本文不授权修改转接桥、A/B 执行器及其接口、执行树或运行配置。以下 manager/worker 是候选决策层内部角色，不将论文中的底层机器人关节控制直接映射为本项目执行器改造。

## 1. Options、持续动作与 SMDP 回报

### 已核对事实

[Sutton、Precup、Singh 1999][options-doi] 在 §2（期刊页 186）将 option 定义为三部分：起始集合 `I`、内部策略 `pi`、终止条件 `beta`。执行期间仍按内部策略选择动作，并非把同一条原子动作机械重复。§3 Theorem 1（页 188）说明：在底层 MDP 上，从固定 options 集合选择 option 并执行到其终止，得到 SMDP。§2 还允许依赖 option 启动以来历史的 semi-Markov options，以表达超时等语义。

§3 式 (6)、(8)、(9)（页 189–190）把持续期间的奖励与后续价值按底层时间折扣；§3.2（页 195）直接给出 SMDP Q-learning 更新，其 `k` 是实际经过的底层步数，`r` 是这段时间内的累计折扣奖励。保持该目标时，可写为：

```text
R_t^(k) = sum_{i=0}^{k-1} gamma^i * r_{t+i+1}
target   = R_t^(k) + gamma^k * V(s_{t+k})
```

这里 `gamma` 以底层一步为单位。式中的 `V` 可表示相应策略下后续价值；论文 SMDP Q-learning 使用下一状态合法 options 的最大 Q 值。真正 episode 终止不继续 bootstrap，依据 §1 的 episodic-task 定义（页 186）；采样截断是否代表真正终止，不能只凭名称判断。

### 对本项目的含义与边界

若候选 manager 的一次 goal 跨 worker 多步保持，且训练目标仍按 worker 步计时，manager 样本就应保留实际 `k`、期间奖励、结束位置及结束原因，计算对应的累计奖励和 `gamma^k`。超时、提前结束或中断会改变实际 `k`；不能把所有样本都当成固定长度，也不能只保留最后一步奖励、却声称优化相同的底层折扣目标。这是上述公式的实现推论，不是已批准的数据结构或奖励设计。

另行定义按 manager 决策次数折扣的目标在数学上可以成立，但它改变了时间语义；不能与底层一步折扣混称。HIRO 正文 §3.1/§3.3 展示收集 `c` 步奖励序列、转换为奖励和，本次不据此声称 HIRO 的每个训练实现都采用 `gamma^c`。多步折扣的依据是 options 原文。

该定理不证明最近 5 帧观测构成 Markov 状态，也不自动给神经网络或部分可观测环境提供表格型收敛保证。它不决定本项目的 goal、终止规则、奖励值、决策频率或 `gamma`。

## 2. Goal-conditioned worker 与 manager 的接口、时间尺度

### 已核对事实

[HIRO，Nachum 等 2018，arXiv v4][hiro] 的 §3.1、Figure 2（论文页 3–4）给出具体两层接口：高层每 `c` 步重新产生 goal `g_t`；中间步骤通过固定函数 `h` 更新 goal；worker 以状态和 goal 为输入，输出环境原子动作。§3.2 式 (2)（页 5）为相对状态差 goal 定义：

```text
h(s_t, g_t, s_{t+1}) = s_t + g_t - s_{t+1}
```

它让 goal 向量随状态坐标变化而更新，以维持同一个绝对目标；因此中间步骤不是每次重新选择高层意图，也不是简单把同一数值向量原样保持 `c` 步。该转移函数也用于 §3.3 的高层经验重标过程。论文随后用式 (3) 定义其特定的距离型内在奖励；这只说明该论文如何训练 worker，不批准本项目采用相同 goal 空间或奖励。

[FeUdal Networks，Vezhnevets 等 2017，PMLR 正式版][fun] 的 §1、§3 给出另一个具体接口：manager 产生学习到的潜在空间方向 goal，worker 据外部观测、自身状态及 goal 产生原子动作。§3.1、式 (3) 池化历史 goals，§3.2 式 (5) 以未来 `c` 步状态变化定义 manager 的预测尺度。§4.1（PDF 页 4）明确写出 dLSTM 只更新部分内部状态，但整体仍能处理每步输入并每步更新输出。因此，“不同时间尺度”不意味着所有 HRL 都严格每 `c` 步才调用一次 manager；HIRO 的周期发 goal 和 FuN 的历史 goal 池化不能混为同一机制。

### 对本项目的含义与边界

可借鉴的是“内部目标由 manager 生成，worker 在目标约束下持续做决策”的分工。中间 goal 不是新的外部传感来源，也不能借此加入 A/B/C 最近 5 帧之外的外部信息。worker 最终仍须形成完整的既定 A/B/C 动作，而非把 B 的完整路线输出缩减为一个短期 XY 位移。

若 goal 跨步持续，内部控制状态的生命周期必须明确，包括创建、保持/更新、完成/失败/超时、中断/取消，以及 episode 重置、进程重启和人工接管时如何处置。哪些事件结束 goal、何时重选、是否传入某层策略，仍由项目设计决定；5 帧外部历史本身不会自动保存一个更早创建、仍在执行的 goal。

两篇论文采用不同的 goal 表示与训练方法；它们不确定本项目 Goal 词表，也不证明需要采用连续潜在向量。FuN 使用循环网络不等于 HRL 必须使用 RNN；两层角色也不自动构成合作多智能体训练，更不能据此推出 MAPPO。本文没有核对任何现成 RL 库是否完整支持本项目所需的层级、关联动作、掩码和内部状态管理。

## 3. Worker 更新造成的非平稳与冻结/迭代训练的局限

### 已核对事实

HIRO §3.3（页 5–6）明确指出：worker 改变后，相同高层 goal 的旧经验可能产生不同的底层动作序列和高层状态转移，造成高层训练的非平稳问题。论文提出按当前 worker 对过去动作序列的似然重标高层 goal；式 (5) 给出其近似目标，正文明确称实际候选搜索为近似。这不是对任意离散业务 goal、完整路线动作或任意算法的通用修正证明。

HIRO §5.2 “With pre-training”（页 9）实测一种替代方案：先预训练 worker，再冻结 worker，仅训练高层。在其较难导航任务中，该方案有害；在较简单、较同质的 Ant Gather 中有明显优势。作者解释较难任务的不同阶段需要不同底层行为，持续学习有助于满足新区域的 goal。这些是该论文环境及实现下的实验观察，不能推广为冻结 worker 一定好或一定差。

### 对本项目的含义与边界

阶段内冻结 worker 可以固定“由 worker 参数更新引起”的那部分高层转移变化，因而是可讨论的训练稳定策略；它不消除对手、环境、goal 表示或其他组件变化造成的非平稳，也不保证 worker 能力已覆盖 manager 未来需要的目标。冻结是候选工程选择，不是论文证明的通用最佳方案。

交替训练、分阶段解冻等方案仍需另行设计。只要 worker 再次改变，旧 manager 数据与新 worker 的兼容性就需重新评估；曾经冻结不等于永久解决 replay 失配。数据版本、重采样、清理或重标策略都属于待决策事项，本文不选择其中一种。论文也不证明任意冻结/交替流程能达到联合最优或保证收敛。

## 候选机制的代价对照

| 机制 | 可以借鉴的实现价值 | 必须另行承担的代价/验证 |
|---|---|---|
| 固定 options / 持续 goal，按实际 `k` 记账 | 明确动作持续、终止和时间折扣语义 | 起始/终止规则、内部状态及可用能力覆盖；5 帧观测是否足够仍未验证 |
| HIRO 式 manager + goal-conditioned worker | 明确两层输入输出和周期 goal 接口 | 连续相对状态 goal、距离奖励和 off-policy 重标与本项目业务动作的适配，均不可直接照搬 |
| FuN 式潜在方向 goal | 展示不同时间尺度与历史 goals 的一种具体机制 | 表示学习、goal 池化、循环状态和专用更新的成本；并非通用 HRL 必备组件 |
| 先训练并冻结 worker，再训练 manager | 阶段内减少 worker 更新带来的高层转移变化 | 目标能力覆盖和阶段适配；解冻后旧数据再失配；无通用最佳性保证 |

以上只比较机制，不是算法排名或本项目选型。尚未核对：本项目训练环境接口、奖励、目标可达性、goal 持续步数、决策周期、训练库实现、部署运行时能力及任何闭环性能。本轮未安装训练库、未运行训练或项目测试。

## 一手来源与核对位置

1. **Sutton, Precup, Singh (1999)**，*Between MDPs and semi-MDPs: A framework for temporal abstraction in reinforcement learning*，Artificial Intelligence 112:181–211。[DOI/出版页][options-doi]；[作者 Satinder Singh 的论文目录][options-author]及其[原文 PS 存档][options-ps]。本次还读取了[期刊原文 PDF 副本][options-pdf]，用于核对印刷页码和公式；这是论文全文，不是二手解读。位置：§2 页 186–187；§3 Theorem 1 页 188；式 (6)–(9) 页 189–190；§3.2 页 195。
2. **Nachum et al. (2018)**，*Data-Efficient Hierarchical Reinforcement Learning*，本次读取 arXiv `1805.08296v4`（2018-10-05），[摘要/版本页][hiro-abs]、[论文全文][hiro]。位置：§3.1 / Figure 2 页 3–4；§3.2 式 (2)–(4) 页 5；§3.3 式 (5) 页 5–6；§5.2 “With pre-training” 页 9。
3. **Vezhnevets et al. (2017)**，*FeUdal Networks for Hierarchical Reinforcement Learning*，[PMLR 官方出版页][fun-page]、[正式论文全文][fun]。位置：§1；§3 / §3.1，式 (1)–(4)；§3.2 式 (5)–(6)；§4.1。注意 PMLR 正式版与 arXiv 初稿公式编号不同，本文 FuN 编号均按 PMLR 版。

[options-doi]: https://doi.org/10.1016/S0004-3702(99)00052-1
[options-author]: https://web.eecs.umich.edu/~baveja/Options.html
[options-ps]: https://web.eecs.umich.edu/~baveja/Papers/aij.ps.gz
[options-pdf]: https://people.cs.umass.edu/~barto/courses/cs687/Sutton-Precup-Singh-AIJ99.pdf
[hiro-abs]: https://arxiv.org/abs/1805.08296v4
[hiro]: https://arxiv.org/pdf/1805.08296v4
[fun-page]: https://proceedings.mlr.press/v70/vezhnevets17a.html
[fun]: https://proceedings.mlr.press/v70/vezhnevets17a/vezhnevets17a.pdf
