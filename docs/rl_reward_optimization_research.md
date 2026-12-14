# 整局奖励优化研究笔记

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

核对日期 2026-11-20（观测契约以最新 [RL I/O v2](rl_io_contract.md) 为准）。本文围绕整局胜平负和前哨势函数给出候选比较方法。仿真可批量跑局，具体 API、场景控制和正式结算字段仍待用原始回放核对。本轮完成文献核对和实验设计，训练保持暂停。 [奖励设计 v1](rl_reward_design.md) · [RL I/O v2](rl_io_contract.md)

先重放成对轨迹，确认失守再夺无法额外赚取过程分。未来比较奖励时，用正式赛果给策略排序，检查过程反馈能否让相同预算的训练更早达到可用水平。赛果和前哨过程分同时保留，便于定位两者背离的轨迹。

## 用正式赛果选择奖励

把势函数权重和 Worker 场景预训练视作候选配置。内层按各自奖励训练策略，外层让每个策略用同一批整局场景打比赛，记录正式胜、平、负。按 `J = (胜局数 − 负局数) / 已正式结算局数` 比较，并单列缺失结算的局数和原因。缺失可能改变候选排名时，以所有预定比赛为分母，把未知赛果全部取负和全部取胜，报告 `J` 在这两种情况下的范围。Eimer 等研究发现，RL 调参结果对种子敏感。他们建议基线使用等量的调参预算，并在未参与调参的种子上测试。 [Eimer 等，ICML 2023，§4.3、§6][eimer]

| 候选选择方法 | 在项目里的用法 | 何时升级 |
| --- | --- | --- |
| 小网格和消融 | 先用仅赛果和赛果加前哨势函数两组比较。若有收益，再扫当前权重附近少量取值，最后固定权重单独验证 Worker 预训练的贡献 | 候选少时给每组相同预算，能直接判断是哪项变化影响赛果 |
| Successive Halving / Hyperband | 给各候选相同的首段训练预算，用完整对局验收阶段模型，再给较好的候选追加训练资源。Hyperband 用多组起始预算覆盖不同淘汰速度 | 先用小网格估计短预算下赛果排名的稳定性。若各组早期都很少获胜，或名次随预算明显变化，延后淘汰并保留完整预算对照。 [Li 等，JMLR 2018，§3.1–3.2、算法 1][hb] |
| BOHB | 候选参数变多且整局训练昂贵时，用已评估的配置拟合模型，提议下批配置，再用 Hyperband 分配训练预算 | BOHB §5.4 包含一个 PPO 摆杆实验。是否适合本项目，取决于多次整局评估的噪声和短预算的区分度。 [Falkner 等，ICML 2018，§4.1、§5.4][bohb] |

预先给定对手、地图、阵营和起点的测试分布。各组用相同的对局场景和对局种子配对评估，在固定交互预算处记录胜平负和 `J`，预算计入 Worker 场景预训练。最终用独立的训练种子重训入围配置和基线，再用保留的场景与对局种子复验，报告 `J` 的差异和置信区间。配对重采样应保留同场景中的基线与候选配对，也保留同一训练运行中的相关对局。一份策略打很多局只能估计该策略在所测场景中的波动。Agarwal 等按任务分层、以训练运行重采样构造区间，指出独立训练运行太少时区间覆盖率可能下降。 [Agarwal 等，NeurIPS 2021，§4.1 和图 6][agarwal] · [Eimer 等，ICML 2023，§6][eimer]

研究中的样本量结果针对其基准任务。项目可从短跑中估计每组赛果差异和方差，再按实际想识别的最小收益扩样。多个对手场景可以补报四分位均值 IQM，但主要指标仍是预先定义权重下的 `J`，并逐组展示弱项。若仿真支持独立随机流，配对评估可同步与策略动作无关的外部随机事件。两条轨迹可以以不同顺序消费同一随机流，复用初始种子后需要验证对应事件是否仍共享随机数。 [Agarwal 等，§4.1、§4.3][agarwal] · [Glasserman 与 Yao，§2.1、§2.3][crn]

## 区分奖励效果和对手分布

AlphaStar 的 PFSP 按估计胜率抽取冻结的历史对手，论文另用独立验证代理评估泛化。可先借鉴对手池与独立验收的做法。给规则对手和场景加版本，保留不同打法、强度和阵营，奖励对照之间复用同一采样条件。对手太弱时赛果饱和，对手太强时各配置可能都失败，这两种情况都难以区分权重。如果后续已经能保存和互换双方策略，再为训练池加入历史快照，并用原来的评估对手重新测量。PFSP 改变训练所遇到的对手，权重搜索改变策略所收到的过程反馈，分别消融可以定位收益来自哪里。 [Vinyals 等，Nature 2019，Methods → Multi-agent learning、Analysis → Agent sets][alphastar]

PBT 是在线超参数搜索。其原文通过复制较优模型和修改超参数，让多个训练运行探索不同参数日程。套到奖励权重上，应先保证每条完整轨迹使用固定的奖励版本，并把切换后 critic 与轨迹价值的口径一并验证。固定权重小网格更适合此时的基线，能区分参数效应并直接比较赛果。 [Jaderberg 等，PBT，§3 与算法 1][pbt]

## 用反例查防刷分

Skalse 等按策略排序定义奖励投机。给定环境和候选策略集合，如果有一对策略在代理奖励和真实奖励上的排序相反，代理奖励就可被利用。在他们讨论的 MDP 中，若两种奖励的期望回报各自都随策略变化，且任意一对平稳策略都不会出现排序反转，那么它们对全部平稳策略的排序相同。评估时可以用正式赛果和过程分的排序反转来选取值得回放的对局。 [Skalse 等，NeurIPS 2022，§4.2 定义 1、§5 推论 1][skalse]

固定起点、累计折扣和赛果，用「一直守住」与「主动放弃，再夺回同一点」的成对脚本审计。比较训练实际收到的总回报，覆盖反复易手、切换 Goal、复活、截断、观测缺失和奖励后处理。给分不等时，检查在哪一步破坏了势函数的抵消。再加入有外部压力的撤退和后续反攻作对照，检查行为诊断有没有把有效撤退当成投机。对将来新增的代理指标，若它升高而正式赛果下降，按对手和阵营回放代表性对局。 [奖励设计 v1 的防刷分验收](rl_reward_design.md#5-防刷分验收)

## 赛果出现太晚时重新分配回报

RUDDER 让序列模型学习预测整局回报，再把预测的变化归到对应的决策区间。逐局保持重分配前后的总回报相同，足以保留各策略的期望回报及最优策略。论文 §3 式 (4) 用实际终局回报扣除已分配的部分，得到最终修正项。现有 `γ = 1` 的设定下，可以在真正结算区间补上这笔差额。Manager 和 Worker 仍从同一份逐区间回报聚合。 [Arjona-Medina 等，NeurIPS 2019，§2 定理 1、§3 式 (4)][rudder] · [HRL 段回报](rl_reward_design.md#4-整局-hrl-的计分)

先看简单势函数有无改善。若已有覆盖目标场景和不同赛果的完整回放，且两组策略都难以将终局信号分配到早期决策，再以相同训练预算比较 RUDDER 候选。预测模型可能把特定对手脚本或出生点和胜负关联起来。即使逐局回报守恒，这种相关性也可能误导中间步骤的信用分配。用独立场景检验前期预测和赛果收益，复核回报守恒。序列模型的训练标注可以用终局结算，策略推理仍按冻结观测取输入。

## 已确认偏好和约束时再引入额外目标

人工能稳定比较片段时，可以用轨迹对上的选择、平手或不可比较标签学习偏好。Christiano 等用片段的预测奖励之和拟合标注，按 §2.2.2 处理平手和不可比较。若要诊断守站质量，标注时配对相同起点和作战压力，展示足以判断后果的上下文，并同时收集主动刷分和必要撤退的例子。可先将这些标签用于验收或 Worker 场景。整局赛果已经可定义时，替换为偏好奖励需要先明确赛果之外要保留的行为目标。 [Christiano 等，NeurIPS 2017，§2.2.2–2.2.3][pref]

有足量、场景匹配的专家示范时，可考虑逆强化学习。最大熵 IRL 从示范拟合能解释其行为的奖励和轨迹分布，文中指出多个奖励权重可以解释同一批最优轨迹。现有执行回执和赛果可以支撑审计，专家真实动作和当时掌握的信息仍需专门取样。 [Ziebart 等，AAAI 2008，Background][irl] · [执行器反馈合同](decision_executor_contract.md)

如果以后确认了可从仿真日志直接量化的约束，可以把赛果留作目标，再给约束值设单独的上限。CPO 使用的是策略下的期望累计成本约束，论文的界限允许近似满足。实际界限依赖折扣等建模条件，本项目的有限局长和 `γ = 1` 需要独立验证。对「故意失守」这种涉及动机的判定，先使用可复现的配对脚本和回放诊断。 [Achiam 等，ICML 2017，§3、§5.3 命题 2][cpo]

## 补充阅读如何对应当前设计

| 材料 | 用在哪里 |
| --- | --- |
| Wiewiora 的 PBRS 与初始化 | 对表格式 Q 更新和特定选动作规则证明等价。可帮助理解早期探索，但不能直接推导本项目 PPO 的学习过程等价。 [Wiewiora，JAIR 2003，§2、定理 1–2][wiewiora] |
| Pardo 的时间限制 | 用实际剩余比赛时间表达有限局长。区分规则的终局和外部采样窗口结束，后者从本局最后状态继续估值。 [Pardo 等，ICML 2018，§2–3][pardo] |
| Options 与 MAXQ | 现有段回报直接对应 SMDP 的持续时间折扣。MAXQ 另外把父任务价值拆成子任务和后续完成价值，属于可比较的另一种层级结构。 [Sutton 等，§3 式 (6)、(8)][options] · [Dietterich，JAIR 2000，§4.1 定义 6][maxq] |
| Ma 等的辅助奖励与 Müller、Kudenko 的 PBRS 分析 | Ma 等训练独立奖励助手并在连续控制上评估。用户给出的 `2502.01307` 研究势函数平移和初始化。HPRS 的对应论文是从任务规范构造多目标势函数，适合任务规范已有清楚优先级时参考。 [Ma 等，ICML 2024][ma] · [Müller 与 Kudenko，2025][mueller] · [HPRS][hprs] |
| Goodhart 与代理奖励压力测试 | 用回归型、极端型、因果型、对抗型四类补充检查清单。随后在仿真中用规则结果不变的重帧、截断和切 Goal 做应保持得分不变的测试。 [Manheim 与 Garrabrant，§1–4][goodhart] · [Evaluator Stress Tests，§3 与附录 C][est] |

[eimer]: https://proceedings.mlr.press/v202/eimer23a/eimer23a.pdf
[hb]: https://jmlr.org/papers/volume18/16-558/16-558.pdf
[bohb]: https://proceedings.mlr.press/v80/falkner18a/falkner18a.pdf
[agarwal]: https://proceedings.neurips.cc/paper_files/paper/2021/file/f514cec81cb148559cf475e7426eed5e-Paper.pdf
[skalse]: https://proceedings.neurips.cc/paper_files/paper/2022/file/3d719fee332caa23d5038b8a90e81796-Paper-Conference.pdf
[rudder]: https://papers.nips.cc/paper_files/paper/2019/file/16105fb9cc614fc29e1bda00dab60d41-Paper.pdf
[pref]: https://proceedings.neurips.cc/paper_files/paper/2017/file/d5e2c0adad503c91f91df240d0cd4e49-Paper.pdf
[irl]: https://cdn.aaai.org/AAAI/2008/AAAI08-227.pdf
[cpo]: https://proceedings.mlr.press/v70/achiam17a/achiam17a.pdf
[crn]: https://business.columbia.edu/sites/default/files-efs/pubfiles/4261/glasserman_yao_guidelines.pdf
[alphastar]: https://www.nature.com/articles/s41586-019-1724-z
[pbt]: https://arxiv.org/pdf/1711.09846
[wiewiora]: https://people.eecs.berkeley.edu/~pabbeel/cs287-fa09/readings/potential_based_shaping_equals_initialization.pdf
[pardo]: https://proceedings.mlr.press/v80/pardo18a/pardo18a.pdf
[options]: https://ics.uci.edu/~dechter/courses/ics-295/winter-2018/papers/Sutton-Precup-Singh-AIJ99.pdf
[maxq]: https://www.cs.cmu.edu/afs/cs/project/jair/pub/volume13/dietterich00a.pdf
[ma]: https://proceedings.mlr.press/v235/ma24l.html
[mueller]: https://arxiv.org/abs/2502.01307
[hprs]: https://arxiv.org/abs/2110.02792
[goodhart]: https://arxiv.org/html/1803.04585v4
[est]: https://arxiv.org/html/2507.05619v2
