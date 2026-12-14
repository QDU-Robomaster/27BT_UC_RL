# HRL 哨兵强化学习训练交接总文档（供后续训练 AI 执行）

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。
>
> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置。

---

## 0. 最高执行纪律（训练 AI 必读，违反即停）

1. **只许训练、只许记录，严禁私自修改决策代码**：
   - 本交接范围内的训练 AI **严禁修改 `27BT_UC` 仓库内的任何源码、执行器、接口、观测契约、Goal 目录或参数配置**（包括但不限于 `src/sentry_decide/`、`src/ros2_libxr/`、`src/rm2027_interfaces/`、`decision.yaml`、`observation_schema.json`、`hrl_goal_catalog.json`、受保护的 A 裁判执行器、B 导航执行器、C 自瞄执行器与串口桥）。
   - 如果你在训练过程中发现**任何疑似需要完善决策代码的地方**（例如：开局无前哨门控下探索困难、Goal 切换频繁、观测特征缺失、动作掩码过严/过松、`AimCue` / `CombatSpinController` 行为与策略配合问题等），**绝对不要自行改动 `27BT_UC`**，只将**复现 seed、训练批次、完整日志片段、量化症状与改进建议**写入训练工作区的 `ISSUE_LOG.md`，在阶段汇报或训练结束后交由所有者审核，**由所有者本人决定并修改决策代码**。
2. **禁止推库与外传**：严禁向任何 GitHub 仓库提交或推送仿真、训练、策略导出与自瞄相关内容。
3. **禁止偷懒降配或越权改标准**：不启用旧 v7/v8/v10 链路、不启用旧 R 系列密集奖励、不把连续训练输入悄悄降为 `float32`、不启用 AMP/TF32、不拿仿真内部隐藏真值喂给 Actor/Critic、不用 Dev/Test 评估样本做参数更新或重采样。

---

## 1. 当前双侧仓库就绪状态（2026-12-08）

### 1.1 决策端仓库 `/Users/a1/Projects/27BT_UC`（只读基线）
已完成改造并在 `chengdong:/tmp/27bt_uc_verify` 通过 `colcon test` 20/20 + `hrl_torch_test.py` + `hrl_inference_integration_test.py`：
- **观测契约 RL I/O v2**：[observation_schema.json](../src/sentry_decide/config/observation_schema.json) 升级为 `sentry-obs-v11-149`（149 维原始 `float64`，5 帧窗口，0 个 `UNAVAILABLE` 字段，解封敌/友 `NaN` 定位、17mm 热量比例、`navigation_phase`、`fold_state` 与敌方完整估计槽）。
- **核心算法组件**：
  - `RobotTrackEstimator`（[track_estimator.hpp](../src/sentry_decide/include/sentry_decide/track_estimator.hpp) / [track_estimator.cpp](../src/sentry_decide/src/track_estimator.cpp)）：4 槽 2D CV-KF，雷达 + 自瞄融合，`FRESH / COASTING(≤1.5 s) / MEMORY(≤15 s) / LOST(>15 s)`。
  - `GimbalCueSolver`（[gimbal_cue.hpp](../src/sentry_decide/include/sentry_decide/gimbal_cue.hpp) / [gimbal_cue.cpp](../src/sentry_decide/src/gimbal_cue.cpp)）：仅输出水平 `AimCue.target_yaw`（不含俯仰角），配合 `ros2_libxr` 独立 UDP 自瞄桥（`autoaim_bridge_node`）。
  - `CombatSpinController`（[combat_spin.hpp](../src/sentry_decide/include/sentry_decide/combat_spin.hpp) / [combat_spin.cpp](../src/sentry_decide/src/combat_spin.cpp)）：20 Hz 发布 `/sentry/spin_omega`。
- **前哨门控开关（已按所有者要求默认关闭）**：
  - [decision.yaml](../src/sentry_decide/config/decision.yaml) 中 `fixed_opening_enabled: false`（默认关闭首次毁站前固定开局接管，`opening.free_decision` 开局第 0 秒即为 `true`）。
  - 训练 AI 无需改动该文件；**首轮直接按“无前哨门控”方案训练纯 HRL 开局与整局策略**，后续如需消融“开/关前哨门控”，记入汇报由所有者决定。
- **训练直接复用的推理/合同模块**：
  - [policy_contract.py](../src/sentry_decide/tools/policy_contract.py)（149 维展开、one-hot 词表、`valid` 位检验、`effective_mask`）
  - [hrl_goals.py](../src/sentry_decide/tools/hrl_goals.py) & [hrl_goal_catalog.json](../src/sentry_decide/config/hrl_goal_catalog.json)（13 个规范 Goal、提前完成立即重选并重置 20 步周期）
  - [hrl_runtime.py](../src/sentry_decide/tools/hrl_runtime.py)（5 帧滑窗、100 ms ±25 ms 边界检查、双层推理接口）

### 1.2 仿真端仓库 `/Users/a1/Projects/27BT-UC-simulation-upload`（训练环境入口）
已完成随机高校匹配、单/双边我方哨兵替换、无拷贝快速通道、多进程向量环境与课程开局预设（配套文档见仿真侧 `HANDOFF_RL_TRAINING.md`）：
- `strategy_sim/school_split.json`：14 校 `10 train / 2 dev / 2 test` 冻结划分，开启 `auto_include_new_in_train: true`。
- `strategy_sim/tools/school_pool.py`：`SchoolPool` 确定性随机抽样、红/蓝/随机/双边替换、`reload()` 热加载增量学校、`pool_hash()` 版本校验。
- `strategy_sim/tools/run_team_match.py`：支持 `--sentry-side random|red|blue|both`、`--sentry-model 2773`、`--blue-sentry-policy`、`--split train|dev|test|all`、`--no-mirror`。
- `strategy_sim/tools/sentry_training_env.py`：可暂停无头训练环境 `SentrySchoolMatchEnv`（支持单侧与双侧 `own_side='both'`；`record_replay=False` 时自动启用紧凑批读观测 + 只读缓存 `arena` 零拷贝快通道；内置官方 v1 前哨势能奖励账本；附带 `sample_curriculum_scenario` 三类关键局面课程预设）。
- `strategy_sim/tools/vector_school_env.py`：基于 `spawn` 持久化多进程的 `VectorSchoolEnv`（原生支持子集 `reset_at(env_ids, ...)` 满足批次收尾规范、`reload_pool()` 阶梯热加校）。

---

## 2. 现有 14 校评估与“边训边导”增量方案

### 2.1 现有 14 校策略盘点与冻结划分

| 划分 | 学校 | 风格预设 | 命中率 | 阵容 `[1, 3, 4, 7]` | 哨兵模式 | 特点说明 |
| --- | --- | --- | ---: | --- | --- | --- |
| **train (10)** | 东北大学 | `aggressive` | 0.297 | `[2711, 2732, 2732, 2773]` | `forward_patrol` | 2026 冠军，折叠过洞前哨突袭 |
| **train** | 华南农业大学 | `balanced_control` | 0.290 | `[2711, 2732, 2731, 2771]` | `own_half_guard` | 2026 亚军，稳健运营控区 |
| **train** | 中国石油大学（华东） | `aggressive` | 0.151 | `[2711, 2731, 2732, 2773]` | `forward_patrol` | 轮腿哨兵映射 2773，高移速过洞 |
| **train** | 五邑大学 | `aggressive` | 0.413 | `[2711, 2732, 2732, 2771]` | `own_half_guard` | 高准度高威胁 |
| **train** | 哈尔滨工业大学 | `default` | 0.213 | `[2711, 2732, 2732, 2771]` | `own_half_guard` | 常规推进基准 |
| **train** | 哈尔滨工业大学（威海） | `aggressive` | 0.125 | `[2711, 2732, 4, 2771]` | `own_half_guard` | 高哨兵巡航速率（0.97 m/s） |
| **train** | 山东科技大学 | `default` | 0.359 | `[2711, 2731, 2731, 2771]` | `own_half_guard` | 双登阶步兵 + 高命中 |
| **train** | 广东工业大学 | `default` | 0.159 | `[2711, 4, 2732, 2771]` | `own_half_guard` | 混编普通+折叠步兵 |
| **train** | 广州城市理工学院 | `default` | 0.221 | `[2711, 2732, 2732, 2771]` | `own_half_guard` | 含独立取料节奏 |
| **train** | 长安大学 | `default` | 0.156 | `[2711, 4, 2731, 2771]` | `own_half_guard` | 慢节奏防守运营 |
| **dev (2 冻结)** | 合肥工业大学（宣城校区） | `aggressive` | 0.279 | `[2711, 2732, 2732, 2771]` | `own_half_guard` | 激进强队，做开发选模 |
| **dev (2 冻结)** | 西北工业大学 | `default` | 0.187 | `[2711, 2731, 2732, 2771]` | `own_half_guard` | 运营偏守，与合工形成对照 |
| **test (2 冻结)** | 江南大学霞客湾校区 | `aggressive` | 0.210 | `[2711, 2731, 2732, 2771]` | `own_half_guard` | 终局一次性留出测试 |
| **test (2 冻结)** | 东莞理工学院 | `default` | 0.272 | `[2711, 2732, 2731, 2772]` | `own_half_guard` | `2772` 登阶哨兵 + 分开取料 |

### 2.2 结论：为什么 14 校足够启动初训，以及如何“边训边导”
1. **足够启动初训**：`train` 池 10 校覆盖三类风格与全底盘类型（$10 \times 10 \times 2 = 200$ 种红蓝异位基础对局），结合双边我方 `2773` 自博弈补齐“11 校原装哨兵偏保守守家”的结构性偏置，立刻可以开训。
2. **剩余几十所高校“边训边导”与阶梯加校规范**：
   - **优先补充风格空白**：在 `chengdong` 上优先导出更多 `balanced_control`（目前 `train` 仅华农 1 所）、`forward_patrol` / 轮腿过洞（`2773`）与登阶（`2772`）哨兵学校（按 `strategy_sim/HANDOFF_TEAM_EXPORT.md` §4.2–4.3 验收）。
   - **每 32 批阶梯式热扩池（不每导一所就频繁变分布）**：按 **Batch 1–32（现有 10 校）→ Batch 33–64（批量纳入新导出并验收通过的学校）→ Batch 65–128（再纳入下一批）** 的节奏，在批次边界将新校目录同步至训练机并调用 `venv.reload_pool()`，同时把新 `pool_hash` 写入运行日志与 checkpoint。
   - **禁止污染 `dev` / `test`**：`school_split.json` 的 `dev`（2 校）与 `test`（2 校）在整个实验周期内绝对冻结，**严禁**把新校加入 `dev`/`test` 或把旧 `dev`/`test` 移入 `train`。

---

## 3. 最优混合训练方案（防欠拟合 + 防过拟合）

同时用上**单边替换**（`own_side='random'`）与**双边替换**（`own_side='both'`）：

### 3.1 三阶段混合 League / PFSP 课程
红蓝两校均独立从 `train` 池随机抽取，我方阵营保持 50/50 红蓝均衡。除正常开局外，仅在 Stage 0 混入少量原生 `scenarios` 课程局面：

| 训练阶段 | 批次数 | 单边对抗高校（`own_side='random'`） | 双边历史快照 PFSP（`own_side='both'`） | 双边同策略自博弈（`own_side='both'`） | 课程开局占比（`sample_curriculum_scenario`） |
| --- | --- | :---: | :---: | :---: | :---: |
| **Stage 0（冷启动破冰）** | Batch 1–24 | **70%** | 0% | **30%**（双侧收样本，2× 吞吐） | **25%**（中场前哨 / 己方防守 / 低弹补给，Dev 仍为 0%） |
| **Stage 1（主攀升期）** | Batch 25–64 | **45%** | **35%**（按 $(1 - p_{\text{win}})^{1.0}$ 抽冻结快照，仅收训练侧） | **20%**（双侧收样本） | **0%**（100% 标准 420 s 完整开局） |
| **Stage 2（鲁棒精调）** | Batch 65–128 | **50%**（含阶梯热加入新校） | **40%** | **10%** | **0%** |

> 快照入池：从 Batch 8 起每 8 批把当前最新未故障权重入池作为只读冻结对手（推理 `argmax`）。

### 3.2 防欠拟合方案（特别是当前 `fixed_opening_enabled: false`）
1. **24 批快速体检 + 10 分钟 BC 预热预案**：
   - 在 `weilai` 先单跑 `seed=101` 的 **前 24 批（约 45–60 分钟）**，重点核查：
     - 前哨争夺/接触率、己方 7 号进入中场 `mid` 比例、Value 解释方差（Explained Variance 应逐步爬升至 `> 0.3`）、Manager / Worker 策略熵衰减是否平滑、KL 早停触发率是否正常；
   - **止损与汇报纪律**：若 Batch 24 时仍在家瞎转学不会出家/摸前哨（EV `< 0.05`、策略熵塌缩或胜率无起色），**停机并写入 `ISSUE_LOG.md` 汇报给所有者**（不要私自修改 `27BT_UC`！）。可选改进（须经所有者确认）：在训练器加 10 分钟规则轨迹行为克隆（BC）冷启动预热，或由所有者决定是否切回 `fixed_opening_enabled: true`。
2. **维持标准大批量与纯净超参**（以 [rl_training_design_config.json](rl_training_design_config.json) 为准）：
   - 每批目标 **32,768 步真实 Worker 动作** + 未闭合 Manager 区间收尾；
   - `Manager/Worker`：`256 -> SiLU -> 256`（`float64`，各自独立，内部共享 Actor/Critic，16 维条件动作 embedding，输出层全零初始化）；
   - `Adam lr = 1e-4`、`gamma = 1.0`、`gae_lambda = 0.99`、`clip = 0.2`、`epochs = 4`、`worker_minibatch = 1024`、`manager_minibatch = 256`、`value_coef = 0.5`、`entropy_coef = 0.01`、`target_kl = 0.01`、`stop_kl = 0.015`、`grad_norm = 0.5`。

### 3.3 防过拟合方案（制度化冻结与选模）
1. **冻结校验集**：`dev`（合工大宣城、西北工业）与 `test`（江南大学霞客湾、东莞理工）严格隔离，绝不进训练或重采样。
2. **每 8 批 48 局确定性 Dev 三桶评估（全部用条件 `argmax`，100% 标准开局 `scenario=None`）**：
   - `dev × train`（16 局）、`train × dev`（16 局）、`dev × dev`（16 局），均按红蓝配对换边（8 种子 × 2，种子 `2000000` 起）；
   - 按红蓝配对做 **10,000 次 paired bootstrap** 计算 $P(\text{win}) - P(\text{loss})$ 及 95% 置信区间。
3. **Train-Dev Gap 监控与选模准则**：
   - 若连续 3 个评估点（24 批）`Train` 上升而 `Dev` 停滞/下滑，立刻停止继续加训并按 **`best-dev`**（三桶等权主指标 → 最低桶分数 → 更早批次）选模；
   - 终局 `test` 仅跑一次（240 局，种子 `3000000` 起，三桶各 60 局 + 独立未见整队 60 局），出结果后绝不回头重选模或调参。

---

## 4. 训练接口与 Sim-to-Real 零偏差对齐清单

> 详见 [rl_training_implementation_spec.md](rl_training_implementation_spec.md) 与 [rl_simulation_interface_handoff.md](rl_simulation_interface_handoff.md)。

1. **观测与掩码**：严格复用 `27BT_UC/src/sentry_decide/tools/{policy_contract,hrl_goals,hrl_runtime}.py`（`sentry-obs-v11-149` 149 维原始 `float64`，5 帧滑窗 `100 ms ±25 ms`，`effective_mask`）；训练中的敌/友雷达坐标需模拟 `NaN` 失踪与同一份 `RobotTrackEstimator` 逻辑，绝不读取 Arena 隐藏真值。
2. **云台水平预瞄与 FOV 遮挡闭环**：根据 C 动作（`target_type (0/1/2), target_id, fire, free_fire`）通过水平 `target_yaw = wrap_pi(atan2(dy, dx))`（无俯仰角）驱动云台受限角速度转向 + ±15° 扫视，目标进入 FOV 且无遮挡才锁定开火，严禁瞬移盲打。
3. **硬安全门控与 `fixed_opening_enabled: false`**：过洞/折叠/未开赛/阵亡期间强制撤火且底盘不自转；哨兵 `2773` 的导航点通过 `SentrySchoolMatchEnv` `{'goal': ...}` 走 `TerrainLocomotor` 五段过洞。
4. **开训前 6 步验收**：静态合同 round-trip → PPO `logp`/KL/熵/GAE 数值验收 → v1 奖励账本 `float64` 守恒（`r_sum = outcome - phi_0`）→ 无更新 4+4 局 → `seed=101` 2 批小跑（`save/load` logits 误差 ≤ `1e-6`）→ 导出 TorchScript 成对模型接入 `hrl_inference_node.py` 走通 ROS/PTY 联调局。

---

## 5. `weilai`（RTX 3090 主力）+ `chengdong`（RTX 5060 Laptop 辅助）双机协同与耗时评估

### 5.1 实测机器硬件与状态（2026-12-08 现查）

| 机器 | 显卡 | CPU / 内存（实测可用） | 磁盘剩余（实测） | 定位与建议并发环境数 |
| --- | --- | --- | --- | --- |
| **`weilai`（主力训练机）** | **NVIDIA GeForce RTX 3090 (24 GB)** | 16 核 / **31 GiB RAM（可用 24 GiB）** | **`7.9 GiB`（93% 满）⚠️** | **主力训练**：建议 **`N = 6 ~ 8`**，台式散热稳，跑 `seed=101` 与 `seed=202` |
| **`chengdong`（辅助机）** | **RTX 5060 Laptop (8 GB)**（当前报 `NVML mismatch` ⚠️） | 32 逻辑线程 / **14 GiB RAM（可用 8.6 GiB）⚠️** | **`5.7 GiB`（97% 满）⚠️** | **辅助训练/评估/导校**：并发**严控 `N = 4`**（防 OOM），重启修复 GPU 后跑 `seed=303`，或专职跑异步 Dev 评估 + 高校导出 |

### 5.2 实测吞吐基准与完整训练时间预估

本机 MacBook Air 实测新优化后 `SentrySchoolMatchEnv` / `VectorSchoolEnv`（含 Rust 引擎 + 7 台背景校队策略）：
- 单环境无拷贝快速通道：`52.7 env-steps/s`（100 步 `1.898 s`，单局打满 420 s ≈ `79.7 s`）
- 4 进程并发 `VectorSchoolEnv(num_envs=4)`：`112.7 env-steps/s`（400 步 `3.551 s`）

计入 `RobotTrackEstimator` + 策略推理 + PPO 4 轮更新（约占 15%–20% 额外开销）及 Stage 0/1/2 平均 ~1.2× 的双边自博弈双倍样本系数，按 `128 批 × 32,768 步 = 419 万步/seed` 估算：

| 执行项目 | 机器与配置 | 预计有效吞吐 | 单批耗时 | 总预计墙钟时间 |
| --- | --- | :---: | :---: | --- |
| **24 批快速体检（`seed=101`）** | `weilai`（3090，`N=8`） | ~220–280 样本/秒 | ~2 分钟 | **约 45–60 分钟** |
| **单颗正式 Seed（128 批）** | `weilai`（3090，`N=8`） | ~220–280 样本/秒 | ~2 分钟 | **约 4.5–5.5 小时** |
| **双机并行完成全部 3 颗 Seed** | `weilai` 串行 `seed=101, 202` + `chengdong` 并行 `seed=303`（`N=4`） | `weilai` ~250 / `chengdong` ~130 样本/秒 | `weilai` ~2.2 分 / `chengdong` ~4.2 分 | **约 9–11 小时（一个通宵全部跑完）** |

> 若单靠 `weilai` 一台机器依次跑完 3 颗 seed（加全部 48 局/次 × 17 次 Dev 评估 ≈ +1.5 小时），约 **15–18 小时**。把 Dev 评估与 `seed=303` 拆给 `chengdong` 异步并行是最省时间的做法。

### 5.3 开跑前必做环境准备清单
1. **先清盘（必须！）**：
   - `weilai`：至少清理或挂载扩展至 **≥ 30 GiB** 可用空间后再开训；
   - `chengdong`：至少清理至 **≥ 20 GiB** 可用空间（不要把 `VectorSchoolEnv` 开超 `N=4`，防止 14 GiB RAM 写满 Swap 卡死）；若要在 `chengdong` 上用 5060 GPU 训 `seed=303`，先通知所有者重启一次 `chengdong` 消除 `NVML Driver/library version mismatch (580.196)`；暂不重启也可直接纯 CPU 跑 48 局 Dev 评估与高校批量导出。
2. **代码同步与 Rust 原生编译**（遵循 `user_global` 与红线：不连 GitHub、`weilai` pip 走清华源）：
   - **严禁同步 `arena1_sim/simulation/target`**（Mac ARM64 二进制在 Linux 上会报 `Exec format error`）：
     ```bash
     rsync -az --exclude .git --exclude __pycache__ --exclude target --exclude runs --exclude out --exclude .arena_data --exclude '*.replay' --exclude '*.log' \
       /Users/a1/Projects/27BT-UC-simulation-upload/ weilai:~/27BT-UC-simulation-upload/
     ```
   - 在目标机原生编译引擎：
     ```bash
     cd ~/27BT-UC-simulation-upload/arena1_sim
     cargo build --locked --release --manifest-path simulation/Cargo.toml
     ```
   - `weilai` 安装 Python 依赖走清华镜像：`pip install -i https://pypi.tuna.tsinghua.edu.cn/simple ...`
3. **训练期禁止录制 `.replay`**（默认 `record_replay=False`），每批原子写入完整 checkpoint（权重、Adam、RNG、`batch_idx`、`pending_reset`、`schema_hash`、`goal_hash`、`pool_hash`），遇到 `NaN/Inf`、KL 异常或 60 s 无进展**立即停机保现场，不覆盖 `latest`**。

### 5.4 Colab Pro 可选第三算力节点（`ssh colab`，`L4 / T4 + High-RAM`）
如需进一步解放 `chengdong` 或并行跑消融/独立 `seed=303`，可直接把 Colab Pro（226 GB 本地高速盘）接入同一 Tailscale 网络作为第三台训练机（已实测跑通免密直连）：
- **本机直连别名**：Mac 本机 [~/.ssh/config](/Users/a1/.ssh/config) 已配置 `Host colab`，会自动从 `/usr/local/bin/tailscale status` 解析当前在线的 `colab-rl*` 节点 IP 并免密登录，后续即使 Colab 切换 GPU / 重启换 IP，训练 AI 仍可直接执行 `ssh colab` 与 `rsync ... colab:/content/`，无需人工改 IP 或加 `-o` 参数。
- **Colab 侧前置条件（由所有者在浏览器操作）**：
  1. 在 `代码执行程序 → 更改运行时类型` 中选择 **`L4` 或 `T4` + 勾选 `高 RAM`**（不选昂贵但 CPU 同样受限的 A100）；
  2. 在保存在私有 Google Drive 的启动 Notebook 中运行两个单元格：挂载 Drive（`/content/drive`）+ 用自用的 `Reusable + Ephemeral` Tailscale Auth Key 启动用户态 `tailscaled --tun=userspace-networking`（密钥仅留在所有者私有 Notebook 内，绝不写入任何仓库或交接文档）。
- **训练 AI 使用 Colab 的硬规则**：
  1. **开机核资源**：先在 `ssh colab` 上执行 `nvidia-smi && nproc && free -h && df -h /content`，确认 CPU ≥ 8 核且 High-RAM 生效后再设 `VectorSchoolEnv(num_envs=6~8)`（若仅 2 核 CPU，并发只开 `1~2`）。
  2. **目录隔离**：源码与 Rust 原生编译放 `/content/`（226 GB 高速本地盘），**严禁跨架构同步 Mac `target/`**，必须先装 Rust 并在 Colab 本机执行 `cargo build --locked --release --manifest-path simulation/Cargo.toml`。
  3. **每批同步 Drive 与幂等恢复**：每个 batch 的原子 checkpoint（`latest`、`best-dev`、快照）与 `ISSUE_LOG.md` 必须实时备份到 `/content/drive/MyDrive/rmuc_private/`；启动脚本须支持空容器冷启动自动解压重编并从 Drive 最新已提交批次无损续训。
  4. **红线不变**：保持 `float64` 禁 AMP/TF32，绝不推 GitHub，绝不修改 `27BT_UC` 决策代码。
