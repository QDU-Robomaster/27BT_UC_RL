# v10-105 观测与五帧预处理实施记录

> 后续更正：已按用户确认用当前具体业务点导航成功推导到位，移除“缺RFID导致全部HRL关闭”的门禁。参见[业务点到位记录](business_arrival_20261126.md)；下文相关缺口描述为历史状态。固定开局与训练验收仍未完成。

> 同日后续已实现Goal调度、条件动作与成对TorchScript推理入口，当前状态和生产门禁见[HRL运行时记录](hrl_runtime_implementation_20261126.md)。本文保留观测批交付时状态。

2026-11-26。用户授权落实下一步观测输入工作；桥及 A/B/C 的实现、消息、执行树和既有运行配置不改。本批只实现决策侧观测适配与共享编码，不实现 Manager/Worker、Goal 调度或训练，不解除训练 PAUSE。

## 已完成

- `observation_wire` 升为 `sentry-obs-v10-105`：第 23/24 槽为 `total_damage_ally/total_damage_enemy`，移除 `damage_difference/in_combat`，追加 `self_weapon_heat_known/self_17mm_heat_ratio`。从第 46 槽开始的旧稳定字段下标保持不变。
- `config/observation_schema.json` 同时作为版本化 feature manifest：105 个字段逐项记录类型、单位、参考系、来源、缺失哨兵、有效位依赖、可用性和完整枚举词表。它是决策/模型 schema，不是 A/B/C 运行配置。
- 所有模型使用的 A 当前字段来自决策侧同一个 `/referee/state` 缓存快照，配套本地接收时间；不再依赖不同客户端订阅回调恰好同一时刻更新。现有 Ports 继续提供数据源守卫、B 位姿与 C/自瞄观测，不改 Ports 或执行器。
- 共享 `tools/policy_contract.py` 负责训练/部署一致的原值编码：float64、不缩放、不标准化、不裁剪。类别按显式词表 one-hot，UNKNOWN 独立一类；没有伴随有效位的连续/二值字段增加模型侧有效位，有现成 known/tracking 的有符号坐标和方位复用原位。非有限数变字段无效，不进入网络；位置有效不证明 HP 有效。seq/stamp 不进入模型。
- 当前 manifest 展开每帧 **209 维**、五帧 **1045 维**，维数从字段表计算。这里只是观测部分，未拼接将来 Manager/Worker 使用的 Goal 三字段 one-hot；不把 1045 当作最终网络宽度。
- `ObservationWindow` 显式接受调用方时钟：部署为单调时钟、训练为仿真时钟。每 100 ms 采样一次最新新序号包，容差 ±25 ms；不按到包次数推进，不按值是否相同去重，不插值、不补帧、不追赶连发。漏点/倒退清窗，当前合法取样点可作为新窗口首帧。
- 新局、决策树重建、决策进程重启、整帧失效、人工导航占用清窗；收齐五帧才 ready。同一生产进程的旧序号/旧代次和已退休进程的数据不能重放。人工占用/无效包即便出现在两个采样点之间，也会在接收时清窗。这里只提供重选 Goal 所需的代次/暂停事实，不宣称 Goal 已实现。
- 裁判 2000 ms、位姿 500 ms 是必需源；自瞄 300 ms、雷达 300/1000 ms 为局部有效性/状态门限。接收后到采样点经过的时间也计入年龄；新组合序号不会刷新其子源年龄。
- 旧 5 Hz、六头/13 整数的 `rl_inference_node.py` 改为明确报错的退役入口，防止它拿新版 schema 继续归一化、加载旧模型或生成不兼容动作。没有保留可运行旧推理/混合策略分支。

## 决策侧观测包与调试入口

现有 `/sentry/rl/input` 仍为未修改的 `DecisionInput` 消息，原子携带同序号 105 槽与掩码。

新增决策专用 `/sentry/rl/observation_packet`（`std_msgs/String` JSON），把下面内容放在一份原子包内，不新增或修改执行器接口：

- schema、来源 profile、生产进程实例、决策树 epoch、本局 generation、组合 sequence；
- frame_valid、navigation_phase，以及各来源本地接收年龄与可得源年龄；
- 相同 sequence 的原始 105 槽和现有动作掩码。

`tools/hrl_observation_node.py` 订阅该包，每 100 ms 调用共享窗口，发布 `/sentry/rl/model_input`（JSON）：ready/原因、抖动、manifest/编码指纹、float64 编码数据及窗口五个 sequence/取样时间等元数据。该节点**没有动作发布器**。后续 HRL 应直接复用同一编码/窗口模块；JSON 输出用于联调核对，不是已经实现推理。

运行已有构建版本的决策节点后，可单独启动观测适配器：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 /home/chengdong/27BT-UC/src/sentry_decide/tools/hrl_observation_node.py
```

时钟仅在各自进程内作差，`stamp_ms`/ROS header 不用于跨进程新鲜度相减。A 没有提供服务器测量年龄，因此包内 `source_age_ms=null`，不能拿本地到达时间冒充服务器新鲜度。位姿和自瞄也不根据未知来源时钟补造源年龄。

## 明确的生产字段缺口

这些非必需字段以 manifest 的 `production_availability=UNAVAILABLE` 强制 unknown；即使输入出现看似合理的默认值，生产编码也不会偷偷启用。若以后来源合同改变，须显式更新 manifest/指纹并重新验收。

| 字段 | 当前处理与原因 |
|---|---|
| `phase` | 旧手写战术阶段生成器已删除，保持 UNKNOWN；不是用裁判 game_progress 冒充 |
| 队友位置及敌方位置/known/visible | A 没有逐轨迹已知性与测量年龄；不能从有限坐标或默认 `(0,0)` 推导可信有效位。当前位置槽中性化，known=0；队友 HP 单独保留，与位置有效性无关 |
| `fortress_allowance` | 现有 A 不提供该旧储备发弹量字段，不用堡垒激活状态替代 |
| 五个 `*_rfid` | A 没有当前机器人站点占用字段，不用增益点激活或坐标猜测占用 |
| 热量 known/ratio | A 已含热量和上限，但未冻结首个有效值/未知哨兵约定。当前 known=0、ratio=0 占位；不把默认 0 当有效，也不擅定 65535 为未知。序列化器在明确 known 的测试中保留 ratio>1，不裁剪 |

双方总伤害已有 A 来源，uint32 最大值可以由 float64 精确表达；已有 A float32 坐标的上游舍入不会被 float64 恢复。所有缺口均未通过仿真隐藏真值补齐，也未修改奖励定义。

这些缺口会限制未来协同 Goal、站点采购等能力；**观测适配可运行不等于完整 HRL 已满足开训条件**。下一批仍需实现/验收 Goal 合法性和生命周期、固定开局门控、两层网络及完整条件动作掩码，再处理奖励与采集训练闭环。

## 验证与保护范围

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
cmake --build build/sentry_decide -j4
ctest --test-dir build/sentry_decide --output-on-failure -j4
```

纯 Python 合同测试覆盖：uint32 分辨率、真实零与未知、枚举 UNKNOWN、binary 有效位、已知位置不证明 HP、有符号 -1 坐标/方位、不可用字段强制屏蔽、两侧坐标不重复转换、五帧顺序、新序号相同值、采样缺口/抖动/倒退、断流、局部源陈旧、人工占用、重建/跨局/重启、旧包重放、训练/部署共享编码一致、旧归一化模型拒绝。

真实 ROS 集成测试同时启动决策和 10 Hz 观测适配器：红蓝两侧观测、最大 uint32 总伤害一路到模型输入、非零热量仍不伪造 known、来源年龄 null 的语义、五帧 ready、树重建重新收窗和断流失效；继续覆盖原有纯 RL A/B/C 调用回归。

本轮开始时对 **62 个**受保护文件建立工作区内容快照，涵盖桥、A/B/C 生产实现/接口/执行树、原运行配置及 Ports；核对未变化。不以仓库原有未提交改动归因本轮。测试只改变决策观测和集成断言；训练/仿真仓库、模型、门禁及实验未改。

构建、CTest、保护核对及 Harness 日志保存在 `/tmp/rl-observation-v10-20261126/`，临时目录不是长期模型/实验产物。

最终构建成功；全量 CTest **15/15 通过**。随后 Python 输入校验收尾后，新增/更新的 **16 项**编码/窗口合同测试全部通过，真实 ROS 决策＋10 Hz观测适配集成再次通过。没有学习更新、训练或模型部署验收。

## DeepSeek协作与Codex核对

按用户级 `deepseek-collaboration` 技能，在 `/home/chengdong/deepseek-harness` 调用 `timeout 120s pnpm dsh --profile headless` 委派限定文件的只读来源盘点（A消息、Ports适配、内部类型、观测设计）。该次最终退出0，指出热量首值、RFID/储备额度、位置有效性与HP有效性需分开；Codex核对源码后独立实现。不采纳报告中“(0,0)必被旧边界检查排除”或混淆己方/敌方姿态枚举的推断：旧检查实际包含边界0，己方基础姿态为1..3。

初次从主仓库用 `pnpm --dir` 调用 Harness 被 pnpm 版本检查拒绝，没有运行审查；随后从 Harness 目录用既有入口正常运行，未修改其依赖或配置。

第二次只读复核限定 `policy_contract.py` 和 `hrl_observation_node.py`，120秒超时退出124，没有最终报告，不记作完成的独立审查。过程中提出“单个异常自瞄身份会清掉整窗”的风险；Codex自行核对后改为仅丢弃该局部轨迹，并加入友方/有效敌方混合轨迹测试。结构错误、关键源无效仍清窗；两者不能混淆。其余过程推测不当结论。实现、测试和最终验收由Codex负责。
