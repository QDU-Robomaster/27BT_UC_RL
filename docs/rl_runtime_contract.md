# RL 当前接入契约

线路观测固定为 `sentry-obs-v8-103`，逐维定义以 `src/sentry_decide/config/observation_schema.json` 为唯一机器依据。[观测说明](observation_v8.md)。旧118/132维模型不兼容。

## 输入与离散动作

订阅 `/sentry/rl/input`，类型 `rm2027_interfaces/DecisionInput`，默认20Hz。同一条消息携带sequence、schema_hash、103维观测及动态掩码。不要自行拼接两个异步话题。

模型选择固定词表中的离散目标点，不回归任意坐标。动态掩码判断当前可用点、隧道、目标和采购权限。点与隧道分别合法不保证组合合法，执行层仍检查二者一致性。不存在点号只用于故障注入，正常模型固定词表不会生成该值。

部署模型为六头：nav、tunnel、target、fire、ammo、hp。点ID和隧道ID固定；目标词表使用敌方兵种号1/3/4/7。NONE、FREE以及两个前哨采用推理脚本的固定附加槽位，不放进机器人词表。发送 `/sentry/rl/decision` 时解码为13个整数，目标机器人号还原为裁判ID，op字段6–9必须为0。推理默认5Hz，不重复发送同一sequence。

## 裁判位置与敌我ID预处理

当前预处理为referee-to-own-v3，代码唯一来源为src/sentry_decide/tools/policy_contract.py。ROS位置与位移均在固定红方原点referee_field；模型入口仅对蓝方已知位置与位移旋转一次，未知值按known标志保留。元数据/队色清零；官方敌人ID按人工own_team转成角色1/3/4/7，输出恢复官方ID，6号空中目标过滤。

雷达/裁判原始位置直接使用。出生点NAV的odom按红方T或蓝方S∘T进入裁判系，目标用逆变换。decision.yaml只保存红方模板与一次红方标定，蓝方几何由代码旋转。旧v6/v7包及来源指纹不符的模型均被拒绝，不能改标签冒充新版。详见[坐标约定](referee_nav_frames_20261101.md)。

归一化、采样动作/logp、PPO来源与导出指纹门禁保持；当前仍无正式模型，PAUSE保持。

## 导出与部署

训练仓 `/home/chengdong/rl_workspace/sentry_rl/sentry_rl/export.py` 的 `export_bundle` 导出字典：schema_hash、preprocessing、model_torchscript字节、mean/std列表、normalization_clip、固定vocabulary，以及input_provenance、预处理源码/字段表指纹、normalization_count、normalization_sha256和ppo_updates。部署同时核对来源、统计摘要和至少一次完整生产接口PPO更新；这些检查不证明策略训练充分。

checkpoint格式升级为3，保存来源和最后完整更新使用的统计。裸tensor诊断、缺来源的旧checkpoint、未完成更新或更新后单独修改的归一化统计均不能导出。完整checkpoint可覆盖失败更新后的同一实例。旧bundle缺少来源字段需重新验证并导出。

部署采用weights_only读取容器，并加载TorchScript；不依赖训练仓的Python模型类。导出文件仍只应来自受信任的本地训练产物。

```bash
source /opt/ros/jazzy/setup.bash
source /home/chengdong/27BT-UC/install/setup.bash
python3 /home/chengdong/27BT-UC/src/sentry_decide/tools/rl_inference_node.py \
  --ros-args -p model:=/绝对路径/model.pt -p dry_run:=false
```

模型尚不存在。接口刺激、随机网络导出回归和短局验证都不是正式训练。

## 仲裁与停止

默认profile=0：影子运行，执行保底。profile=1：有效RL优先。profile=2：雷达STALE/LOST且关键决策与保底有分歧时退回保底。任何档位都必须经过Guard；safe名称不代表安全证明。

RL接收年龄<500ms，观测序号差不超过ceil(tick_hz × rl_timeout_ms / 1000)才新鲜（默认20Hz为10帧）。非法请求立即拒绝，按不同观测序号计数；达到rl_reject_limit（默认25）进入10秒冷却。启动、断流、非法输出或冷却后，连续3个有效新输出才恢复。正常驻留和过洞锁定不计为模型犯错。旧版固定4帧恰好等于5Hz输出周期，会因正常调度抖动频繁掉回保底，已改为与500ms时限一致。阈值是当前工程配置，仍需进一步任务验证。

定位无效或实际裁判数据过期时停车禁火，保底不能修复这些传感器缺失。己方身份由开局人工 own_team=red/blue 指定；未配置则拒绝启动，不核实裁判ID，也不因裁判ID缺失/冲突停车。过洞过程保持折叠安全，不能因接管自动展开。单帧比赛阶段异常停止动作但不清空整局记忆；持续准备/自检/倒计时2秒后才确认新局重置。

哨兵不通过起伏路段，路径避让由导航负责：仿真NAV过滤对应区域，实车NAV在代价地图设置禁行区域并考虑整车外形与净距。按用户最新决定，决策层不新增起伏禁区、点过滤或停车守卫，不新增导航ROS协议；RL与保底继续使用现有离散目标和正式导航/折叠接口。目标点本身合法不能证明中间路线合法，导航组须完成对应联调。当前普通ROS+PTY接口已通过六洞各一次forward静态固定已有目标用例，完整证据见simside `runs/six_tunnels_costmap_center_final_v4_20261101/`；不代表双向、动态障碍、整局或实车验收。之前包含额外atomic导航协议的六洞记录仅为历史。

`/sentry/decision_trace`（String JSON，默认20Hz）和decision_log记录RL原始请求、保底、最终动作、接管原因及观测。仿真只通过这个ROS话题把决策叠加到Arena回放。

## 奖励口径（2026-11-01）

当前采用“结果优先”奖励：实际伤害、击杀、前哨/基地状态、有效补给和终局结果进入训练候选；不因为换点次数或在点位停留时间本身扣分。R15 的“站在敌人与家之间”暂不启用，因为站位不能证明拦截成功，且可能诱导策略站桩；保留敌人实际逼近家区的 R16_defense 和真实战果项。R27/R28 同样禁用，避免把合法回防、守洞、等待裁判/机构反馈误判成策略错误。禁用项不计入训练完整性门禁，后续只有在有对局数据证明指标与胜负一致时再重新设计。

训练采集器位于训练仓 `sentry_rl/ros_collector.py`，Actor 只接收 `/sentry/rl/input`。仿真真值通过 `/sentry/sim/training_frame` 单独传给采集器，包含每个20Hz物理帧、唯一 episode、实际执行 action/trace/orders、事件和终局；真值不得进入策略输入。必须先收到tick0并回执 `/sentry/sim/training_ready`。缺帧、乱序或被改写的执行/采样关联使整局失败；保底与未关联动作单独审计，不贴成RL样本。保留原始采样动作和logp，以 Guard 最终动作记录实际执行；控制时长按真实物理tick计入折扣。

自然引擎终局结算一次、bootstrap为0；墙钟截止仅标记truncation，不推断胜者或补造终局奖励。片段因保底接管而结束时，只有对应边界观测已到达才能计算bootstrap。最后一个片段若只有截断、没有可用的边界观测，则保持未完成并拒绝PPO。缺权威奖励或诊断数据同样拒绝PPO。

最新普通接口真实ROS+PTY诊断：随机未训练Actor在200个连续物理帧中产生45个采样、42个执行片段，正常关闭且未失败，墙钟截止留下1个未解边界，正确拒绝PPO；记录为训练仓 `handoff/records/collector-20261101/ordinary_center_actor_210.jsonl`。另一个3秒自然终局诊断收到60个物理帧并仅结算一次R0c。失败启动和早期诊断原样保留。这些记录验证采集接口，均不产生正式训练数据或模型。ROS collector仍缺R14、R17–R19、R20–R26共11项权威奖励接线；R15/R27/R28为明确禁用项。`PAUSE`、`ready=false`和`argv=[]`保持。

行为树每帧obs/mask/fallback/raw/safe现通过真正BT黑板端口传递，Context只保留长期上下文；输入和动作线路不变。参见[黑板与端口](behavior_tree_blackboard_20261101.md)。
