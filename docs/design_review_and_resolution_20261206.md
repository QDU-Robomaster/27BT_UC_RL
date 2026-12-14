# 设计评审记录（2026-12-06）

## 用户已给出的答复

| 编号 | 本轮答复 | 出处 |
|---|---|---|
| H1 保密范围 | 仿真、自瞄的代码及相关设计均不得外传。两个上游仓库均为只读。 | 本轮用户原话“代码以及相关设计不允许外传”；[项目协作约束](../AGENTS.md) |
| H2 裁判链路 | “比赛瞬间断连只是小概率事件，没必要考虑。”这条答复针对上一轮提出的比赛结束瞬间断联场景。 | 本轮用户原话；[总方案 §4.2](gimbal_cue_and_track_estimator_design_20261206.md) |
| H3 决策进程 | 用户对交接稿自行加入的失联联动提出异议，原话为“谁让撤回预瞄和自瞄的？” | 本轮用户原话；总方案对两个通道的原始说明见 [§5.1](gimbal_cue_and_track_estimator_design_20261206.md) |
| H4 固件范围 | 仅敌/友坐标在无有效定位或超 `1.0 s` 未更新时按 IEEE 754 `NaN` 上报；操作手 `map_target_x/y` 保持无目标填 `(0, 0)`，严禁填 `NaN`。 | 用户原话“只支持按 `NaN`”；[电控清单](ec_interface_requirements_20261206.md#L16) |
| H5 电控接口范围 | 电控通过 `ahrs_quaternion` 上报姿态。初始虚拟云台正轴由己方朝向对面，红蓝方向相反。电控无需提供 `ahrs_yaw_offset`。 | 用户原话“`ahrs_yaw_offset`不需要由电控给”。[电控清单第 6 项](ec_interface_requirements_20261206.md#L20) |
| M1 红蓝车辆编号 | 红蓝指车辆所属阵营。四辆地面车的编号为红方 `1/3/4/7`、蓝方 `101/103/104/107`。 | 用户要求修正 M1。见[通信约定：坐标与身份](communication_design.md#坐标与身份)。 |
| M2 基地 | 决策不进攻基地。双方基地血量、基地防御状态和基地阵地控制状态从 v2 策略观测删除。 | 用户原话“决策不需要这些了，不需要进攻基地”。见 [RL I/O 契约](rl_io_contract.md)。 |
| M5 姿态与预瞄 | `AimCue` 仅发水平绝对目标偏航角 `target_yaw`（`rad`，`[-π, π]`，正前 `0` 左正右负），**不传俯仰角**（云台俯仰由自瞄/云台自主负责）；`/sentry/aim_targets` 附带 `gimbal_yaw` 与 `atan2(-x, y)` 相对角。 | [总方案 §5](gimbal_cue_and_track_estimator_design_20261206.md) · [已确认要求](new-design/confirmed-requirements.md) |
| M6 无敌禁火 | 完整落实 Q91（8a-1）：`enemy_major_status==2/3` 逐目标禁火；仅敌 1 号重装 `status==255` 且位于对方补给区/装配区时保守禁火。 | [总方案 §4.4](gimbal_cue_and_track_estimator_design_20261206.md) · [已确认要求](new-design/confirmed-requirements.md) |
| M7 开火规则 | 确认三级安全开火优先级 + 固定开局途中自卫 + 自由阶段 `allowed_targets` 为空才放行 `free_fire`。 | [总方案 §4](gimbal_cue_and_track_estimator_design_20261206.md) |
| 链路与自转拓扑 | 采用方案 A（串口 8 话题不变，独立 UDP 桥 `autoaim_bridge_node` 对接本地自瞄）；底盘自转由决策 `CombatSpinController` 20 Hz 发 `/sentry/spin_omega` 给导航栈合成下发，电控不新增受击事件。 | [总方案 §2/§4](gimbal_cue_and_track_estimator_design_20261206.md) · [已确认要求](new-design/confirmed-requirements.md) |

## 已闭环索引

| 编号 | 核对项 | 最终处置 |
|---|---|---|
| L1 | 通信方向的叫法 | 统一沿用 [通信约定](communication_design.md#L19)“6 上行 + 3 下行”口径。 |
| L2 | 本机临时路径引用 | 已从 [总方案](gimbal_cue_and_track_estimator_design_20261206.md) 移除 `/tmp/bsp-linux-autoaim-ro` 本地临时路径。 |
| L3 | 仿真交接文档中的仓库外引用 | “现有 Arena/PTY 仿真侧参考”保留相邻目录索引，标注只读参考边界。[仿真交接文档](rl_simulation_interface_handoff.md) |
| L4 | 旧稿中“路径 B”与方案 B 文档 | “路径 B”及冲突草案 `ros2_libxr_extension_spec_20261206.md` 均已废弃删除。 |
| L5 | 工作项编号、文档适用范围、规范优先关系 | 路线图保留 `T1～T5` 标识，全部 2026-12-06 文档已同步唯一基线。[路线图](roadmap.md#L11) |

## 已撤回的评审项

M3：原文分别描述转向和空闲两种状态，输出约定可以同时成立。撤回此前的矛盾判断。[状态 2](gimbal_cue_and_track_estimator_design_20261206.md#L188) · [状态 4](gimbal_cue_and_track_estimator_design_20261206.md#L190)

M4：折叠反馈沿用 2026-11-18 提交 `12cea0a5` 的约定。B 缓存最近一次反馈，执行折叠或展开时检查状态，未达目标就发送相应命令，确认后停止。撤回评审中另行提出的启动补发问题。[《01 通信约定》](communication_design.md#L421)
