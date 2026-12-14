# RL 仿真接口隔离方案

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

更新日期：2026-12-06。本文定义 `27BT_UC` 与独立仿真工程（`27BT-UC-simside`）之间的隔离架构、运行节拍、数据路径，以及 **RL I/O v2 与云台预瞄闭环对仿真器的同步建模要求**。训练与时序等价性要求见 [完整 HRL 首版实现与训练总方案](rl_training_implementation_spec.md)，总设计见 [敌方位置估计、RL 观测升级与云台粗指向预瞄设计方案](gimbal_cue_and_track_estimator_design_20261206.md)。

---

## 1. 已确认隔离边界

1. **决策与仿真物理彻底解耦**：决策仓库、二进制与 A/B/C 执行器不依赖 Arena SDK，不读取仿真内部隐藏真值，也不包含仿真专用分支。
2. **仿真适配与转接层外置**：虚拟下位机适配器与 B/C 仿真转接层作为独立进程维护在 `27BT-UC-simside`，仅在仿真启动时运行；实车启动清单不包含任何仿真组件。
3. **同一套生产栈运行**：仿真和实车运行同一套 `ros2_libxr_node`（PTY vs USB CDC）、A/B/C 执行器及 `sentry_decide`，两边使用独立 `ROS_DOMAIN_ID` 与来源配置。
4. **真实 10 Hz HRL 节拍**：HRL 运行节拍为 **Worker 10 Hz / Manager 20 步**（提前完成或失去终点立即重选并重计 20 步），推理端（`tools/hrl_observation_node.py` / `hrl_inference_node.py`）统一订阅 JSON 原子包 `/sentry/rl/observation_packet`。仿真数据按固定物理节拍推入，适配器不按值相同去重，也不对策略注入滞回或隐藏真值。

---

## 2. 数据与命令路径

```text
仿真启动（独立 ROS domain + PTY）：
Arena 状态
  -> 虚拟下位机适配器（填完整 310 B RefereePackWire，不可见/无效填 NaN）
  -> LibXR SharedTopic 字节流 / PTY -> 生产 ros2_libxr_node -> /referee/summary -> A -> /referee/state
  -> 原样运行的 sentry_decide（内置 RobotTrackEstimator + GimbalCueSolver + 安全门控）
  -> /sentry/rl/observation_packet -> HRL 策略（10 Hz）

HRL 策略 -> /sentry/rl/decision（18 int32 联合动作）-> 原样运行的 sentry_decide：
  A 意图 -> /ref_tx -> ros2_libxr_node -> PTY -> 虚拟下位机适配器 -> Arena（由状态回读确认）
  B 导航 -> /navigation_executor/navigate -> 生产 B <-> 独立 B 仿真转接层 <-> Arena
  C 战斗 + 预瞄流 -> /aim_executor/command + /aim_executor/cue（仅 target_yaw） <-> 独立 C/云台仿真转接层 <-> Arena
    └─ 反馈视觉跟踪目标 /sentry/aim_targets（TrackSet 最多 5 槽 + gimbal_yaw，atan2(-x, y)）
  底盘自转 -> /sentry/spin_omega (std_msgs/Float32, 20 Hz) -> 导航仿真转接层合成 (vx, vy, ω) -> Arena

实车启动：
  真实电控下位机 <-> 同一套 ros2_libxr_node / A / B / C / sentry_decide + 本地自瞄 rm_auto_aim
  不启动 Arena、虚拟下位机适配器及仿真转接层
```

策略仅消费生产决策程序发布的 `/sentry/rl/observation_packet`；Arena 内部状态不得作为策略特征、候选掩码或开火门控的旁路来源（仅用于离线训练奖励结算）。

---

## 3. 2026-12-06 预瞄闭环与 RL I/O v2 仿真同步要求（强制）

为避免在仿真里学到实车无法复现的行为（或学不会用点名敌方来触发转头），仿真侧工程必须严格对齐以下 4 项契约：

1. **虚拟下位机 `NaN`、热量与未知哨兵对齐**：
   - `sentry_ref` 保持 310 字节 `RefereePackWire` 布局（见 [referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)）；
   - 当某敌方机器人无雷达定位、或队友坐标无效、或超过 `1.0 s` 未收到新有效定位时，适配器将对应 `float` 填为 **IEEE 754 `NaN`**（禁止填 `(0, 0)` 或无限重发旧缓存；操作手 `map_target_x/y` 仍保持 `(0, 0)` 表无目标）；
   - 比赛有效期间填入真实 17mm 热量与 `self_shooter_barrel_heat_limit > 0`（首包未生效前填 `0`）；未收到敌方属性时填 `65535`（HP/弹量）/ `255`（状态/姿态）；
   - 同步上报真实物理行为（红蓝对称与坐标变换均遵循生产链路）。
2. **与实车共用同一份 `RobotTrackEstimator`**：
   - 训练与仿真端直接调用与实车决策完全一致的 2D CV-KF 实现（`FRESH / COASTING(0~1.5s) / MEMORY(1.5~15s) / LOST`），按 [RL I/O Contract v2](rl_io_contract.md) 与 [观测结构规范](observation_structure_review.md) 对齐全部输入特征（含 `navigation_phase` 与 `fold_state`），实现零 sim-to-real 轨迹估计差异。
3. **仿真自瞄与云台预瞄动力学闭环（核心要求）**：
   - **RL 不直接输出云台角**，仅输出离散目标 `target_type (0/1/2) / target_id / fire / free_fire`；
   - 仿真自瞄/云台替身必须接入决策发出的 `/aim_executor/command` 与高频水平预瞄流 `/aim_executor/cue`（仅含 `target_yaw`，俯仰角由云台自主控制），完整建模实车行为：
     - **选定视野外雷达目标（或 `target_type=2` 前哨）→ 云台按受限角速度/延迟水平转向 `aim_cue.target_yaw` 方向 → 到位保持 1.0 s 并执行 ±15° 扫视 → 当目标落入仿真相机 FOV 几何视锥且未被地形遮挡时，在 `/sentry/aim_targets` 输出跟踪锁定（含 `gimbal_yaw` 与统一方位角 `atan2(-x, y)`）并受 `fire` 门控开火**；
   - 严禁出现「未进视野就能瞬移开火」或「云台不响应 `aim_cue` 导致视野外目标永远无法进入视野」，否则 RL 策略在训练中无法学会主动点名雷达敌方来驱动转头索敌。
4. **硬安全撤火、过洞与交战自转对齐**：
   - 非比赛阶段、自身阵亡、过洞（`navigation_phase == 2`）及云台折叠期间，仿真侧与生产侧执行完全一致的三级开火安全优先级与 `/sentry/spin_omega` 自转逻辑（电控仅在 `ROTOR` 下响应 $\omega$）；人工接管与断联场景在仿真隔离测试中独立覆盖。

---

## 4. 源码入口参考

- 裁判 310 字节载荷布局：[referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)
- 串口/ROS 双向映射：[bridge_node.cpp](../src/ros2_libxr/src/bridge_node.cpp)
- A 的 `/referee/summary` 与 `/referee/state` 边界：[referee_executor.cpp](../src/sentry_decide/src/referee_executor.cpp)
- 决策运行与观测打包入口：[main.cpp](../src/sentry_decide/src/main.cpp)
- 现有 Arena/PTY 仿真侧参考：[arena_serial.py](../../27BT-UC-simside/tools/arena_serial.py)、[arena_ros_bridge.py](../../27BT-UC-simside/tools/arena_ros_bridge.py)、[run_interface_sim.py](../../27BT-UC-simside/tools/run_interface_sim.py)
- BBT 进程启动参考：[serial_emulator.py](../../BBT/tools/arena/serial_emulator.py)
