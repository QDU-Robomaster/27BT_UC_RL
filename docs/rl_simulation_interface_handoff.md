# RL 仿真接口隔离方案

> 2026-11-25：完整 HRL 的目标节拍更新为 Worker 10 Hz、Manager 常规每20步。本文5 Hz为旧接口接线描述，不再是新训练配置；新版时序/数据与 headless 训练等价性要求见[实现总方案](rl_training_implementation_spec.md)。生产隔离与受保护模块边界继续生效。

状态：已确认的架构方案，尚未实现。用于后续对话直接开展仿真接口适配。

## 已确认边界

- 决策程序与 Arena 仿真完全分离。决策仓库、二进制和执行器不依赖 Arena SDK、不读取 Match 内部状态，也不包含仿真适配代码。
- 仿真适配器及 B/C 仿真转接层作为独立进程维护在仿真侧工程（`27BT-UC-simside`），仅在仿真启动时运行。实车启动不运行这些进程。
- 仿真和实车使用同一套生产决策二进制、A/B/C 执行器、ROS 消息及 LibXR 桥。仿真启动使用隔离 ROS domain、仿真来源配置和 PTY；实车启动使用实车来源配置和真实 USB CDC 串口。两边都不把仿真适配代码装入决策进程。
- A 收到的裁判业务数据必须经过当前 LibXR `sentry_ref` 接口和生产 A。仿真端不得直接发布 `/referee/summary`、`/referee/state` 或 `/sentry/rl/input`。
- B/C 由独立仿真转接层对接各自已有的生产接口；不修改 B/C 执行器、接口、执行树或运行配置。
- 策略决策频率保持现状：RL 推理 5 Hz。仿真数据按仿真/下位机固定更新节拍持续送入，决策每次从生产输入缓存读取最新状态。仿真适配器不按观测内容相同、序号或时间戳过滤帧，也不增加目标点滞回逻辑。
- 本文不定义或修改奖励；奖励实现由用户正在推进的独立工作负责。

## 数据与命令路径

```text
仿真启动

Arena 裁判状态
  -> 独立虚拟下位机适配器
  -> 当前 LibXR SharedTopic 字节流 / PTY
  -> 生产 ros2_libxr_node
  -> /referee/summary (RefereeSummary)
  -> A RefereeExecutor
  -> /referee/state
  -> 原样运行的 sentry_decide
  -> /sentry/rl/input
  -> RL 策略 (5 Hz)

RL 策略 -> /sentry/rl/decision -> 原样运行的决策程序
  A 命令 -> /ref_tx -> 生产 LibXR 桥 -> PTY -> 虚拟下位机适配器 -> Arena
  B/C 输入与动作 -> 各自生产 ROS 接口 <-> 独立 B/C 仿真转接层 <-> Arena

实车启动
  真实下位机 <-> 同一 ros2_libxr_node / A/B/C / sentry_decide
  不启动 Arena、虚拟下位机适配器或 B/C 仿真转接层
```

策略只订阅生产决策程序生成的 `/sentry/rl/input`。Arena 状态不得作为策略特征、候选动作或动作掩码的旁路来源。训练专用信息不属于本接口方案。

## 当前协议与差异

当前 `ros2_libxr` 桥接收 `sentry_ref` SharedTopic；其业务载荷是紧凑小端 `RefereePackWire`，固定 310 字节。桥发布具名的 `rm2027_interfaces/msg/RefereeSummary` 到 `/referee/summary`。A 订阅该消息并发布 `/referee/state`。决策节点从 A/B/C 生产输入构造 `/sentry/rl/input`。

因此，虚拟下位机适配器必须从 Arena 状态填充当前完整 `RefereePackWire`，按当前 SharedTopic 帧格式封装 `sentry_ref` 并写入 PTY。字段顺序、类型、单位、红蓝映射和未知值须与当前头文件及消息定义一致；不可获得的值使用接口约定的未知表示，不从隐藏仿真状态补造 A 实际收不到的字段。

A 的命令方向也必须使用当前桥格式。`/ref_tx` 的 `SentryCommand` 被桥拆成 LibXR 话题 `sentry_buy_bullet_num`、`sentry_remote_buy_bullet_times`、`sentry_remote_buy_hp_times`、`sentry_state`；`/fold_cmd` 和 `/chassis_mode_cmd` 分别转成 `fold_cmd` 和 `chassis_mode`。仿真侧适配器解码这些输出，将命令应用到 Arena，并以 Arena 实际接受后的状态回填下一份 `sentry_ref`，使 A 的结果来自状态回读。

BBT 可复用 PTY 创建、启动生产桥、隔离 ROS domain 和管理进程生命周期的做法；不能复用它的旧线协议或旧 ROS 消息映射。BBT 模拟器发送 `ref_frame` 等旧 SharedTopic，当前桥接收 `sentry_ref` 310 字节业务包。

## 已发现的实现阻塞

- 当前 `27BT-UC-simside/tools/arena_serial.py` 仍发送旧式 `ref_frame`、`chassis_state`、`yawmotor_angle`，并按旧式 136 字节 `ref_tx` 接收 A 命令；不能与当前 `27BT-UC/src/ros2_libxr` 桥原样互通。
- `arena_serial.py` 默认从 `27BT-UC/src/ros2_libxr/scripts/fake_lower_machine.py` 导入 SharedTopic 编解码器，但该文件在当前 `27BT-UC` 中不存在。新适配器应使用当前协议实现；不能因路径指向 BBT 就误用旧 codec。
- 当前桥发布 `/referee/summary` 的类型为 `RefereeSummary`；simside 的接口记录器仍按 `Float64MultiArray` 订阅，需要在仿真侧改成当前类型，或改为记录 A 的 `/referee/state`。
- simside 当前通过 ROS 直接产生位姿、雷达和自瞄目标，并用模拟导航/自瞄端点连接 Arena。后续应把这些模拟生产端点收拢到独立 B/C 转接层，确保决策侧只看到现有生产接口。它们不应被塞进 `sentry_ref`。
- 当前生产 LibXR 桥是裁判/指定电控话题桥，不是 B/C 全量传感器总线。若未来要求位姿、雷达和自瞄数据也必须经过 LibXR，需要单独变更下位机及桥协议；这不属于本方案，也未获授权。
- 现有 Arena 联调脚本要求实时运行，因为生产节点使用 wall/steady clock。桥内训练的吞吐量因此受实时仿真速度限制；若要并行扩展，每个环境需隔离 ROS domain、PTY 和进程组。

本记录定义仿真接口/rollout 接线，不定义或声称已有训练算法及训练器已完成。实现时应先核对当前 simside runner 能启动的进程，再连接训练器提供的策略调用端。

## 实施顺序

1. **隔离启动器**：在 `27BT-UC-simside` 中独立启动 Arena、PTY、生产 `ros2_libxr_node`、生产决策栈和 RL actor；使用独立 ROS domain。完成条件：决策进程不链接、不导入仿真组件，实车启动清单不含仿真进程。
2. **A 虚拟下位机适配器**：实现当前 SharedTopic 帧编解码和 `RefereePackWire` 310 字节映射；解析桥返回的命令话题，并将实际执行结果写回仿真状态。完成条件：当前生产桥的 PTY 集成测试验证 A 数据进入 `/referee/summary`，A 命令往返后由状态回读确认结果。
3. **B/C 外部转接层**：在仿真工程中连接 B/C 已有 ROS 输入输出与 Arena，不改执行器或消息接口。完成条件：生产 B/C 节点保持原样启动，位姿、导航状态、自瞄目标和命令反馈均只经过对应生产 ROS 边界。
4. **RL rollout 接线**：RL actor 只订阅生产 `/sentry/rl/input` 并发布既有 `/sentry/rl/decision`，保持 5 Hz。完成条件：输入来自当前 A/B/C 生产路径；适配器和 Arena 均无 `/sentry/rl/input` 发布者。
5. **端到端隔离验收**：在独立 domain 跑红、蓝各一局；记录从 Arena 状态、PTY/桥、A 状态、RL 输入、RL 动作到 Arena 效果的时间线。完成条件：裁判字段能通过当前桥逐字段核对；A 命令只在 Arena 接受后得到成功回读；B/C 不需代码改动；实车启动时完全不启动任何仿真组件。

## 后续任务约束

实施只在独立仿真工程和启动/验收工具中增加仿真适配。未经用户明确授权，不修改 `src/ros2_libxr`、A/B/C 执行器、消息接口、执行树或生产运行配置。先修复 A 侧 PTY 协议往返，再接 RL rollout；不要让 Arena 直接注入决策输入。奖励实现和奖励验收遵循用户正在推进的独立方案。

实现前应重新核对当前 `RefereePackWire`、`RefereeSummary.msg`、桥双向话题类型及 simside 工作树；本记录固定的是隔离架构和边界，不代替对届时最新协议版本的核验。

## 源码入口

- 当前裁判线布局：[referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)
- 当前串口/ROS 双向映射：[bridge_node.cpp](../src/ros2_libxr/src/bridge_node.cpp)
- A 的 `/referee/summary` 与 `/referee/state` 边界：[referee_executor.cpp](../src/sentry_decide/src/referee_executor.cpp)
- 生产 RL 输入发布点：[main.cpp](../src/sentry_decide/src/main.cpp)
- 现有 Arena/PTY 仿真侧：[arena_serial.py](../../27BT-UC-simside/tools/arena_serial.py)、[arena_ros_bridge.py](../../27BT-UC-simside/tools/arena_ros_bridge.py)、[run_interface_sim.py](../../27BT-UC-simside/tools/run_interface_sim.py)
- BBT 的 PTY/进程启动参考：[serial_emulator.py](../../BBT/tools/arena/serial_emulator.py)
