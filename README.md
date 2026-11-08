# 27BT-UC：2027哨兵决策工作区

决策树负责手写保底、动作过滤、导航目标与简单过洞流程；保底直接读取裁判、定位、血量弹量和机构反馈，不读取 RL 观测向量、不使用掩码，交战对象交给自瞄。RL提供高层选点/目标/开火许可/远程购买。裁判桥负责新版 LibXR SharedTopic 与20261029裁判协议。

当前接口、地图和规则以这些文件为准：

- [本轮审计与修复](docs/audit_20261031.md)
- [当前正式通信契约：电控、客户端与雷达](docs/comm_handoff_20261105.md)
- [保底隔离及 RL/半 RL 联合审计与未完成项](docs/rl_semi_comm_audit_20261105.md)
- [电控、自瞄、雷达、导航、训练交接](docs/team_handover_20261031.md)
- [RL观测v8：103维](docs/observation_v8.md)
- [当前行为树名称、黑板和编辑器端口](docs/behavior_tree_blackboard_20261101.md)
- [待联调项](docs/open_questions.md)

`src/sentry_decide` 是决策节点；`src/ros2_libxr` 是NUC串口桥；另两个包定义ROS消息。
历史118维模型和132维设计稿不适用当前实现。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rm2026_vision_interface rm2027_interfaces sentry_decide ros2_libxr
source install/setup.bash
colcon test --packages-select sentry_decide ros2_libxr
colcon test-result --verbose
```

开局人工指定己方 `own_team=red/blue`；决策节点与串口桥必须使用同一设置。裁判机器人 ID 不确认、覆盖或否决敌我身份。换边需重启节点。

运行决策需显式传配置和己方：

```bash
ros2 run sentry_decide sentry_decide_node --ros-args \
  -p config_file:=$PWD/src/sentry_decide/config/decision.yaml -p data_source:=real \
  -p own_team:=red
```

默认导航变换未标定，不能下发导航目标；必须由导航组完成 `nav_to_field` 标定后启用。车端caps.has_fold=false；接好实际折叠反馈并确认机构后才启用，仿真配置显式开启。按已确认的 BBT 行为，保底保留最近有效比赛/资源快照，普通任务不因裁判慢更新全部停车；采购仍独立检查新鲜度。裁判 ID 缺失、错误或过期不改变人工身份。

决策和雷达使用固定红方原点 `referee_field`。decision.yaml保留红方战术模板；蓝方开局由代码旋转几何。导航原点及轴随出生点换边，红方标定一次T，蓝方自动使用S∘T，目标用其逆变换。**禁止运行旧simside的sync_points.py直接覆盖已迁移点表。**

训练与推理使用同一份 `referee-to-own-v3` 预处理：蓝方裁判位置与位移仅在模型入口旋转一次，己方统一在同一侧，机器人官方 ID 转敌方角色，模型输入屏蔽队色。模型输出仍为已有离散点 ID；部署时还原官方攻击 ID。当前没有正式模型权重，训练仍暂停。

推理订阅 `/sentry/rl/input`（原子观测+掩码+版本）；无合法v8模型时不发布决策，由BT保底。外部训练/仿真升级另见交接文档。

`0x0311` 前哨四态与 `0x0301/0x0201` 雷达104字节快照已接入桥和决策侧。当前模型仍是103维，敌方新增资源、完整前哨四态、完整路线动作及半RL权限尚未升级；不能将通信接通视为模型已能使用全部字段。软件测试12项通过，外部接口与机构闭环仍待联调。

坐标与阵营最新约定见 [固定裁判坐标与出生点导航地图](docs/referee_nav_frames_20261101.md)。旧v6/v7数据、模型和统计不可直接复用。
