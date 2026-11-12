# 任务票合集（通信接口重构）

**更新：** 2026-11-13
**接口事实源：** `docs/communication_design.md`（v3.1）——所有票的内容以它为准，本文只管任务拆分与状态
**历史：** 原 ticket1（桥做裁判解析 + 0x0120 编码 + 5Hz 重发 + 新鲜度门禁）**整体作废**，由下列票替代

---

## IF-1 rm2027_interfaces：消息重构

**状态：** ✅ 已完成（2026-11-13）
**内容：**
- [x] 新建 `RefereeSummary.msg`：字段名/类型照抄 `RobotGameRefereePack` 扩展版（`communication_design.md` §4，位段展开为具名字段，固件拼写原样保留）
- [x] `SentryCommand.msg` 缩为 4 字段：`buy_bullet_num` u16、`remote_buy_bullet_times` u8、`remote_buy_hp_times` u8、`state` u8（桥/决策/测试的字段引用已同步改名，行为不变）
- [x] 清点并**执行删除**旧 msg（2026-11-13 随 BR-1/DEC-1 完成）：
  已删 23 个：`GameStatus` `GameResult` `RobotHP` `FieldEvent` `RefereeWarning` `RobotStatus` `PowerHeat` `RobotPosition` `RobotBuff` `RobotDamage` `ProjectileAllowance` `RfidStatus` `GroundRobotPosition` `SentryInfo` `MapCommand` `CustomControl` `OutpostStatus` `RadarRobot` `RadarTelemetry` `RefereeFrame` `RefereeTx` `ChassisState` `RobotInteraction`
  （现存仅：`RefereeSummary`、`SentryCommand`、`DecisionInput`〔RL 决策域〕）

## BR-1 桥重写为纯映射

**状态：** ✅ 已完成（2026-11-13）
**依赖：** IF-1
**完成内容：**
- [x] 删：ref_frame/chassis_state/ref_tx/chassis_data/chassis_mode/target_euler/ahrs_quaternion/yawmotor_angle 全部串口话题处理、裁判帧解析（referee_2027.hpp/.cpp 删除）、0x0120 编码、计数器逻辑、姿态兜底、零速看门狗、小陀螺、joint_state、旧 Float64 summary、全部 typed 发布、/cmd_vel /cmd_spin /move_mode 订阅
- [x] 建新映射：`bridge_node.cpp` 重写（~380 行），sentry_ref→/referee/summary（313B 线格式见 `referee_pack.hpp`）、fold_state→/fold_state、/ref_tx 拆 4 条串口话题、/fold_cmd→fold_cmd
- [x] bridge.yaml/launch/README/CMake 同步清理；fake_lower_machine.py 与旧 radar 测试删除
- [x] 集成测试重写并 PASS（线格式两侧 313B 一致、全字段断言、上行拆分、fold 非法值拦截）

## DEC-1 决策侧迁移（决策组）

**状态：** ✅ 接口切换已完成（2026-11-13）；决策逻辑行为由回归测试覆盖
**依赖：** IF-1 + BR-1
**完成内容：**
- [x] ports_adapter 裁判唯一入口改为 `/referee/summary`（RefereeSummary），8 条 typed 订阅 + 旧 Float64 摘要全部移除；内部镜像结构保留旧字段名，决策逻辑零改动
- [x] 折叠：发 `/fold_cmd`（UInt8）、收 `/fold_state`（UInt8）
- [x] 购买确认改看 summary 的 exchanged_* 回读；referee_alive=false → 裁判快照失效降级
- [x] `ports_regression_test` 按新语义重写并 PASS（雷达序号推进、cc_valid_mask 激活、sim 粘性守卫等）
- [ ] 剩余：实车联调后按需微调（归 ACC-1）

## MAP-1 操作手指点消费 ✅ 已完成（2026-11-13）

- [x] Ports 新增 `operator_command()`（适配层自 summary 提取 map_target_x/y，值变化记 since_s）
- [x] 保底规划器：指点坐标以 `Decision.op_goal` 直发导航（不查点表/隧道，最高人工权限）；超时 `operator_cmd_timeout_s`（默认 60s，<0 常驻）回落常规选点
- [x] NavAction 支持任意坐标目标（含失败重试退避）；Guard 放行 op_goal 的开火条件
- [x] 不做的部分：点敌方机器人头像（target_type/target_id 指定交战对象）不接，接口三字段已删
- [x] 测试：适配层提取/变化检测/同值重发不重置、规划器覆盖/超时回落/Guard/NavAction 直发，全 PASS

## ACC-1 联调验收（整车）

**状态：** 等 BR-1 + DEC-1（外部前提：电控侧按 `communication_design.md` §三完成接线，不属本合集跟踪）
**验收：**
- [ ] 决策能收到全量裁判数据并通过 4 字段指令完成一次真实兑换（0x020D 回读确认）
- [ ] 折叠开环往返（fold_cmd → fold_state 回报）
- [ ] 断裁判链路，referee_alive=false，决策降级不失控

---

## 依赖顺序

```
IF-1 ✅ ──► BR-1 ✅ ──► DEC-1 ✅(接口切换) ──► ACC-1（等电控侧接线后联调）
```

## 未设计范围（显式记录）

- **与导航的通信：未设计。** 现状为决策在 ROS 内直连导航话题（nav_goal、nav_status、odom 等，见 sentry_decide 配置），不经桥，无契约
- **与自瞄的通信：未设计。** 现状为决策直发 aim 指令话题，不经桥，无契约

两者不属于本合集任何一票（EC/IF/BR/DEC/ACC 均不涉及），待另行立项。

## 作废记录

| 原票项 | 处置 |
|---|---|
| ticket1：桥解析全部白名单命令并发布 typed 话题 | 作废，改为 EC-1（下位机解析进 pack）+ BR-1（纯映射） |
| ticket1：0x0120 编码、5Hz/3 秒重发、单调钳位、姿态兜底 | 作废，编码归电控（SentryProtocol 现成），重发与合法性归决策 |
| ticket1：/referee/custom_control、map_command 等 typed 话题 | 作废，并入 sentry_ref→/referee/summary |
| EC-1 电控接线票 | 移出本合集（2026-11-13）：电控侧工作不在上位机票单跟踪，改造内容仍记录于 `communication_design.md` §三 |
