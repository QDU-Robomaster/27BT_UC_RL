# 任务票合集（通信接口重构）

**更新：** 2026-11-13
**接口事实源：** `docs/communication_design.md`（v3.1）——所有票的内容以它为准，本文只管任务拆分与状态
**历史：** 原 ticket1（桥做裁判解析 + 0x0120 编码 + 5Hz 重发 + 新鲜度门禁）**整体作废**，由下列票替代

---

## EC-1 电控：串口话题接线与 pack 扩展（电控组）

**状态：** 待开工
**内容：** 见 `communication_design.md` §三（5 条清单：改两个话题清单、扩展 RobotGameRefereePack、实例化 SentryProtocol、新增 fold 话题、按 §4.2 入 pack）
**验收：**
- [ ] 上位机串口能收到 `sentry_ref`（扩展字段齐全）与 `fold_state`
- [ ] 下位机能收到 4 条哨兵指令话题并发出 0x0120（裁判服务器回读 0x020D 可验证）
- [ ] `referee_alive` 在拔裁判线/断链时变 false

## IF-1 rm2027_interfaces：消息重构

**状态：** 待开工（不依赖电控，可先行）
**内容：**
- [ ] 新建 `RefereeSummary.msg`：字段名/类型照抄 `RobotGameRefereePack` 扩展版（`communication_design.md` §4，位段展开为具名字段）
- [ ] `SentryCommand.msg` 缩为 4 字段：`buy_bullet_num` u16、`remote_buy_bullet_times` u8、`remote_buy_hp_times` u8、`state` u8
- [ ] 清点不再使用的旧 msg（typed 单项话题那批），标记废弃待删

## BR-1 桥重写为纯映射

**状态：** 待批准后开工
**依赖：** IF-1（消息先就位）；实车联调依赖 EC-1
**内容：**
- [ ] 删：ref_frame/chassis_state/ref_tx/chassis_data/chassis_mode/target_euler/ahrs_quaternion/yawmotor_angle 全部串口话题处理
- [ ] 删：裁判帧解析、0x0120 编码、计数器逻辑、姿态兜底、零速看门狗、小陀螺、joint_state、旧 Float64 summary、全部 typed 发布、/cmd_vel /cmd_spin /move_mode 订阅
- [ ] 建新映射（7 串口 ↔ 4 ROS2，见 `communication_design.md` §一/§二）：sentry_ref→/referee/summary、fold_state→/fold_state、/ref_tx 拆 4 条下发、/fold_cmd→fold_cmd
- [ ] bridge.yaml/README 同步清理
**验收：** 代码中无裁判协议 cmd_id 解析/编码；收到 /ref_tx 一条即各发一帧对应串口话题；无任何时间/重发/校验逻辑

## DEC-1 决策侧迁移（决策组）

**状态：** 待排期
**依赖：** IF-1 + BR-1
**内容：**
- [ ] ports_adapter 裁判输入改订阅 `/referee/summary`（替换旧 Float64 summary 与 typed 话题）
- [ ] 折叠状态改订阅 `/fold_state`
- [ ] 购买/姿态改发 4 字段 `/ref_tx`；计数取值合法性（单调、+1）由决策保证，确认逻辑改看 sentry_info 回读
- [ ] referee_alive=false 时的降级行为

## ACC-1 联调验收（整车）

**状态：** 等 EC-1 + BR-1 + DEC-1
**验收：**
- [ ] 决策能收到全量裁判数据并通过 4 字段指令完成一次真实兑换（0x020D 回读确认）
- [ ] 折叠开环往返（fold_cmd → fold_state 回报）
- [ ] 断裁判链路，referee_alive=false，决策降级不失控

---

## 依赖顺序

```
IF-1 ──► BR-1 ──┐
EC-1 ────────────┼──► DEC-1 ──► ACC-1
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
