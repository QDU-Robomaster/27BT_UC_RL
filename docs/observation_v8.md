# RL观测 v8：103维，裁判场地坐标系

> 当前实现：`sentry-obs-v8-103`。固定红方原点裁判坐标。v7的own_field语义已停用；旧版本包、模型、统计均须重新验证，不能直接复用。

## 设计依据

策略负责选点、目标、开火许可和远程购买。折叠/过洞由BT执行，底盘/云台/热量保护由对应控制器执行；策略无需学习固定虚拟yaw或猜测电控反馈。

| 分组 | 下标 | 说明 |
|---|---|---|
| 元信息 | 0–1 | seq/stamp，只对账，网络输入置0 |
| 比赛和自身 | 2–14 | 比赛时间、阶段、HP、弹量、金币、存活、定位有效、裁判系位置、区域、导航状态 |
| 数据质量 | 15–18 | 裁判年龄、雷达状态/年龄、自瞄年龄 |
| 局势与裁判能力 | 19–40 | 双方基地/控制度、伤害差、姿态/脱战、堡垒弹量、兑换回执、场地状态、关键RFID |
| 行动反馈 | 41–45 | 距家/敌人距离、上个点驻留年龄、5秒窗口换点数、交战判断 |
| 两个前哨 | 46–51 | 每个known/hp/control，控制码相对己方0完全/1临时/2未控制 |
| 三个地面队友 | 52–63 | 1/3/4号，每个position_known/hp/dx/dy；来源0x0003+0x020B |
| 四个地面敌人 | 64–79 | 1/3/4/7号，每个known/visible/dx/dy；来源雷达 |
| 自瞄 | 80–100 | count+5×tracking/id/distance/bearing |
| 阵营、购买状态 | 101–102 | 1红/2蓝，purchase_pending含回执/效果等待期 |

## 准确字段顺序

唯一机器可读定义为 `src/sentry_decide/config/observation_schema.json`；C++唯一打包实现为 `observation_wire.cpp`。

| 下标 | 名称 |
|---:|---|
| 0 | `seq` |
| 1 | `stamp_ms` |
| 2 | `t_match_s` |
| 3 | `phase_remain_s` |
| 4 | `phase` |
| 5 | `hp` |
| 6 | `hp_max` |
| 7 | `shots` |
| 8 | `coins` |
| 9 | `alive` |
| 10 | `pose_known` |
| 11 | `pos_x` |
| 12 | `pos_y` |
| 13 | `region` |
| 14 | `nav_state` |
| 15 | `ref_age_ms` |
| 16 | `radar_state` |
| 17 | `radar_age_ms` |
| 18 | `aim_age_ms` |
| 19 | `own_base_hp` |
| 20 | `enemy_base_hp` |
| 21 | `ally_control_degree` |
| 22 | `enemy_control_degree` |
| 23 | `damage_difference` |
| 24 | `posture` |
| 25 | `posture_strengthened` |
| 26 | `posture_remain_s` |
| 27 | `out_of_combat` |
| 28 | `fortress_allowance` |
| 29 | `team_allowance_exchangeable` |
| 30 | `remote_ammo_times` |
| 31 | `remote_hp_times` |
| 32 | `supply_zone_active` |
| 33 | `small_energy_state` |
| 34 | `big_energy_state` |
| 35 | `highland_gain` |
| 36 | `supply_rfid` |
| 37 | `own_outpost_rfid` |
| 38 | `enemy_outpost_rfid` |
| 39 | `base_rfid` |
| 40 | `fortress_rfid` |
| 41 | `dist_home` |
| 42 | `dist_nearest_enemy` |
| 43 | `action_age_s` |
| 44 | `switch_count_5s` |
| 45 | `in_combat` |
| 46 | `own_outpost_known` |
| 47 | `own_outpost_hp` |
| 48 | `own_outpost_control` |
| 49 | `enemy_outpost_known` |
| 50 | `enemy_outpost_hp` |
| 51 | `enemy_outpost_control` |
| 52 | `mate_1_position_known` |
| 53 | `mate_1_hp` |
| 54 | `mate_1_dx_map` |
| 55 | `mate_1_dy_map` |
| 56 | `mate_3_position_known` |
| 57 | `mate_3_hp` |
| 58 | `mate_3_dx_map` |
| 59 | `mate_3_dy_map` |
| 60 | `mate_4_position_known` |
| 61 | `mate_4_hp` |
| 62 | `mate_4_dx_map` |
| 63 | `mate_4_dy_map` |
| 64 | `enemy_1_known` |
| 65 | `enemy_1_visible` |
| 66 | `enemy_1_dx_map` |
| 67 | `enemy_1_dy_map` |
| 68 | `enemy_3_known` |
| 69 | `enemy_3_visible` |
| 70 | `enemy_3_dx_map` |
| 71 | `enemy_3_dy_map` |
| 72 | `enemy_4_known` |
| 73 | `enemy_4_visible` |
| 74 | `enemy_4_dx_map` |
| 75 | `enemy_4_dy_map` |
| 76 | `enemy_7_known` |
| 77 | `enemy_7_visible` |
| 78 | `enemy_7_dx_map` |
| 79 | `enemy_7_dy_map` |
| 80 | `aim_count` |
| 81 | `aim_0_tracking` |
| 82 | `aim_0_robot_id` |
| 83 | `aim_0_distance_m` |
| 84 | `aim_0_bearing_camera` |
| 85 | `aim_1_tracking` |
| 86 | `aim_1_robot_id` |
| 87 | `aim_1_distance_m` |
| 88 | `aim_1_bearing_camera` |
| 89 | `aim_2_tracking` |
| 90 | `aim_2_robot_id` |
| 91 | `aim_2_distance_m` |
| 92 | `aim_2_bearing_camera` |
| 93 | `aim_3_tracking` |
| 94 | `aim_3_robot_id` |
| 95 | `aim_3_distance_m` |
| 96 | `aim_3_bearing_camera` |
| 97 | `aim_4_tracking` |
| 98 | `aim_4_robot_id` |
| 99 | `aim_4_distance_m` |
| 100 | `aim_4_bearing_camera` |
| 101 | `faction` |
| 102 | `purchase_pending` |

## 数据语义

- 坐标统一referee_field。队友和敌人dx/dy仅做 `目标场地坐标−自身场地坐标`，轴向仍是裁判系；不乘虚拟yaw，不是底盘坐标。
- 缺失连续量=-1，unknown目标由known=0区分，因此合法dx=-1不会与未知混淆。队友血量和位置独立有效，位置未知不抹去已收到的血量。
- 无雷达时state=lost，age=-1；年龄上限60000ms，避免无限增长污染归一化。默认300ms隐藏目标，1000ms链路lost；雷达有效接收时source_age与本地经过时间相加。
- 自瞄bearing仍采用公开B系atan2(y,x)，是相机参考角，不是场地角。由自瞄组按接口发布，策略不做未经标定的旋转。
- in_combat优先来自0x020D脱战位取反；缺失时仅提供掉血/近敌的保底推断，out_of_combat=-1明确标记权威值缺失。买弹/回血必须有新鲜的权威脱战=true。
- 0x0003提供的是双方基地/前哨和己方机器人HP，不能推出敌方机器人的HP/存活。
- control_degree保持协议原始整数，单位协议未明确，不当百分比。
- fold状态不进入RL，但有折叠机构时只有明确展开才允许开火；穿洞顺序仍由BT维护。
- 没有加入无当前动作头的付费复活/能量激活决策量；op保留字段全0，绝不假称已经执行。

## 输入和动作契约

## 保底输入与 RL 观测的隔离

生产行为树的 `FallbackDecision` 只接收 `RuleSense`：它由 `Ports` 在当前 tick 直接读取裁判快照、定位、区域、导航状态和折叠反馈。它不读取 `Observation` 的 103 维序列化内容、动作掩码、雷达目标列表或 RL 输出；`Observation` 仍用于 RL 发布、掩码、仲裁和 Guard。保底输出只携带当前帧序号作为对账元数据。

前哨控制码仍按协议解释为本队对地图侧阵地的三档控制（0 完全、1 临时、2 未控制）。它与 `0x0003` 的前哨 HP 分开，不能推导实体 owner，也不能形成“曾经击毁一次”的永久阶段锁存。己方临时控制时保底导航到防守类点位，攻击对象交给自瞄；只有对侧 HP>0 且本队控制码为 2 时才把对侧前哨作为争夺候选。

使用 `/sentry/rl/input`，类型 `rm2027_interfaces/DecisionInput`，携带schema_hash、sequence、observation和mask。同帧一次发布；旧observation/mask话题保留作为诊断副本。

动作仍为 `[point,tunnel,type,id,fire,free,0,0,0,0,obs_seq,buy_ammo,buy_hp]`。type只允许0/1/2，布尔严格0或1。旧模型不兼容。

输出模型需要固定点/洞/目标ID词表，不能把删掉一个masked目标后剩余列表的序号当网络类别。目标头包含NONE、机器人词表、FREE、己方侧前哨、对方侧前哨。实例导出接口和六头形状见 `tools/rl_inference_node.py`。

网络前对0/1维置0，其他维按训练统计归一化。unknown标志和mask必须参与训练；不允许用仿真真值补齐实车无源数据。

训练与部署共用一份预处理并核验schema/来源指纹；训练native必须与当前共享源码匹配。没有合法模型时推理节点不发布，BT继续保底。正式训练仍暂停。

## 模型输入与线上观测的区别

线上仍为本文件定义的裁判系103维。用户确认模型只学习敌我关系：训练和部署共用`tools/policy_contract.py`的`referee-to-own-v3`预处理，换边时旋转已知位置/位移，自瞄ID与目标掩码归一到敌方兵种号，seq/stamp/faction置零。缺失值依据known标志保留。详见[当前RL契约](rl_runtime_contract.md)。不能把原始103维直接喂给按该预处理训练的模型。


## 导航坐标边界

雷达和裁判0x020B直接提供固定裁判位置。导航map跟随出生点和朝向；一次红方标定T保存在decision.yaml。红方odom使用T，蓝方使用S∘T，其中S(x,y)=(28-x,15-y)。发送导航目标反向使用T⁻¹或T⁻¹∘S。决策观测始终在固定裁判系，不随NAV原点移动。细节见[坐标约定](referee_nav_frames_20261101.md)。
