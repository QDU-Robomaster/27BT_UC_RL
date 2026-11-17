# 01 通信约定

更新日期：2026-11-18。本文是当前通信的唯一说明，电控与上位机须同步使用本版载荷。执行器现状见[执行器与完成状态](../README.md)，后续顺序见[实施规划](roadmap.md)。

电控提供已解析的具名业务数值；桥只做LibXR与ROS 2格式转换。上位机不接收、不解析裁判系统原始帧，不从裁判帧位宽推导购买限制。LibXR自己的封包、校验和串口传输属于桥的传输职责。电控与裁判系统之间如何解析、发送，由电控实现。

本文的字段、大小及偏移是本项目LibXR业务载荷约定。实车电控是否已按本版发送、实际扣费和机构反馈是否正确，仍需联合验收。修改桥或线接口前须先给用户看具体改法并确认。

## 修改边界

用户于2026-11-16明确要求：非用户明确要求，不得更改转接桥与A、B执行器。长期约束见根目录 [AGENTS.md](../AGENTS.md)，包括相关接口和运行配置；本文的通信说明不构成修改授权。

## 话题名与方向

下列是 **LibXR话题名**，名称区分大小写，前面不带`/`。使用当前`libxr_def_domain`域、USB CDC串口；上位机默认`/dev/ttyACM0`，波特率参数115200。电控发送侧使用SharedTopicClient，接收侧使用SharedTopic，按自身模块实例化方式接入。

| LibXR话题名 | 方向 | 载荷类型 | payload字节数 | ROS2接口及含义 |
|---|---|---|---:|---|
| `sentry_ref` | 电控→上位机 | `RefereePackWire` | 335 | `/referee/summary`，完整业务状态快照 |
| `fold_state` | 电控→上位机 | `uint8_t` | 1 | `/fold_state`，0未知/1折叠中/2已折叠/3展开中/4已展开 |
| `sentry_buy_bullet_num` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.buy_bullet_num`，非远程累计兑换弹量目标 |
| `sentry_remote_buy_bullet_times` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.remote_buy_bullet_times`，远程买弹累计次数目标 |
| `sentry_remote_buy_hp_times` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.remote_buy_hp_times`，远程买血累计次数目标 |
| `sentry_state` | 上位机→电控 | `uint8_t` | 1 | `/ref_tx.state`，目标姿态1..6 |
| `chassis_mode` | 双向 | `uint8_t mode` | 1 | 上位机请求模式，电控回传当前模式。0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW |
| `fold_cmd` | 上位机→电控 | `uint8_t` | 1 | `/fold_cmd`，0保持/1折叠/2展开 |

## 购买和成功反馈

- 三项购买目标都是本局累计绝对值；相同目标会持续重复发送，相同目标不得再次兑换扣费，不能按收件条数购买。
- `exchanged_bullet_num`只计非远程成功兑换弹量；两项远程成功次数分别由`exchanged_bullet_times`、`exchanged_blood_times`返回，全部包括操作手直接购买。
- 成功反馈表示确认兑换成功、扣费完成；请求已收到或已转发均不算成功。约6秒后实际血量或可用弹量到账是另一个事件，不等待实际到账才推进次数。
- 上位机目标：远程买弹=`exchanged_bullet_times+1`；远程买血=`exchanged_blood_times+1`；增益点买N发=`exchanged_bullet_num+N`。远程次数是uint16累计值，不按15次回绕。
- 确认兑换成功后及时通过`sentry_ref`上报。A从首次ROS发布命令起使用1.1秒结果窗口；这不规定电控与裁判系统之间的发包节奏，也不要求提前宣告成功。
- 例：买弹成功次数300、买血成功次数513，下一次目标分别为301、514。购买字段与姿态不能互相覆盖。
- 本局开始累计值从0起；电控或上位机进程重启不能当作新局自行清零，累计值保持和恢复方式由电控实现。
- uint16容量0..65535。上位机不截断目标，加法超出类型容量时请求失败，不发送回绕值。

`current_state`回读基础姿态1进攻/2防御/3移动，电控保证其为1..3，开局默认3移动；0不是本接口的未知值或保持指令。`posture_strengthened`单独返回0/1；下发`sentry_state`为1进攻、2防御、3移动、4强化进攻、5强化防御、6强化移动。A按有效基础姿态加上强化偏移3编码；现有实现对回读0未另设处理，不能据人为输入0的测试认定正常电控会下发零姿态。持续相同姿态目标按维持目标处理。复活由电控自动处理，上位机无复活指令。

## `sentry_ref`完整载荷

多字节整数小端，float为4字节IEEE754，紧凑排列无填充，布尔标志用1字节uint8的0/1。下表偏移从 **LibXR payload起点** 计，与裁判协议无关。全部字段保留现有业务含义，不按本次去掉组合字而新增策略。

完整可复制C结构体见本文末尾，与桥的[referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp)字段顺序和类型一致，没有ROS依赖。ROS header由桥接收时生成，不在335字节payload内。

| payload偏移 | 字段 | C类型 | 字节数 | 含义 |
|---:|---|---|---:|---|
| 0 | `robot_id` | `uint8_t` | 1 | 本机器人 ID（7=红方哨兵，107=蓝方哨兵） |
| 1 | `robot_level` | `uint8_t` | 1 | 机器人等级 |
| 2 | `remain_hp` | `uint16_t` | 2 | 当前血量 |
| 4 | `max_hp` | `uint16_t` | 2 | 血量上限 |
| 6 | `shooter_cooling_value` | `uint16_t` | 2 | 射击热量每秒冷却值（决策暂不使用） |
| 8 | `shooter_heat_limit` | `uint16_t` | 2 | 射击热量上限（决策暂不使用） |
| 10 | `chassis_power_limit` | `uint16_t` | 2 | 底盘功率上限 W（决策暂不使用） |
| 12 | `power_gimbal_output` | `uint8_t` | 1 | 云台输出使能（决策暂不使用）；0/1标志 |
| 13 | `power_chassis_output` | `uint8_t` | 1 | 底盘输出使能（决策暂不使用）；0/1标志 |
| 14 | `power_launcher_output` | `uint8_t` | 1 | 发射机构输出使能（决策暂不使用）；0/1标志 |
| 15 | `game_type` | `uint8_t` | 1 | 比赛类型 |
| 16 | `game_progress` | `uint8_t` | 1 | 比赛阶段，4=对局中 |
| 17 | `stage_remain_time` | `uint16_t` | 2 | 当前阶段剩余时间 s |
| 19 | `sync_time_stamp` | `uint64_t` | 8 | 服务器 UNIX 时间戳 us |
| 27 | `exchanged_bullet_num` | `uint16_t` | 2 | 本局非远程累计成功兑换弹量，含操作手 |
| 29 | `exchanged_bullet_times` | `uint16_t` | 2 | 本局累计远程买弹成功次数，含操作手，确认扣费后更新 |
| 31 | `exchanged_blood_times` | `uint16_t` | 2 | 本局累计远程买血成功次数，含操作手，确认扣费后更新 |
| 33 | `could_risen_free` | `uint8_t` | 1 | 当前可确认免费复活 （下位机自己判断死了然后直接发给裁判系统让哨兵复活，决策不用管）；0/1标志 |
| 34 | `could_risen_exchanged` | `uint8_t` | 1 | 当前可兑换立即复活  （下位机自己判断死了然后直接发给裁判系统让哨兵复活，决策不用管）；0/1标志 |
| 35 | `risen_cost` | `uint16_t` | 2 | 兑换立即复活所需金币   （下位机自己判断死了然后直接发给裁判系统让哨兵复活，决策不用管） |
| 37 | `current_state` | `uint8_t` | 1 | 当前姿态：1 进攻/2 防御/3 移动 |
| 38 | `own_mech_state` | `uint8_t` | 1 | 己方能量机关可进入正在激活；0/1标志 |
| 39 | `own_base` | `uint8_t` | 1 | 0/1标志 |
| 40 | `own_highland_center` | `uint8_t` | 1 | 0/1标志 |
| 41 | `enemy_highland_center` | `uint8_t` | 1 | 0/1标志 |
| 42 | `own_trapezium` | `uint8_t` | 1 | 0/1标志 |
| 43 | `enemy_trapezium` | `uint8_t` | 1 | 0/1标志 |
| 44 | `own_slope_before_r1b1` | `uint8_t` | 1 | 0/1标志 |
| 45 | `own_slope_after_r1b1` | `uint8_t` | 1 | 0/1标志 |
| 46 | `enemy_slope_before_r4b4` | `uint8_t` | 1 | 0/1标志 |
| 47 | `enemy_slope_after_r4b4` | `uint8_t` | 1 | 0/1标志 |
| 48 | `own_terrain_crossing_up_r2b2` | `uint8_t` | 1 | 0/1标志 |
| 49 | `own_terrain_crossing_down_r2b2` | `uint8_t` | 1 | 0/1标志 |
| 50 | `enemy_terrain_corrssing_up_r2b2` | `uint8_t` | 1 | 0/1标志 |
| 51 | `enemy_terrain_corrssing_down_r2b2` | `uint8_t` | 1 | 0/1标志 |
| 52 | `own_terrain_crossing_up_r3b3` | `uint8_t` | 1 | 0/1标志 |
| 53 | `own_terrain_crossing_down_r3b3` | `uint8_t` | 1 | 0/1标志 |
| 54 | `enemy_terrain_corrssing_up_r3b5` | `uint8_t` | 1 | 0/1标志 |
| 55 | `enemy_terrain_corrssing_down_r3b3` | `uint8_t` | 1 | 0/1标志 |
| 56 | `own_fortress` | `uint8_t` | 1 | 0/1标志 |
| 57 | `own_outpost` | `uint8_t` | 1 | 0/1标志 |
| 58 | `own_blood_supply_unoverlapping` | `uint8_t` | 1 | 0/1标志 |
| 59 | `own_blood_supply_overlapping` | `uint8_t` | 1 | 0/1标志 |
| 60 | `own_assemble` | `uint8_t` | 1 | 0/1标志 |
| 61 | `enemy_assemble` | `uint8_t` | 1 | 0/1标志 |
| 62 | `center_resource_rmul` | `uint8_t` | 1 | 0/1标志 |
| 63 | `enemy_fortress` | `uint8_t` | 1 | 0/1标志 |
| 64 | `enemy_outpost` | `uint8_t` | 1 | 0/1标志 |
| 65 | `own_tunnel_cross_down` | `uint8_t` | 1 | 0/1标志 |
| 66 | `own_tunnel_cross_up` | `uint8_t` | 1 | 0/1标志 |
| 67 | `own_tunnel_zrapezium_down` | `uint8_t` | 1 | 0/1标志 |
| 68 | `own_tunnel_zrapezium_up` | `uint8_t` | 1 | 0/1标志 |
| 69 | `enemy_tunnel_cross_down` | `uint8_t` | 1 | 0/1标志 |
| 70 | `enemy_tunnel_cross_up` | `uint8_t` | 1 | 0/1标志 |
| 71 | `enemy_tunnel_zrapezium_down` | `uint8_t` | 1 | 0/1标志 |
| 72 | `enemy_tunnel_zrapezium_up` | `uint8_t` | 1 | 0/1标志 |
| 73 | `bullet_17_remain` | `uint16_t` | 2 | 17mm 剩余允许发弹量 |
| 75 | `our_outpose` | `uint16_t` | 2 | 固件基础段遗留，上位机以 outpost_r_hp/outpost_b_hp（红蓝）为准 |
| 77 | `red_base` | `uint16_t` | 2 | 己方基地血量 |
| 79 | `heavy_x` | `float` | 4 | 己方重装位置 |
| 83 | `heavy_y` | `float` | 4 |  |
| 87 | `standard_3_x` | `float` | 4 |  |
| 91 | `standard_3_y` | `float` | 4 |  |
| 95 | `standard_4_x` | `float` | 4 |  |
| 99 | `standard_4_y` | `float` | 4 |  |
| 103 | `sentry_pos_res_1` | `float` | 4 | 保留float，填0 |
| 107 | `sentry_pos_res_2` | `float` | 4 | 保留float，填0 |
| 111 | `sentry_pos_res_3` | `float` | 4 | 保留float，填0 |
| 115 | `sentry_pos_res_4` | `float` | 4 | 保留float，填0 |
| 119 | `x` | `float` | 4 | 本机器人位置 x，m |
| 123 | `y` | `float` | 4 | 本机器人位置 y，m |
| 127 | `angle` | `float` | 4 | 测速模块朝向，度，正北 0 |
| 131 | `referee_alive` | `uint8_t` | 1 | 电控提供的裁判链路状态，0/1，桥不重新推断；0/1标志 |
| 132 | `ally_1_hp` | `uint16_t` | 2 | 己方 1 号重装 |
| 134 | `ally_3_hp` | `uint16_t` | 2 | 己方 3 号步兵 |
| 136 | `ally_4_hp` | `uint16_t` | 2 | 己方 4 号步兵 |
| 138 | `enemy_base` | `uint16_t` | 2 | 对方基地 |
| 140 | `outpost_r_hp` | `uint16_t` | 2 | R 前哨血量（R/B 视角） |
| 142 | `outpost_b_hp` | `uint16_t` | 2 | B 前哨血量 |
| 144 | `damage_difference` | `int16_t` | 2 | 己方总伤害 − 对方总伤害 |
| 146 | `ally_control_degree` | `uint16_t` | 2 | 己方累计控制度 |
| 148 | `enemy_control_degree` | `uint16_t` | 2 | 对方累计控制度 |
| 150 | `remaining_gold_coin` | `uint16_t` | 2 | 剩余金币 |
| 152 | `supply_zone_active` | `uint8_t` | 1 | 补给区激活 |
| 153 | `small_energy_state` | `uint8_t` | 1 | 小能量机关 0 未激活/1 已激活/2 正在激活 |
| 154 | `big_energy_state` | `uint8_t` | 1 | 大能量机关 |
| 155 | `fortress_r_state` | `uint8_t` | 1 | 0 未激活/1 己方/2 对方/3 双方/4 己方未控制 |
| 156 | `fortress_b_state` | `uint8_t` | 1 |  |
| 157 | `base_gain_r_state` | `uint8_t` | 1 |  |
| 158 | `base_gain_b_state` | `uint8_t` | 1 |  |
| 159 | `own_highland_gain` | `uint8_t` | 1 | 己方制高点；0/1标志 |
| 160 | `central_highland_r_state` | `uint8_t` | 1 | 0 未激活/1 己方/2 对方/3 未控制 |
| 161 | `central_highland_b_state` | `uint8_t` | 1 |  |
| 162 | `outpost_gain_r_state` | `uint8_t` | 1 |  |
| 163 | `outpost_gain_b_state` | `uint8_t` | 1 |  |
| 164 | `outpost_r_control` | `uint8_t` | 1 | 前哨阵地控制 0 己方完全/1 己方临时/2 未控制 |
| 165 | `outpost_b_control` | `uint8_t` | 1 |  |
| 166 | `base_r_control` | `uint8_t` | 1 | 基地阵地控制三档 |
| 167 | `base_b_control` | `uint8_t` | 1 |  |
| 168 | `enemy_dart_hit_time_s` | `uint16_t` | 2 | 敌飞镖最后击中时间 s |
| 170 | `enemy_dart_hit_target` | `uint8_t` | 1 | 敌飞镖最后击中目标 |
| 171 | `rmul_r_highland_activate` | `uint8_t` | 1 | RMUL 高地/中央控制区 |
| 172 | `rmul_r_highland_control` | `uint8_t` | 1 |  |
| 173 | `rmul_b_highland_activate` | `uint8_t` | 1 |  |
| 174 | `rmul_b_highland_control` | `uint8_t` | 1 |  |
| 175 | `rmul_center_activate` | `uint8_t` | 1 |  |
| 176 | `rmul_center_control` | `uint8_t` | 1 |  |
| 177 | `out_of_combat` | `uint8_t` | 1 | 脱战（唯一权威）；0/1标志 |
| 178 | `team_allowance_left` | `uint16_t` | 2 | 队伍 17mm 可兑换数 |
| 180 | `posture_strengthened` | `uint8_t` | 1 | 当前是否强化姿态；0/1标志 |
| 181 | `attack_pose_remain_s` | `uint8_t` | 1 | 进攻姿态弱化前剩余 s |
| 182 | `defence_pose_remain_s` | `uint8_t` | 1 | 防御姿态弱化前剩余 s |
| 183 | `move_pose_remain_s` | `uint8_t` | 1 | 移动姿态弱化前剩余 s |
| 184 | `strengthened_attack_remain_s` | `uint8_t` | 1 | 强化进攻剩余 s |
| 185 | `strengthened_defence_remain_s` | `uint8_t` | 1 | 强化防御剩余 s |
| 186 | `strengthened_move_remain_s` | `uint8_t` | 1 | 强化移动剩余 s |
| 187 | `radar_sequence` | `uint32_t` | 4 | 快照序号 |
| 191 | `radar` | `RadarRobotWire[4]` | 100 | 四台敌车：重装、3号步兵、4号步兵、哨兵；每项布局见下表 |
| 291 | `enemy_coins_remaining` | `uint16_t` | 2 | 敌方剩余金币 |
| 293 | `enemy_coins_cumulative` | `uint16_t` | 2 | 敌方累计金币 |
| 295 | `enemy_sentry_posture_known` | `uint8_t` | 1 | 0/1标志 |
| 296 | `enemy_sentry_posture` | `uint8_t` | 1 | 敌哨兵姿态 1..6 |
| 297 | `armor_known` | `uint8_t` | 1 | 0/1标志 |
| 298 | `armor_x_mm` | `uint16_t` | 2 | 装甲模块局部坐标 mm |
| 300 | `armor_y_mm` | `uint16_t` | 2 |  |
| 302 | `armor_radius_mm` | `uint16_t` | 2 | 0=无强化信息 |
| 304 | `map_target_x` | `float` | 4 | 操作手指点坐标 m（发点）；0 = 无指令 |
| 308 | `map_target_y` | `float` | 4 |  |
| 312 | `cc_version` | `uint8_t` | 1 | 应为 1 |
| 313 | `cc_message_type` | `uint8_t` | 1 |  |
| 314 | `cc_sequence` | `uint16_t` | 2 | 去重序号 |
| 316 | `r_outpost_status` | `uint8_t` | 1 | R 前哨四态，官方 1..4 |
| 317 | `b_outpost_status` | `uint8_t` | 1 | B 前哨四态 |
| 318 | `r_mechanism_time` | `int32_t` | 4 | R基地激活计时，秒；本次保留当前字段语义 |
| 322 | `b_mechanism_time` | `int32_t` | 4 | B基地激活计时，秒；本次保留当前字段语义 |
| 326 | `cc_valid_mask` | `uint8_t` | 1 | 字段有效位 |
| 327 | `cc_age_ms` | `uint16_t` | 2 | 自定义终端数据年龄，毫秒 |
| 329 | `cc_event_id` | `int16_t` | 2 | 自定义终端事件ID，0表示无事件 |
| 331 | `cc_event_param` | `int32_t` | 4 | 对应事件参数 |

### `RadarRobotWire`（每台25字节，共4台）

顺序为敌重装、敌3步兵、敌4步兵、敌哨兵。桥把结构体数组转为ROS各字段数组，未知值和known标志原样保留。

| 项内偏移 | 字段 | C类型 | 字节数 | 含义 |
|---:|---|---|---:|---|
| 0 | `robot_id` | `uint16_t` | 2 | 机器人编号 |
| 2 | `position_known` | `uint8_t` | 1 | 位置是否已知，0/1 |
| 3 | `visible` | `uint8_t` | 1 | 是否可见，0/1 |
| 4 | `x` | `float` | 4 | 场地坐标x，米 |
| 8 | `y` | `float` | 4 | 场地坐标y，米 |
| 12 | `hp_known` | `uint8_t` | 1 | 血量是否已知，0/1 |
| 13 | `hp` | `uint16_t` | 2 | 血量，未知65535 |
| 15 | `buff_known` | `uint8_t` | 1 | 增益是否已知，0/1 |
| 16 | `healing_buff` | `uint8_t` | 1 | 每秒回血百分比 |
| 17 | `cooling_buff` | `uint16_t` | 2 | 额外冷却值 |
| 19 | `defence_buff` | `uint8_t` | 1 | 防御百分比 |
| 20 | `neg_defence` | `uint8_t` | 1 | 负防御百分比 |
| 21 | `attack_buff` | `uint16_t` | 2 | 攻击百分比 |
| 23 | `major_known` | `uint8_t` | 1 | 主要状态是否已知，0/1 |
| 24 | `major_status` | `uint8_t` | 1 | 0存活/1阵亡/2无敌/3无敌且弱化 |

## ROS 2与A的接口

以下消息均属于`rm2027_interfaces/msg`，折叠接口除外。A内部队列只通过话题接收请求，不与决策树共享内存请求表。

| ROS话题 | 类型 | 发布方→订阅方 | 内容 |
|---|---|---|---|
| `/referee/summary` | `RefereeSummary` | 桥→A/B | 完整业务状态，含操作手坐标 |
| `/referee/state` | `RefereeState` | A→决策/客户端 | summary除去`map_target_x/y`的其余业务字段 |
| `/referee/intent` | `RefereeIntent` | 应用客户端→A | 每条一个业务动作 |
| `/referee/result` | `RefereeResult` | A→应用客户端 | 按request_id关联终态 |
| `/ref_tx` | `SentryCommand` | A→桥 | 完整四字段累计目标及姿态 |
| `/chassis_mode_cmd` | `std_msgs/UInt8` | B→桥 | 请求底盘模式，0/1/2/3对应RELAX/INDEPENDENT/ROTOR/FOLLOW |
| `/chassis_mode` | `std_msgs/UInt8` | 桥→B | 当前模式回读 |
| `/fold_cmd` | `std_msgs/UInt8` | B→桥 | 0保持/1折叠/2展开 |
| `/fold_state` | `std_msgs/UInt8` | 桥→B（决策只读） | 0未知/1折叠中/2已折叠/3展开中/4已展开 |

`RefereeIntent`字段：

| 字段 | ROS类型 | 含义 |
|---|---|---|
| `request_id` | `uint64` | 调用方分配的唯一请求号，重建子树不复用，不下传桥 |
| `operation` | `uint8` | 1 REMOTE_AMMO / 2 LOCAL_AMMO / 3 REMOTE_HP / 4 POSTURE |
| `ammo_amount` | `uint16` | 仅LOCAL_AMMO：本次购买增量，正数且为10的整数倍 |
| `posture` | `uint8` | 仅POSTURE：1进攻/2防御/3移动 |
| `strengthened` | `bool` | 仅POSTURE：是否强化 |

远程买弹和增益点买弹共用ammo槽，仍由`operation`区分；排到队首后分别修改`remote_buy_bullet_times`或`buy_bullet_num`。其他无活动请求的命令字段保持最新回读值。

`RefereeResult`字段：`uint64 request_id`、`uint8 operation`、`uint8 status`、`uint16 target_value`、`uint16 observed_value`、`bool target_strengthened`、`bool observed_strengthened`。status只有1 SUCCEEDED、2 FAILED。两个强化字段仅姿态有效；target/observed按operation解释为非远程累计弹量、远程累计次数或基础姿态。FAILED不能证明窗口外不会再兑换成功，SUCCEEDED不能证明购买由本请求独立造成。

FAILED的目标字段按失败阶段解释：参数非法或累计目标不可表达、尚未生成有效目标时，`target_value=0`是结果默认值，不表示向电控发送零目标；已生成并发送目标后超时，则保留原固定目标值。当前结果没有单独的失败原因或目标有效标志，接收方不能仅凭target_value判断拒绝原因。uint16容量极值测试用于检查类型溢出，不代表比赛实际会购买到该次数，不作为实战购买次数限制。

超时后A停止维持该请求的固定目标；没有后继请求时命令字段恢复最新回读，有后继时按最新回读生成并发送后继目标。例：已买血5次，请求6次，超时且无后继后发送值恢复为5。这不确认电控已取消旧请求，迟到兑换仍可能发生；A保留原FAILED结果，不以迟到回读改成成功，也不自动重试。

桥收到`SentryCommand`后，将`uint16 buy_bullet_num`、`uint16 remote_buy_bullet_times`、`uint16 remote_buy_hp_times`、`uint8 state`分别转发成上表四个LibXR话题；不额外组装裁判帧、不计算费用、不增加购买次数、不重建累计数，也不把串口写成功当作兑换成功。

取得首份summary后，A每33.3ms发布完整`/ref_tx`，队列空也发布。活动字段使用冻结目标，空闲字段取最新回读。四个LibXR命令话题没有跨话题事务编号。A的计时、去重与请求生命周期见[执行器说明](../README.md#a裁判业务执行器)。

当前业务观测从A出口供决策使用；操作手坐标、人工占用及交还由B独占处理，RosPorts不再承担操作手任务。B的NavigationTarget action和C的四话题接口均已实现；决策侧调用、结果读取与重建行为见[决策调用A/B/C](decision_executor_contract.md)。

裁判链路失效沿用现有字段，不增加通道：只有下位机明确给出`referee_alive=false`且保留的`game_progress=4`时，决策`Standby`向C提交`(target_type=0,target_id=0,fire=true,free_fire=true)`，立即把目标选择和开火权交给自瞄。其他阶段、尚未收到裁判数据或被实车仿真数据源守卫拦截时，`Standby`仍提交全禁火值。桥、A、B、C均不重新解释该组合。

## B导航执行器ROS接口

| 方向 | 接口 | 类型 | 含义 |
|---|---|---|---|
| 决策→B | `/navigation_executor/navigate` | `rm2027_interfaces/action/NavigationTarget` | Goal含`int32 target_point_id`和`int32[] route_point_ids`；有序途经点可为空 |
| B→决策 | 同一action的feedback | `uint8 phase` | 0空闲/1普通导航/2过洞/3人工占用 |
| B→决策 | 同一action的result | 空Result | 已接受任务仅成功或取消，无FAILED；调用身份使用ROS action goal身份 |
| B→决策 | `/navigation_executor/phase` | `std_msgs/msg/UInt8` | 持续发布阶段，取消后仍可读取真实洞内阶段 |

非法最终点或途经点在接受阶段拒绝，不进入任务执行。当前决策叶只传最终点及空途经数组；不要据action已支持数组就认定完整RL路线已接入。负点ID不是B的停车指令，决策的无目标值由端口转为取消自己的goal。B自行处理Nav2、模式、机构、人工优先与洞中交接，详见[B设计](../src/sentry_decide/NAVIGATION_EXECUTOR_PLAN.md)。

## 坐标与身份

人工指定己方红/蓝是唯一身份配置，`robot_id`不覆盖人工设置。电控、雷达及决策坐标为固定红方原点`referee_field`，场地28×15m，位置单位米。操作手坐标同属该坐标系，当前接口两项为0表示无指令。

导航`map`原点和坐标轴随本队出生点部署。红方一次标定`T(p)=R(θ)p+(dx,dy)`，`S(x,y)=(28-x,15-y)`：

| 变换 | 己方红 | 己方蓝 |
|---|---|---|
| NAV→固定场地 | T(p) | S(T(p)) |
| 固定场地→NAV | T⁻¹(p) | T⁻¹(S(p)) |

`decision.yaml`按红方模板保存点/洞，蓝方运行时绕(14,7.5)旋转180°，稳定点ID及己方区域语义保持。雷达输入已是固定场地坐标，不额外旋转。实际`nav_to_field`须实车标定；示例或仿真结果不代表实车标定完成。

## LibXR传输格式

当前桥使用LibXR v1：16字节头+payload+1字节尾CRC8。头依次为前缀1字节、长度LE24、话题CRC32 LE32、时间戳微秒LE48、版本1字节、头CRC8；版本1，前缀0x5A。头CRC8覆盖前15字节，尾CRC8覆盖头和payload。CRC8反射多项式0x8C、初值0xFF；话题CRC32反射多项式0xEDB88320、初值0xFFFFFFFF、无最终取反。

电控使用同版本LibXR原生封包。完整`sentry_ref`包352字节，其中payload335字节；这些是LibXR传输信息，不能用于判断兑换成功。

## 电控联合验收清单

- [ ] 填充完整335字节快照，4台敌车、34项RFID独立标志；4个保留float填0；生产方提供known标志及referee_alive。
- [ ] 电控发送`sentry_ref`、`fold_state`、`chassis_mode`，接收表中6条命令话题，字节序、类型、顺序两端一致。
- [ ] 远程次数300/513正确上报，目标301/514按两字节接收；重复目标不重复扣费，操作手购买也计入累计。
- [ ] 确认扣费后及时更新累计反馈；实际血量/弹量稍后到账不阻塞成功计数。
- [ ] 同帧购买与姿态不互相覆盖，基础姿态及强化标志真实回读；折叠反馈表示真实机构状态。
- [ ] 进程重启不擅自清零本局累计，跨局由电控正确切换；不发送溢出回绕目标。

桥的伪终端测试已覆盖具名载荷、远程大次数、RFID、姿态和折叠映射；以上实机清单尚未据此勾选。电控工程不在本仓库内。

## 可复制的电控C结构体

以下代码对应上表，编译时须使用IEEE754 32位float和小端平台。它只定义LibXR业务载荷。

```c
// 电控LibXR业务载荷；字段说明见本文。
// 多字节小端；float为IEEE754 binary32；布尔标志uint8_t=0/1。
#pragma once
#include <stdint.h>

#pragma pack(push, 1)
typedef struct {
  uint16_t robot_id;
  uint8_t position_known;
  uint8_t visible;
  float x;
  float y;
  uint8_t hp_known;
  uint16_t hp;
  uint8_t buff_known;
  uint8_t healing_buff;
  uint16_t cooling_buff;
  uint8_t defence_buff;
  uint8_t neg_defence;
  uint16_t attack_buff;
  uint8_t major_known;
  uint8_t major_status;
} RadarRobotWire;

typedef struct {
  uint8_t robot_id;
  uint8_t robot_level;
  uint16_t remain_hp;
  uint16_t max_hp;
  uint16_t shooter_cooling_value;
  uint16_t shooter_heat_limit;
  uint16_t chassis_power_limit;
  uint8_t power_gimbal_output;
  uint8_t power_chassis_output;
  uint8_t power_launcher_output;
  uint8_t game_type;
  uint8_t game_progress;
  uint16_t stage_remain_time;
  uint64_t sync_time_stamp;
  uint16_t exchanged_bullet_num;
  uint16_t exchanged_bullet_times;
  uint16_t exchanged_blood_times;
  uint8_t could_risen_free;
  uint8_t could_risen_exchanged;
  uint16_t risen_cost;
  uint8_t current_state;
  uint8_t own_mech_state;
  uint8_t own_base;
  uint8_t own_highland_center;
  uint8_t enemy_highland_center;
  uint8_t own_trapezium;
  uint8_t enemy_trapezium;
  uint8_t own_slope_before_r1b1;
  uint8_t own_slope_after_r1b1;
  uint8_t enemy_slope_before_r4b4;
  uint8_t enemy_slope_after_r4b4;
  uint8_t own_terrain_crossing_up_r2b2;
  uint8_t own_terrain_crossing_down_r2b2;
  uint8_t enemy_terrain_corrssing_up_r2b2;
  uint8_t enemy_terrain_corrssing_down_r2b2;
  uint8_t own_terrain_crossing_up_r3b3;
  uint8_t own_terrain_crossing_down_r3b3;
  uint8_t enemy_terrain_corrssing_up_r3b5;
  uint8_t enemy_terrain_corrssing_down_r3b3;
  uint8_t own_fortress;
  uint8_t own_outpost;
  uint8_t own_blood_supply_unoverlapping;
  uint8_t own_blood_supply_overlapping;
  uint8_t own_assemble;
  uint8_t enemy_assemble;
  uint8_t center_resource_rmul;
  uint8_t enemy_fortress;
  uint8_t enemy_outpost;
  uint8_t own_tunnel_cross_down;
  uint8_t own_tunnel_cross_up;
  uint8_t own_tunnel_zrapezium_down;
  uint8_t own_tunnel_zrapezium_up;
  uint8_t enemy_tunnel_cross_down;
  uint8_t enemy_tunnel_cross_up;
  uint8_t enemy_tunnel_zrapezium_down;
  uint8_t enemy_tunnel_zrapezium_up;
  uint16_t bullet_17_remain;
  uint16_t our_outpose;
  uint16_t red_base;
  float heavy_x;
  float heavy_y;
  float standard_3_x;
  float standard_3_y;
  float standard_4_x;
  float standard_4_y;
  float sentry_pos_res_1;
  float sentry_pos_res_2;
  float sentry_pos_res_3;
  float sentry_pos_res_4;
  float x;
  float y;
  float angle;
  uint8_t referee_alive;
  uint16_t ally_1_hp;
  uint16_t ally_3_hp;
  uint16_t ally_4_hp;
  uint16_t enemy_base;
  uint16_t outpost_r_hp;
  uint16_t outpost_b_hp;
  int16_t damage_difference;
  uint16_t ally_control_degree;
  uint16_t enemy_control_degree;
  uint16_t remaining_gold_coin;
  uint8_t supply_zone_active;
  uint8_t small_energy_state;
  uint8_t big_energy_state;
  uint8_t fortress_r_state;
  uint8_t fortress_b_state;
  uint8_t base_gain_r_state;
  uint8_t base_gain_b_state;
  uint8_t own_highland_gain;
  uint8_t central_highland_r_state;
  uint8_t central_highland_b_state;
  uint8_t outpost_gain_r_state;
  uint8_t outpost_gain_b_state;
  uint8_t outpost_r_control;
  uint8_t outpost_b_control;
  uint8_t base_r_control;
  uint8_t base_b_control;
  uint16_t enemy_dart_hit_time_s;
  uint8_t enemy_dart_hit_target;
  uint8_t rmul_r_highland_activate;
  uint8_t rmul_r_highland_control;
  uint8_t rmul_b_highland_activate;
  uint8_t rmul_b_highland_control;
  uint8_t rmul_center_activate;
  uint8_t rmul_center_control;
  uint8_t out_of_combat;
  uint16_t team_allowance_left;
  uint8_t posture_strengthened;
  uint8_t attack_pose_remain_s;
  uint8_t defence_pose_remain_s;
  uint8_t move_pose_remain_s;
  uint8_t strengthened_attack_remain_s;
  uint8_t strengthened_defence_remain_s;
  uint8_t strengthened_move_remain_s;
  uint32_t radar_sequence;
  RadarRobotWire radar[4];
  uint16_t enemy_coins_remaining;
  uint16_t enemy_coins_cumulative;
  uint8_t enemy_sentry_posture_known;
  uint8_t enemy_sentry_posture;
  uint8_t armor_known;
  uint16_t armor_x_mm;
  uint16_t armor_y_mm;
  uint16_t armor_radius_mm;
  float map_target_x;
  float map_target_y;
  uint8_t cc_version;
  uint8_t cc_message_type;
  uint16_t cc_sequence;
  uint8_t r_outpost_status;
  uint8_t b_outpost_status;
  int32_t r_mechanism_time;
  int32_t b_mechanism_time;
  uint8_t cc_valid_mask;
  uint16_t cc_age_ms;
  int16_t cc_event_id;
  int32_t cc_event_param;
} RefereePackWire;

#pragma pack(pop)

#if defined(__cplusplus)
static_assert(sizeof(RadarRobotWire) == 25, "radar payload must be 25 bytes");
static_assert(sizeof(RefereePackWire) == 335, "sentry_ref payload must be 335 bytes");
#else
_Static_assert(sizeof(RadarRobotWire) == 25, "radar payload must be 25 bytes");
_Static_assert(sizeof(RefereePackWire) == 335, "sentry_ref payload must be 335 bytes");
#endif
```

## B导航执行器ROS接口

B为独立常驻节点；执行树和完整设计见 [B计划](../src/sentry_decide/NAVIGATION_EXECUTOR_PLAN.md)。本节不改变上述A或LibXR线协议。

| 方向 | 名称 | 类型 | 语义 |
|---|---|---|---|
| 决策→B | /navigation_executor/navigate | rm2027_interfaces/action/NavigationTarget | Goal: int32 target_point_id，int32[] route_point_ids；Result为空；Feedback: uint8 phase |
| B→决策 | /navigation_executor/phase | std_msgs/UInt8 | 0空闲、1普通导航、2过洞（含折叠/展开确认）、3人工占用；无活动决策请求时仍发布 |
| 定位→B | /odom | nav_msgs/Odometry | header.frame_id=map，按标定换至referee_field后判区；导航不返回region |
| 桥→B | /referee/summary | rm2027_interfaces/RefereeSummary | map_target_x/y、referee_alive、out_of_combat、game_progress |
| 桥→B | /fold_state | std_msgs/UInt8 | 0未知/1折叠中/2已折叠/3展开中/4已展开 |
| B→桥 | /fold_cmd | std_msgs/UInt8 | 1折叠/2展开；每个tick持续发送，反馈目标状态后停止 |
| B→Nav2 | /navigate_to_pose | nav2_msgs/action/NavigateToPose | 对正点、决策目标/途经点ID、人工坐标 |
| B→Nav2 | /navigate_through_poses | nav2_msgs/action/NavigateThroughPoses | 一次提交[洞中心,对侧对正点]；中心不停 |

B只以SUCCEEDED和CANCELED结束。非法最终点或途经点ID在接受阶段REJECT；不进执行，不产生FAILED。决策等待节点仅在最终目标成功时返回SUCCESS，其余等待均RUNNING；取消由发起方处理，没有失败分支。Result为空的原因是只有成功和取消，不需要状态字段。

人工任务持续期间新决策请求保留最新，不能提前成功；洞中新目标等对侧对正点到达并展开及ROTOR确认后才执行。人工到点后连续脱战满10秒交还（中断清零），交还后把最新决策点交导航判到达。折叠或展开始终未确认，phase持续为2，保持当前阶段并持续发送对应命令，直到反馈确认。

B不使用/current_region、/goal_pose、/nav_status、/nav_cancel或/cmd_vel；不发布Twist或任何速度。替换和取消只针对B自己持有的Nav2 goal handle，旧回调按generation隔离。几何真源位于src/sentry_decide/config/geometry/。

## 底盘模式闭环

桥新增 ROS 话题 `/chassis_mode_cmd` 和 `/chassis_mode`，消息载荷均为 `std_msgs/msg/UInt8`。`/chassis_mode_cmd` 由导航执行器 B 发布，`2` 请求 ROTOR，`3` 请求 FOLLOW。桥将该字节原样发送到 LibXR 话题 `chassis_mode`。

电控通过同名 LibXR 话题 `chassis_mode` 回传当前实际模式。桥收到 `0..3` 后发布 `/chassis_mode`，B 只根据该反馈推进过洞状态。模式命令在确认前持续发送。

过洞顺序为入口对正点导航成功、FOLLOW 确认、折叠确认、`NavigateThroughPoses` 到洞中心和对侧对正点、展开确认、ROTOR 确认、完成本洞。

B 的 ROS 命令 `/chassis_mode_cmd` 与反馈 `/chassis_mode` 均为 `std_msgs/msg/UInt8`，字段为 `data`，对应线上的 `uint8_t mode`。B 缓存最近一次模式和折叠反馈，不要求连续发帧，不附加反馈超时。模式、折叠、展开等待节点每个 tick（50 ms）先检查状态，未达目标则发送，确认后停止发送。折叠中仍发折叠，展开中仍发展开。

## C自瞄执行器ROS接口

C为独立普通ROS节点 `aim_executor`；主程序持有节点，主树调用 `AimExecutorSubTree`，Decision只提交意图。此接口不经过电控桥。

| 方向 | 话题 | 消息 |
|---|---|---|
| 决策→C | `/aim_executor/intent` | `rm2027_interfaces/msg/AimCommand` |
| C→自瞄 | `/aim_executor/command` | `rm2027_interfaces/msg/AimCommand` |
| 自瞄→C | `/aim_executor/receipt` | `rm2027_interfaces/msg/AimReceipt` |
| C→决策 | `/aim_executor/result` | `rm2027_interfaces/msg/AimReceipt` |

```text
# AimCommand.msg
uint64 request_id
int32 target_type
int32 target_id
bool fire
bool free_fire

# AimReceipt.msg
uint64 request_id
```

全部使用 `rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile()`。决策内容变化生成新request_id；C持续以20 ms周期发送当前命令，收到相同request_id回执后停止，由主树C子树上报一次result。新命令替换旧命令，不匹配回执忽略；重复当前ID不重置已完成状态。回执仅表示“收到”，不表示命中或开火完成，不定义失败、超时及置信度判断。

普通待机由决策提交`(0,0,false,false)`。只有A转发到下位机明确给出的`referee_alive=false`且`game_progress=4`时，决策`Standby`才提交`(0,0,true,true)`，立即把目标选择和开火权交给自瞄；未收到裁判数据、实车仿真数据源守卫触发或其他比赛阶段仍提交全禁火值。C只转发决策生成的命令，不自行判断裁判存活、比赛阶段、导航到点或机构状态；本轮A/B/C的ROS接口不变。

C的result由独立子树发布，决策长期AimClient接收并按当前编号缓存，可通过`RosPorts::aim_client()->result()`读取；当前没有根黑板aim_results键，也未据此判断战斗任务完成。未收到匹配receipt时持续重传；收到后定时器立即停发，主树下一次推进时上报一次result。旧`topics.*.aim_cmd`字段仍参加非空校验，但不改变C固定话题。
