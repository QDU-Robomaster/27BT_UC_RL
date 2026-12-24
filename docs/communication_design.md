# 01 通信约定

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

更新日期：2026-12-06。裁判业务字段以 [RefereeSummary.msg](../src/rm2027_interfaces/msg/RefereeSummary.msg) 为准，本文说明其线布局与其他通信约定，电控与上位机须同步使用本版载荷。执行器现状见[执行器与完成状态](../README.md)，后续顺序见[实施规划](roadmap.md)，2026-12-06 位置估计与云台预瞄总方案见 [敌方位置估计与云台粗指向预瞄设计方案](gimbal_cue_and_track_estimator_design_20261206.md)，电控专项对接清单见 [电控接口与配合清单](ec_interface_requirements_20261206.md)。

电控提供已解析的具名业务数值；桥只做LibXR与ROS 2格式转换。上位机不接收、不解析裁判系统原始帧，不从裁判帧位宽推导购买限制。LibXR自己的封包、校验和串口传输属于桥的传输职责。电控与裁判系统之间如何解析、发送，由电控实现。

本文的字段、大小及偏移是本项目LibXR业务载荷约定。实车电控是否已按本版发送、实际扣费和机构反馈是否正确，仍需联合验收。修改桥或线接口前须先给用户看具体改法并确认。

## 修改边界

用户于2026-11-16明确要求：非用户明确要求，不得更改转接桥与A、B执行器。长期约束见根目录 [AGENTS.md](../AGENTS.md)，包括相关接口和运行配置；本文的通信说明不构成修改授权。

## 话题名与方向

下列是 **LibXR话题名**（现行共 **8 个串口话题名**，其中 `chassis_mode` 双向，对应 6 上行 + 3 下行），名称区分大小写，前面不带`/`。使用当前`libxr_def_domain`域、USB CDC串口；上位机默认`/dev/ttyACM0`，波特率参数115200。电控发送侧使用SharedTopicClient，接收侧使用SharedTopic，按自身模块实例化方式接入。另外，电控直连本地自瞄进程发送的 `robot_game_ref`（`RefereeTypes::RobotGameRefereePack`）与本文 `ros2_libxr` 的 310 字节 `sentry_ref` 通道相互独立、互不干扰。

| LibXR话题名 | 方向 | 载荷类型 | payload字节数 | ROS2接口及含义 |
|---|---|---|---:|---|
| `sentry_ref` | 电控→上位机 | `RefereePackWire` | 310 | `/referee/summary`，完整业务状态快照 |
| `fold_state` | 电控→上位机 | `uint8_t` | 1 | `/fold_state`，0未知/1折叠中/2已折叠/3展开中/4已展开 |
| `sentry_buy_bullet_num` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.buy_bullet_num`，非远程累计兑换弹量目标 |
| `sentry_remote_buy_bullet_times` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.remote_buy_bullet_times`，远程买弹累计次数目标 |
| `sentry_remote_buy_hp_times` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.remote_buy_hp_times`，远程买血累计次数目标 |
| `sentry_state` | 上位机→电控 | `uint8_t` | 1 | `/ref_tx.state`，目标姿态1..6 |
| `chassis_mode` | 双向 | `uint8_t mode` | 1 | `/chassis_mode_cmd`（请求模式）与 `/chassis_mode`（回读当前模式），0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW |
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

多字节整数小端，float为4字节IEEE754，紧凑排列无填充，bool在线上为1字节uint8的0/1。
字段顺序与最新版 `RefereeSummary.msg` 的数据字段声明顺序完全一致，共116个字段、310字节。
数组按字段连续存放，数组元素依次为敌方1号重装、3号步兵、4号步兵、7号哨兵。
桥逐字段转发，不生成时间戳、不推导未知标志、不计算缺失数据；`ally_7_hp` 也是独立接收的字段。
未知值按消息注释由电控提供，桥原样转发。`EVENT_*` 是编号常量，不占载荷；事件占偏移 299..301（3 字节），末尾 8 字节（偏移 302..309）为 17mm 枪管热量遥测。
例如 `latest_event_id=7, latest_event_param_1=2, latest_event_param_2=0` 表示R侧基地改为蓝方临时控制。

长度与当前布局不符的载荷会被丢弃，不提供旧字段兼容映射；电控与桥须同步使用本版载荷。
完整可复制C结构体见本文末尾，与桥的 [referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp) 一致。
下表偏移从 **LibXR payload起点** 计；完整含义、取值和单位以消息注释为准。

| payload偏移 | 字段 | C类型 | 字节数 | 含义 |
|---:|---|---|---:|---|
| 0 | `referee_alive` | `uint8_t` | 1 | 裁判链路可用性：己方哨兵 |
| 1 | `game_progress` | `uint8_t` | 1 | 比赛阶段：整场比赛 |
| 2 | `stage_remain_time` | `uint16_t` | 2 | 当前比赛阶段剩余时间，单位 s |
| 4 | `robot_level` | `uint8_t` | 1 | 机器人等级：己方哨兵 |
| 5 | `remain_hp` | `uint16_t` | 2 | 当前血量：己方哨兵 |
| 7 | `max_hp` | `uint16_t` | 2 | 最大血量：己方哨兵 |
| 9 | `exchanged_bullet_num` | `uint16_t` | 2 | 非远程方式兑换得到的 17mm 允许发弹量：己方哨兵 |
| 11 | `exchanged_bullet_times` | `uint16_t` | 2 | 远程兑换允许发弹量成功次数：己方哨兵 |
| 13 | `exchanged_blood_times` | `uint16_t` | 2 | 远程兑换血量成功次数：己方哨兵 |
| 15 | `current_state` | `uint8_t` | 1 | 基础姿态：己方哨兵 |
| 16 | `own_mech_state` | `uint8_t` | 1 | 己方能量机关当前是否具备进入“正在激活”状态的条件 |
| 17 | `out_of_combat` | `uint8_t` | 1 | 己方哨兵当前是否处于脱战状态 |
| 18 | `team_allowance_left` | `uint16_t` | 2 | 己方队伍剩余可兑换的 17mm 允许发弹量（65535 表示未知） |
| 20 | `posture_strengthened` | `uint8_t` | 1 | 己方哨兵当前是否处于强化姿态 |
| 21 | `attack_pose_remain_s` | `uint8_t` | 1 | 己方哨兵进入进攻姿态后，弱化前剩余时间，单位 s |
| 22 | `defence_pose_remain_s` | `uint8_t` | 1 | 己方哨兵进入防御姿态后，弱化前剩余时间，单位 s |
| 23 | `move_pose_remain_s` | `uint8_t` | 1 | 己方哨兵进入移动姿态后，弱化前剩余时间，单位 s |
| 24 | `strengthened_attack_remain_s` | `uint8_t` | 1 | 己方哨兵当前强化进攻姿态剩余时间，单位 s |
| 25 | `strengthened_defence_remain_s` | `uint8_t` | 1 | 己方哨兵当前强化防御姿态剩余时间，单位 s |
| 26 | `strengthened_move_remain_s` | `uint8_t` | 1 | 己方哨兵当前强化移动姿态剩余时间，单位 s |
| 27 | `bullet_17_remain` | `uint16_t` | 2 | 17mm 剩余允许发弹量：己方哨兵 |
| 29 | `ally_base_hp` | `uint16_t` | 2 | 当前血量：己方基地 |
| 31 | `ally_1_hp` | `uint16_t` | 2 | 当前血量：己方 1 号重装机器人 |
| 33 | `ally_3_hp` | `uint16_t` | 2 | 当前血量：己方 3 号步兵机器人 |
| 35 | `ally_4_hp` | `uint16_t` | 2 | 当前血量：己方 4 号步兵机器人 |
| 37 | `ally_7_hp` | `uint16_t` | 2 | 当前血量：己方 7 号哨兵机器人 |
| 39 | `enemy_base_hp` | `uint16_t` | 2 | 当前血量：敌方基地 |
| 41 | `outpost_r_hp` | `uint16_t` | 2 | 当前血量：场地 R 侧前哨 |
| 43 | `outpost_b_hp` | `uint16_t` | 2 | 当前血量：场地 B 侧前哨 |
| 45 | `damage_difference` | `int16_t` | 2 | 己方总伤害减敌方总伤害 |
| 47 | `remaining_gold_coin` | `uint16_t` | 2 | 剩余金币：己方 |
| 49 | `ally_control_degree` | `uint16_t` | 2 | 累计控制度：己方 |
| 51 | `enemy_control_degree` | `uint16_t` | 2 | 累计控制度：敌方 |
| 53 | `supply_zone_active` | `uint8_t` | 1 | 己方补给区是否激活 |
| 54 | `small_energy_state` | `uint8_t` | 1 | 己方小能量机关状态 |
| 55 | `big_energy_state` | `uint8_t` | 1 | 己方大能量机关状态 |
| 56 | `fortress_r_state` | `uint8_t` | 1 | R 侧堡垒增益点状态，以己方视角解释 |
| 57 | `fortress_b_state` | `uint8_t` | 1 | B 侧堡垒增益点状态，以己方视角解释 |
| 58 | `base_gain_r_state` | `uint8_t` | 1 | R 侧基地增益点状态，以己方视角解释 |
| 59 | `base_gain_b_state` | `uint8_t` | 1 | B 侧基地增益点状态，以己方视角解释 |
| 60 | `own_highland_gain` | `uint8_t` | 1 | 己方制高点增益点是否激活 |
| 61 | `central_highland_r_state` | `uint8_t` | 1 | R 侧中央高地增益点状态，以己方视角解释 |
| 62 | `central_highland_b_state` | `uint8_t` | 1 | B 侧中央高地增益点状态，以己方视角解释 |
| 63 | `outpost_gain_r_state` | `uint8_t` | 1 | R 侧前哨增益点状态，以己方视角解释 |
| 64 | `outpost_gain_b_state` | `uint8_t` | 1 | B 侧前哨增益点状态，以己方视角解释 |
| 65 | `outpost_r_control` | `uint8_t` | 1 | R 侧前哨当前控制状态，以己方视角解释 |
| 66 | `outpost_b_control` | `uint8_t` | 1 | B 侧前哨当前控制状态，以己方视角解释 |
| 67 | `base_r_control` | `uint8_t` | 1 | R 侧基地当前控制状态，以己方视角解释 |
| 68 | `base_b_control` | `uint8_t` | 1 | B 侧基地当前控制状态，以己方视角解释 |
| 69 | `heavy_x` | `float` | 4 | 位置 x：己方 1 号重装机器人 |
| 73 | `heavy_y` | `float` | 4 | 位置 y：己方 1 号重装机器人 |
| 77 | `standard_3_x` | `float` | 4 | 位置 x：己方 3 号步兵机器人 |
| 81 | `standard_3_y` | `float` | 4 | 位置 y：己方 3 号步兵机器人 |
| 85 | `standard_4_x` | `float` | 4 | 位置 x：己方 4 号步兵机器人 |
| 89 | `standard_4_y` | `float` | 4 | 位置 y：己方 4 号步兵机器人 |
| 93 | `map_target_x` | `float` | 4 | 操作手指定的目标点 x：发送给己方哨兵 |
| 97 | `map_target_y` | `float` | 4 | 操作手指定的目标点 y：发送给己方哨兵 |
| 101 | `enemy_x` | `float[4]` | 16 | 敌方 1、3、4、7 号机器人 x 坐标 |
| 117 | `enemy_y` | `float[4]` | 16 | 敌方 1、3、4、7 号机器人 y 坐标 |
| 133 | `enemy_hp` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人当前血量 |
| 141 | `enemy_bullet_17_remain` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人剩余 17mm 允许发弹量 |
| 149 | `enemy_healing_buff` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人回血增益 |
| 153 | `enemy_cooling_buff` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人射击热量冷却增益 |
| 161 | `enemy_defence_buff` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人防御增益百分比 |
| 165 | `enemy_neg_defence` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人负防御增益百分比 |
| 169 | `enemy_attack_buff` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人攻击增益百分比 |
| 177 | `enemy_major_status` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人主要状态 |
| 181 | `enemy_sentry_posture` | `uint8_t` | 1 | 敌方哨兵当前姿态 |
| 182 | `enemy_coins_remaining` | `uint16_t` | 2 | 敌方剩余金币 |
| 184 | `enemy_coins_cumulative` | `uint16_t` | 2 | 敌方累计获得金币 |
| 186 | `total_damage_ally` | `uint32_t` | 4 | 累计总伤害：己方 |
| 190 | `total_damage_enemy` | `uint32_t` | 4 | 累计总伤害：敌方 |
| 194 | `ally_1_bullet_remaining` | `int32_t` | 4 | 己方 1 号重装机器人剩余累计允许发弹量 |
| 198 | `ally_3_bullet_remaining` | `int32_t` | 4 | 己方 3 号步兵机器人剩余累计允许发弹量 |
| 202 | `ally_4_bullet_remaining` | `int32_t` | 4 | 己方 4 号步兵机器人剩余累计允许发弹量 |
| 206 | `ally_base_status` | `uint8_t` | 1 | 己方基地防御状态 |
| 207 | `ally_base_shield` | `uint8_t` | 1 | 己方基地阵地控制状态 |
| 208 | `enemy_base_status` | `uint8_t` | 1 | 敌方基地防御状态 |
| 209 | `enemy_base_shield` | `uint8_t` | 1 | 敌方基地阵地控制状态 |
| 210 | `ally_fortress_mechanism_active` | `uint8_t` | 1 | 己方堡垒正在被敌方激活 |
| 211 | `ally_fortress_mechanism_time` | `int32_t` | 4 | 己方堡垒被敌方激活的计时，单位 s |
| 215 | `enemy_fortress_mechanism_active` | `uint8_t` | 1 | 敌方堡垒正在被己方激活 |
| 216 | `enemy_fortress_mechanism_time` | `int32_t` | 4 | 敌方堡垒被己方激活的计时，单位 s |
| 220 | `outpost_r_mechanism_active` | `uint8_t` | 1 | R 侧前哨阵地特殊机制是否正在生效 |
| 221 | `outpost_r_mechanism_time` | `int32_t` | 4 | R 侧前哨阵地激活计时 |
| 225 | `outpost_b_mechanism_active` | `uint8_t` | 1 | B 侧前哨阵地特殊机制是否正在生效 |
| 226 | `outpost_b_mechanism_time` | `int32_t` | 4 | B 侧前哨阵地激活计时 |
| 230 | `r_mechanism_active` | `uint8_t` | 1 | R 侧基地阵地特殊机制是否正在生效 |
| 231 | `r_mechanism_time` | `int32_t` | 4 | R 侧基地阵地激活计时 |
| 235 | `b_mechanism_active` | `uint8_t` | 1 | B 侧基地阵地特殊机制是否正在生效 |
| 236 | `b_mechanism_time` | `int32_t` | 4 | B 侧基地阵地激活计时 |
| 240 | `injury_total_damage` | `uint32_t` | 4 | 己方哨兵本次存活期间受到的累计总伤害 |
| 244 | `injury_killer_robot_id` | `uint16_t` | 2 | 击杀己方哨兵的机器人编号 |
| 246 | `out_of_combat_countdown` | `uint32_t` | 4 | 己方哨兵脱战状态倒计时 |
| 250 | `can_remote_heal` | `uint8_t` | 1 | 己方哨兵当前是否允许远程补血 |
| 251 | `can_remote_ammo` | `uint8_t` | 1 | 己方哨兵当前是否允许远程补弹 |
| 252 | `buff_robot_id` | `uint16_t` | 2 | Buff 所属机器人编号 |
| 254 | `buff_type` | `uint8_t` | 1 | Buff 类型 |
| 255 | `buff_level` | `int32_t` | 4 | Buff 增益值 |
| 259 | `buff_max_time` | `uint32_t` | 4 | 这种 Buff 的最大持续时间 |
| 263 | `buff_left_time` | `uint32_t` | 4 | 这种 Buff 当前剩余时间 |
| 267 | `tech_core_max_difficulty` | `uint32_t` | 4 | 己方当前可选择的最高科技核心装配难度 |
| 271 | `tech_core_basic_state` | `uint32_t` | 4 | 己方科技核心基础状态 |
| 275 | `tech_core_putin_state` | `uint32_t` | 4 | 己方能量单元放入状态 |
| 279 | `tech_core_move_state` | `uint32_t` | 4 | 己方能量单元平移状态 |
| 283 | `tech_core_rotate_state` | `uint32_t` | 4 | 己方能量单元旋转状态 |
| 287 | `enemy_tech_core_status` | `uint32_t` | 4 | 敌方科技核心状态 |
| 291 | `tech_core_remain_time_all` | `uint32_t` | 4 | 己方四级装配总剩余时间 |
| 295 | `tech_core_remain_time_step` | `uint32_t` | 4 | 己方当前单个装配步骤的剩余时间 |
| 299 | `latest_event_id` | `uint8_t` | 1 | 最近一次全局事件类型 |
| 300 | `latest_event_param_1` | `uint8_t` | 1 | 最近一次全局事件的第一个参数 |
| 301 | `latest_event_param_2` | `uint8_t` | 1 | 最近一次全局事件的第二个参数 |
| 302 | `self_17mm_barrel_heat` | `uint16_t` | 2 | 己方 17mm 枪管当前热量 |
| 304 | `self_shooter_barrel_heat_limit` | `uint16_t` | 2 | 己方枪管热量上限 |
| 306 | `self_shooter_barrel_cooling_value` | `uint16_t` | 2 | 己方枪管基础冷却率 |
| 308 | `self_cooling_buff` | `uint16_t` | 2 | 己方当前射击热量冷却增益 |

## ROS 2与A的接口

A的 `RefereeState.msg` 含新版汇总除 `map_target_x/y` 外的114个数据字段（R/B侧字段改用own/enemy命名）及全部事件常量，另含 `has_operator_target`、`operator_target_x`、`operator_target_y` 三个操作手目标字段，共117个数据字段；`referee_state.cpp` 完成字段转发与红蓝/坐标转换。`can_remote_heal/ammo` 仅作为观测交给决策，A不据此拦截请求；请求、命令、结果接口及队列、成功回读和超时逻辑保持现状。

决策适配层同步使用新版字段：前哨机制读取 `outpost_own_mechanism_time` / `outpost_enemy_mechanism_time`，基地机制不再用于前哨；敌方弹量读取 `enemy_bullet_17_remain`。已删除的RFID占位、复活资格、装甲和旧四态前哨状态从旧接口移除，不再作为有效输入。按 2026-12-06 约定，电控对不可见敌方及无效队友坐标填 `NaN`，热量按 `limit > 0` 判有效；决策侧 `RobotTrackEstimator` 对敌方做 `FRESH / COASTING(0~1.5s) / MEMORY(1.5~15s) / LOST` 统一轨迹估计（[总方案](gimbal_cue_and_track_estimator_design_20261206.md)）。本地接收年龄按每份A状态更新，不再使用已删除的雷达序号或源年龄，不代表服务器源数据的新鲜度。

以下消息均属于`rm2027_interfaces/msg`，折叠接口除外。A内部队列只通过话题接收请求，不与决策树共享内存请求表。

| ROS话题 | 类型 | 发布方→订阅方 | 内容 |
|---|---|---|---|
| `/referee/summary` | `RefereeSummary` | 桥→A | 完整业务状态，含操作手坐标 |
| `/referee/state` | `RefereeState` | A→决策/B/客户端 | 含己方坐标变换后的业务字段及 `has_operator_target`、`operator_target_x/y`（共 117 数据字段） |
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

取得首份summary且比赛阶段为4时，A每33.3ms发布完整`/ref_tx`，队列空也发布。非比赛阶段清理未完成请求和队列并停止`/ref_tx`，裁判状态`/referee/state`继续转发；新局使用下位机的新局回读基准。活动字段使用冻结目标，空闲字段取最新回读。四个LibXR命令话题没有跨话题事务编号。A的计时、去重与请求生命周期见[执行器说明](../README.md#a裁判业务执行器)。

当前业务观测从A出口供决策使用；操作手坐标由A转换到己方决策系，人工占用及交还由B处理，RosPorts不再承担操作手任务。B的NavigationTarget action和C的四话题接口均已实现；决策侧调用、结果读取与重建行为见[决策调用A/B/C](decision_executor_contract.md)。

裁判链路失效沿用现有字段，不增加通道，并按 2026-12-06 确认的**三级开火安全优先级**执行（已取代旧 `Standby` 节点）：
1. **优先级 1（硬安全撤火）**：非比赛阶段（`game_progress != 4`）、自身阵亡（`remain_hp == 0`）、过洞/折叠中（`nav_phase == 2` 或 `caps.has_fold && fold_state != kFoldUnfolded`）、尚未收到裁判或数据源守卫拦截时，决策显式向 C 提交 `(0,0,false,false)` 且禁用预瞄流（`cue.valid = false`）；
2. **优先级 2（断联/人工自主自卫，前提是未触发优先级 1）**：下位机明确上报 `referee_alive=false` 且 `game_progress=4` 时，或操作手接管导航（`nav_phase == 3`）且处于非过洞/未折叠的可开火状态时，决策提交 `(0,0,true,true)` 且置 `cue.valid = false`，交由自瞄自主选敌开火；
3. **优先级 3（正常控制）**：按固定开局或 HRL 提交，由 [决策调用 A、B、C](decision_executor_contract.md) 与 [总方案第 4 节](gimbal_cue_and_track_estimator_design_20261206.md#4-free_fire-规则与三级开火安全优先级第-2-项已全部闭环) 定义。

## B导航执行器ROS接口

B为独立常驻节点（`navigation_executor_node`），完整执行树和设计见 [B计划](../src/sentry_decide/NAVIGATION_EXECUTOR_PLAN.md)，几何真源位于 `src/sentry_decide/config/geometry/`。

| 方向 | 接口 | 类型 | 含义 |
|---|---|---|---|
| 决策→B | `/navigation_executor/navigate` | `rm2027_interfaces/action/NavigationTarget` | Goal含`int32 target_point_id`和`int32[] route_point_ids`（支持 0～4 个有序途经点） |
| B→决策 | 同一action的feedback | `uint8 phase` | 0空闲/1普通导航/2过洞/3人工占用 |
| B→决策 | 同一action的result | 空Result | 已接受任务仅`SUCCEEDED`或`CANCELED`，无FAILED；调用身份使用ROS action goal身份 |
| B→决策 | `/navigation_executor/phase` | `std_msgs/msg/UInt8` | 持续发布阶段，取消后仍可读取真实洞内阶段 |
| B→决策 | `/navigation_executor/nav_ready` | `std_msgs/msg/Bool` | 只读辅助标志，上报 `/navigate_to_pose` 服务端在线状态（配合 D 侧位姿停滞检测驱动 `NavDegradeGuard`） |
| A→B | `/referee/state` | `rm2027_interfaces/msg/RefereeState` | 读取已换边且已转至`decision`系的 `has_operator_target / operator_target_x/y`、`out_of_combat`、`game_progress` 等 |
| 定位→B→决策 | `/odom` → `/sentry_pose` | `nav_msgs/msg/Odometry` / `geometry_msgs/msg/PoseStamped` | B订阅 `map` 系 `/odom`，经相似变换 `T` 发布 `decision` 系 `/sentry_pose` |

非法最终点或途经点在接受阶段直接 REJECT，不进入任务执行；B 不使用 `/current_region`、`/goal_pose`、`/nav_status`、`/nav_cancel` 或 `/cmd_vel`，不发速度命令。负点ID不是B的停车指令，决策无目标时由端口取消自己的goal。人工任务期间新决策请求只保留最新，洞内等对侧对正点到达并展开及`ROTOR`确认后切换，人工到点后连续脱战满10秒交还（无60秒超时）。B自行处理Nav2、模式、机构、人工优先与洞中交接。

## 坐标与身份

裁判车辆 ID 中的“红方”和“蓝方”指车辆所属阵营。对 1、3、4、7 号车，红车 ID 分别为 `1/3/4/7`，蓝车 ID 分别为 `101/103/104/107`。同一辆车的 ID 不随观察方改变。

人工显式指定 `own_team:=red|blue`。桥保持官方固定场地坐标；A将红蓝转换为己方/敌方以及己方决策坐标；B负责map相似标定与位姿发布；决策不做坐标变换。

A的 `/referee/state` 含己方坐标的队友、敌人和操作手目标，红蓝业务字段改为own/enemy。B从A读取操作手目标和裁判状态。B将 `/odom` 经标定转换为 `/sentry_pose`（frame_id=decision），决策直接订阅该位姿。战略点表和洞表不再随阵营旋转。

红方参考下用六洞中心标定一次旋转、平移、统一缩放，后续复用map基准。标定阈值默认5cm/10cm，作为工具启动参数可覆盖。文件接入、公式、启动命令与接口迁移见 [坐标处理约定](coordinate_pipeline.md)。

## LibXR传输格式

当前桥使用LibXR v1：16字节头+payload+1字节尾CRC8。头依次为前缀1字节、长度LE24、话题CRC32 LE32、时间戳微秒LE48、版本1字节、头CRC8；版本1，前缀0x5A。头CRC8覆盖前15字节，尾CRC8覆盖头和payload。CRC8反射多项式0x8C、初值0xFF；话题CRC32反射多项式0xEDB88320、初值0xFFFFFFFF、无最终取反。

电控使用同版本LibXR原生封包。完整`sentry_ref`包327字节，其中payload310字节；这些是LibXR传输信息，不能用于判断兑换成功。

## 2026-12-06 新增线语义约定（不改 310 字节载荷）

1. **敌方与队友坐标不可见或超 `1.0 s` 未更新填 IEEE 754 `NaN`**：在现行 310 字节 `sentry_ref` 中，当某敌方（`enemy_x[i], enemy_y[i]`）不可见/无有效定位或超过 `1.0 s` 未收到新有效定位，或某己方队友（`heavy_x/y`, `standard_3_x/y`, `standard_4_x/y`）未收到/定位无效/超时时，电控必须将对应 `float` 填为 **IEEE 754 `NaN`**（不再填默认 `0.0f` 或无限重发旧缓存）。蓝方 `28 - x, 15 - y` 变换后仍为 `NaN`，不会产生 `(28, 15)` 假坐标。**注意：操作手 `map_target_x/y` 不适用 `NaN` 规则，无目标时仍保持 `(0, 0)`，严禁填 `NaN`。**
2. **17mm 枪口热量有效性约定**：`self_17mm_barrel_heat` 与 `self_shooter_barrel_heat_limit`（载荷偏移 302～305）直走 `sentry_ref → ros2_libxr → /referee/state` 送达决策（不绕行自瞄）。电控未收到裁判系统首包热量上限前保持 `self_shooter_barrel_heat_limit = 0`；收到后正常填入 `> 0` 的上限与当前热量。决策侧仅在 `referee_alive == true && fresh && limit > 0` 时认定热量有效并解算比值（保留 `> 1` 超限值）。
3. **姿态反馈**：电控通过 `ahrs_quaternion` 上报姿态，无需提供 `ahrs_yaw_offset`。见[电控清单第 6 项](ec_interface_requirements_20261206.md#L20)。

## 电控联合验收清单

- [ ] 按下表顺序填充完整310字节载荷，116个字段；敌方数组顺序为1/3/4/7，未知值按消息定义填写。
- [ ] 电控发送`sentry_ref`、`fold_state`、`chassis_mode`，接收表中6条命令话题，字节序、类型、顺序两端一致。
- [ ] 远程次数300/513正确上报，目标301/514按两字节接收；重复目标不重复扣费，操作手购买也计入累计。
- [ ] 确认扣费后及时更新累计反馈；实际血量/弹量稍后到账不阻塞成功计数。
- [ ] 同帧购买与姿态不互相覆盖，基础姿态及强化标志真实回读；折叠反馈表示真实机构状态。
- [ ] 进程重启不擅自清零本局累计，跨局由电控正确切换；不发送溢出回绕目标。

桥的伪终端测试覆盖新版完整载荷、未知值、事件参数、负数计时、旧长度拒绝，以及远程大次数、姿态和折叠映射；以上实机清单尚未据此勾选。电控工程不在本仓库内。

## 可复制的电控C结构体

以下代码对应上表，编译时须使用IEEE754 32位float和小端平台。它只定义LibXR业务载荷。

```c
#pragma once
#include <stdint.h>

// 小端；float 为 IEEE754 binary32；bool 使用 uint8_t 0/1。
#pragma pack(push, 1)
typedef struct {
  uint8_t referee_alive;
  uint8_t game_progress;
  uint16_t stage_remain_time;
  uint8_t robot_level;
  uint16_t remain_hp;
  uint16_t max_hp;
  uint16_t exchanged_bullet_num;
  uint16_t exchanged_bullet_times;
  uint16_t exchanged_blood_times;
  uint8_t current_state;
  uint8_t own_mech_state;
  uint8_t out_of_combat;
  uint16_t team_allowance_left;
  uint8_t posture_strengthened;
  uint8_t attack_pose_remain_s;
  uint8_t defence_pose_remain_s;
  uint8_t move_pose_remain_s;
  uint8_t strengthened_attack_remain_s;
  uint8_t strengthened_defence_remain_s;
  uint8_t strengthened_move_remain_s;
  uint16_t bullet_17_remain;
  uint16_t ally_base_hp;
  uint16_t ally_1_hp;
  uint16_t ally_3_hp;
  uint16_t ally_4_hp;
  uint16_t ally_7_hp;
  uint16_t enemy_base_hp;
  uint16_t outpost_r_hp;
  uint16_t outpost_b_hp;
  int16_t damage_difference;
  uint16_t remaining_gold_coin;
  uint16_t ally_control_degree;
  uint16_t enemy_control_degree;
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
  float heavy_x;
  float heavy_y;
  float standard_3_x;
  float standard_3_y;
  float standard_4_x;
  float standard_4_y;
  float map_target_x;
  float map_target_y;
  float enemy_x[4];
  float enemy_y[4];
  uint16_t enemy_hp[4];
  uint16_t enemy_bullet_17_remain[4];
  uint8_t enemy_healing_buff[4];
  uint16_t enemy_cooling_buff[4];
  uint8_t enemy_defence_buff[4];
  uint8_t enemy_neg_defence[4];
  uint16_t enemy_attack_buff[4];
  uint8_t enemy_major_status[4];
  uint8_t enemy_sentry_posture;
  uint16_t enemy_coins_remaining;
  uint16_t enemy_coins_cumulative;
  uint32_t total_damage_ally;
  uint32_t total_damage_enemy;
  int32_t ally_1_bullet_remaining;
  int32_t ally_3_bullet_remaining;
  int32_t ally_4_bullet_remaining;
  uint8_t ally_base_status;
  uint8_t ally_base_shield;
  uint8_t enemy_base_status;
  uint8_t enemy_base_shield;
  uint8_t ally_fortress_mechanism_active;
  int32_t ally_fortress_mechanism_time;
  uint8_t enemy_fortress_mechanism_active;
  int32_t enemy_fortress_mechanism_time;
  uint8_t outpost_r_mechanism_active;
  int32_t outpost_r_mechanism_time;
  uint8_t outpost_b_mechanism_active;
  int32_t outpost_b_mechanism_time;
  uint8_t r_mechanism_active;
  int32_t r_mechanism_time;
  uint8_t b_mechanism_active;
  int32_t b_mechanism_time;
  uint32_t injury_total_damage;
  uint16_t injury_killer_robot_id;
  uint32_t out_of_combat_countdown;
  uint8_t can_remote_heal;
  uint8_t can_remote_ammo;
  uint16_t buff_robot_id;
  uint8_t buff_type;
  int32_t buff_level;
  uint32_t buff_max_time;
  uint32_t buff_left_time;
  uint32_t tech_core_max_difficulty;
  uint32_t tech_core_basic_state;
  uint32_t tech_core_putin_state;
  uint32_t tech_core_move_state;
  uint32_t tech_core_rotate_state;
  uint32_t enemy_tech_core_status;
  uint32_t tech_core_remain_time_all;
  uint32_t tech_core_remain_time_step;
  uint8_t latest_event_id;
  uint8_t latest_event_param_1;
  uint8_t latest_event_param_2;
  uint16_t self_17mm_barrel_heat;
  uint16_t self_shooter_barrel_heat_limit;
  uint16_t self_shooter_barrel_cooling_value;
  uint16_t self_cooling_buff;
} RefereePackWire;
#pragma pack(pop)

#if defined(__cplusplus)
static_assert(sizeof(float) == 4, "float must be 4 bytes");
static_assert(sizeof(RefereePackWire) == 310, "sentry_ref payload must be 310 bytes");
#else
_Static_assert(sizeof(float) == 4, "float must be 4 bytes");
_Static_assert(sizeof(RefereePackWire) == 310, "sentry_ref payload must be 310 bytes");
#endif
```

## 底盘模式闭环

桥新增 ROS 话题 `/chassis_mode_cmd` 和 `/chassis_mode`，消息载荷均为 `std_msgs/msg/UInt8`。`/chassis_mode_cmd` 由导航执行器 B 发布，`2` 请求 ROTOR，`3` 请求 FOLLOW。桥将该字节原样发送到 LibXR 话题 `chassis_mode`。

电控通过同名 LibXR 话题 `chassis_mode` 回传当前实际模式。桥收到 `0..3` 后发布 `/chassis_mode`，B 只根据该反馈推进过洞状态。模式命令在确认前持续发送。

过洞顺序为入口对正点导航成功、FOLLOW 确认、折叠确认、`NavigateToPose` 到对侧对正点（兼容 `easynav_nav2_bridge`，不再下发洞中心）、展开确认、ROTOR 确认、完成本洞。

B 的 ROS 命令 `/chassis_mode_cmd` 与反馈 `/chassis_mode` 均为 `std_msgs/msg/UInt8`，字段为 `data`，对应线上的 `uint8_t mode`。B 缓存最近一次模式和折叠反馈，不要求连续发帧，不附加反馈超时。模式、折叠、展开等待节点每个 tick（50 ms）先检查状态，未达目标则发送，确认后停止发送。折叠中仍发折叠，展开中仍发展开。

## C自瞄执行器与 2026-12-06 自瞄预瞄桥规划

现行 C 节点（`aim_executor`）为决策树内的 ROS 节点；现行四话题离散命令接口不经电控串口桥：

| 方向 | 话题 | 消息 |
|---|---|---|
| 决策→C | `/aim_executor/intent` | `rm2027_interfaces/msg/AimCommand` |
| C→自瞄 | `/aim_executor/command` | `rm2027_interfaces/msg/AimCommand` |
| 自瞄→C | `/aim_executor/receipt` | `rm2027_interfaces/msg/AimReceipt` |
| C→决策 | `/aim_executor/result` | `rm2027_interfaces/msg/AimReceipt` |

```text
# AimCommand.msg
uint64 request_id
int32 target_type   # 0无 / 1敌方地面车(官方红蓝ID) / 2前哨(0己/1敌)
int32 target_id
bool fire
bool free_fire

# AimReceipt.msg
uint64 request_id
```

全部使用 `rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile()`。决策内容变化生成新request_id；C持续以20 ms周期发送当前命令，收到相同request_id回执后停止，由主树C子树上报一次result。新命令替换旧命令，不匹配回执忽略；重复当前ID不重置已完成状态。回执仅表示“收到”，不表示命中或开火完成，不定义失败、超时及置信度判断。

**开火与待机规则（2026-12-06 已定，取代旧 `Standby`）**：非比赛阶段、自身阵亡、过洞/折叠中、或未收裁判/触发数据源守卫时，决策必须显式提交 `(0,0,false,false)` 硬撤火并置预瞄流 `valid=false`；比赛中下位机明确上报 `referee_alive=false && game_progress=4`，或操作手接管（`nav_phase==3`）且处于可开火状态（非洞中/未折叠）时，决策提交 `(0,0,true,true)` 交由自瞄自主选敌开火。C 只按规则转发命令，不自行判断裁判、阶段或机构状态。

C的result由独立子树发布，决策长期AimClient接收并按当前编号缓存，可通过`RosPorts::aim_client()->result()`读取；当前没有根黑板aim_results键，也未据此判断战斗任务完成。未收到匹配receipt时持续重传；收到后定时器立即停发，主树下一次推进时上报一次result。旧`topics.*.aim_cmd`字段仍参加非空校验，但不改变C固定话题。

### 2026-12-06 定稿扩展：独立本机 `127.0.0.1` UDP 自瞄桥与底盘交战自转通道

1. **独立本机 `127.0.0.1` UDP 自瞄桥（`autoaim_bridge_node` ↔ 本地 `rm_auto_aim`）**：
   同机 `q8b` 上的本地自瞄 `rm_auto_aim` 为纯 LibXR 进程（不依赖 ROS 2），且作为发送给电控 `target_euler` / `fire_notify` 的唯一云台控制出口（精瞄、水平粗指向预瞄与到位后 ±15° 扫视共用同一套 `target_euler` 下发格式）。自瞄 UDP 桥作为**独立节点**实现（可复用 `shared_topic` 库，不修改已修复的串口桥主程序 `bridge_node.cpp`，**不走电控串口**）：

| LibXR 话题（127.0.0.1 UDP） | 方向 | 对应 ROS 2 话题 | 语义与格式说明 |
|---|---|---|---|
| `aim_command` | 桥→自瞄 | `/aim_executor/command` | 低频离散目标与 `fire / free_fire` 硬门控，带 `request_id` |
| `aim_cue`（新增） | 桥→自瞄 | `/aim_executor/cue`（新增） | **高频水平预瞄绝对偏航角流**（`uint64 request_id, bool valid, float64 target_yaw`，不传俯仰角），无回执、只认最新帧；与 `AimCommand` 严格拆分 |
| `aim_receipt` | 自瞄→桥 | `/aim_executor/receipt` | 收到离散 `aim_command` 即回复 `request_id` 回执 |
| `aim_targets` | 自瞄→桥 | `/sentry/aim_targets` | 自瞄 `TrackSet` 最多 5 个视觉跟踪目标（统一方位角为相对云台光轴前向 `0`、左正右负 `atan2(-x, y)`）+ **当前云台绝对偏航角 `gimbal_yaw`**（`rad`, `[-π, π]`），不捎带热量 |

2. **决策 → 导航底盘自转角速度通道（`CombatSpinController`）**：

| ROS 话题 | 类型 | 发布方→订阅方 | 内容与超时规则 |
|---|---|---|---|
| `/sentry/spin_omega` | `std_msgs/msg/Float32` | 决策→导航栈 | 20 Hz 发布目标自转角速度 $\omega$（`rad/s`，左正右负，`0.0` 为停转，`KeepLast(1), Reliable, Volatile`）。导航侧超 `300 ms` 未收到新帧自动归零，过洞双钳位；电控仅在 `chassis_mode == 2 (ROTOR)` 响应 $\omega$。 |
