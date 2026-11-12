# 裁判总话题 /referee/summary 的载荷：与下位机 RobotGameRefereePack 扩展版一一对应
# 字段名与类型照抄固件（RefereeTypes.hpp），固件位段展开为具名字段
# 固件保留位（res_*）不进本消息；RFID 拼写（corrssing/zrapezium）与固件保持一致，勿"修正"
std_msgs/Header header

# ---- 可用性（下位机自判） ----
bool referee_alive            # true=裁判链路活/数据可信；false 时其余字段为最后已知值，决策自行降级

# ---- game_status（0x0001） ----
uint8 game_type               # 比赛类型
uint8 game_progress           # 比赛阶段，4=对局中
uint16 stage_remain_time      # 当前阶段剩余时间 s
uint64 sync_time_stamp        # 服务器 UNIX 时间戳 us

# ---- robot_status（0x0201） ----
uint8 robot_id                # 本机器人 ID（7=红方哨兵，107=蓝方哨兵）
uint8 robot_level             # 机器人等级
uint16 remain_hp              # 当前血量
uint16 max_hp                 # 血量上限
uint16 shooter_cooling_value  # 射击热量每秒冷却值（决策暂不使用）
uint16 shooter_heat_limit     # 射击热量上限（决策暂不使用）
uint16 chassis_power_limit    # 底盘功率上限 W（决策暂不使用）
bool power_gimbal_output      # 云台输出使能（决策暂不使用）
bool power_chassis_output     # 底盘输出使能（决策暂不使用）
bool power_launcher_output    # 发射机构输出使能（决策暂不使用）

# ---- sentry_info（0x020D，含姿态及强化） ----
uint16 exchanged_bullet_num         # 已兑换允许发弹量累计 (操作手可直接或者哨兵主动)
uint8 exchanged_bullet_times        # 已成功远程兑换弹量次数 (操作手可直接或者哨兵主动兑换，然后次数加一)
uint8 exchanged_blood_times         # 已成功远程兑换血量次数 (操作手可直接或者哨兵主动兑换，然后次数加一)
bool could_risen_free               # 当前可确认免费复活 （下位机自己判断死了然后直接发给裁判系统让哨兵复活，决策不用管）
bool could_risen_exchanged          # 当前可兑换立即复活  （下位机自己判断死了然后直接发给裁判系统让哨兵复活，决策不用管）
uint16 risen_cost                   # 兑换立即复活所需金币   （下位机自己判断死了然后直接发给裁判系统让哨兵复活，决策不用管）
uint8 current_state                 # 当前姿态：1 进攻/2 防御/3 移动
bool own_mech_state                 # 己方能量机关可进入正在激活
bool out_of_combat                  # 脱战（唯一权威）
uint16 team_allowance_left          # 队伍 17mm 可兑换数
bool posture_strengthened           # 当前是否强化姿态
uint8 attack_pose_remain_s          # 进攻姿态弱化前剩余 s
uint8 defence_pose_remain_s         # 防御姿态弱化前剩余 s
uint8 move_pose_remain_s            # 移动姿态弱化前剩余 s
uint8 strengthened_attack_remain_s  # 强化进攻剩余 s
uint8 strengthened_defence_remain_s # 强化防御剩余 s
uint8 strengthened_move_remain_s    # 强化移动剩余 s

# ---- rfid（0x0209，名字照抄固件；ROS 字段名禁大写，R1B1/RMUL 等序号统一转小写） ----   确认一下哪里来的
bool own_base
bool own_highland_center
bool enemy_highland_center
bool own_trapezium
bool enemy_trapezium
bool own_slope_before_r1b1
bool own_slope_after_r1b1
bool enemy_slope_before_r4b4
bool enemy_slope_after_r4b4
bool own_terrain_crossing_up_r2b2
bool own_terrain_crossing_down_r2b2
bool enemy_terrain_corrssing_up_r2b2
bool enemy_terrain_corrssing_down_r2b2
bool own_terrain_crossing_up_r3b3
bool own_terrain_crossing_down_r3b3
bool enemy_terrain_corrssing_up_r3b5
bool enemy_terrain_corrssing_down_r3b3
bool own_fortress
bool own_outpost
bool own_blood_supply_unoverlapping
bool own_blood_supply_overlapping
bool own_assemble
bool enemy_assemble
bool center_resource_rmul
bool enemy_fortress
bool enemy_outpost
bool own_tunnel_cross_down
bool own_tunnel_cross_up
bool own_tunnel_zrapezium_down
bool own_tunnel_zrapezium_up
bool enemy_tunnel_cross_down
bool enemy_tunnel_cross_up
bool enemy_tunnel_zrapezium_down
bool enemy_tunnel_zrapezium_up

# ---- 弹量与全量血量（0x0208 / 0x0003） ----
uint16 bullet_17_remain        # 17mm 剩余允许发弹量
uint16 our_outpose             # 固件基础段遗留，上位机以 outpost_r_hp/outpost_b_hp（红蓝）为准
uint16 red_base                # 己方基地血量
uint16 ally_1_hp               # 己方 1 号重装
uint16 ally_3_hp               # 己方 3 号步兵
uint16 ally_4_hp               # 己方 4 号步兵
uint16 enemy_base              # 对方基地
uint16 outpost_r_hp            # R 前哨血量（R/B 视角）
uint16 outpost_b_hp            # B 前哨血量
int16 damage_difference        # 己方总伤害 − 对方总伤害
uint16 remaining_gold_coin     # 剩余金币
uint16 ally_control_degree     # 己方累计控制度
uint16 enemy_control_degree    # 对方累计控制度

# ---- field_event（0x0101） ----
uint8 supply_zone_active       # 补给区激活
uint8 small_energy_state       # 小能量机关 0 未激活/1 已激活/2 正在激活
uint8 big_energy_state         # 大能量机关
uint8 fortress_r_state         # 0 未激活/1 己方/2 对方/3 双方/4 己方未控制
uint8 fortress_b_state
uint8 base_gain_r_state
uint8 base_gain_b_state
bool own_highland_gain         # 己方制高点
uint8 central_highland_r_state # 0 未激活/1 己方/2 对方/3 未控制
uint8 central_highland_b_state
uint8 outpost_gain_r_state
uint8 outpost_gain_b_state
uint8 outpost_r_control        # 前哨阵地控制 0 己方完全/1 己方临时/2 未控制
uint8 outpost_b_control
uint8 base_r_control           # 基地阵地控制三档
uint8 base_b_control
uint16 enemy_dart_hit_time_s   # 敌飞镖最后击中时间 s
uint8 enemy_dart_hit_target    # 敌飞镖最后击中目标
uint8 rmul_r_highland_activate # RMUL 高地/中央控制区
uint8 rmul_r_highland_control
uint8 rmul_b_highland_activate
uint8 rmul_b_highland_control
uint8 rmul_center_activate
uint8 rmul_center_control

# ---- 己方地面机器人位置（0x020B，2027 阵容：重装+3+4，无英雄/工程） ----
float32 heavy_x                # 己方重装位置
float32 heavy_y
float32 standard_3_x
float32 standard_3_y
float32 standard_4_x
float32 standard_4_y

# ---- robot_pos（0x0203） ----  （决策用不到）
float32 x                      # 本机器人位置 x，m
float32 y                      # 本机器人位置 y，m
float32 angle                  # 测速模块朝向，度，正北 0

# ---- radar（0x0301 队内快照，数组下标：0 敌重装 / 1 敌 3 步兵 / 2 敌 4 步兵 / 3 敌哨兵） ----    （里面很多数据用不到）
uint32 radar_sequence          # 快照序号
uint16[4] radar_robot_id
bool[4] radar_position_known
bool[4] radar_visible
float32[4] radar_x             # official 场地系，m
float32[4] radar_y
bool[4] radar_hp_known
uint16[4] radar_hp             # 未知=65535，不是 0
bool[4] radar_buff_known
uint8[4] radar_healing_buff    # 每秒回血 %
uint16[4] radar_cooling_buff   # 每秒额外冷却
uint8[4] radar_defence_buff    # %
uint8[4] radar_neg_defence     # 负防御 %
uint16[4] radar_attack_buff    # %
bool[4] radar_major_known
uint8[4] radar_major_status    # 0 存活/1 阵亡/2 无敌/3 无敌且弱化
uint16 enemy_coins_remaining   # 敌方剩余金币
uint16 enemy_coins_cumulative  # 敌方累计金币
bool enemy_sentry_posture_known
uint8 enemy_sentry_posture     # 敌哨兵姿态 1..6
bool armor_known
uint16 armor_x_mm              # 装甲模块局部坐标 mm
uint16 armor_y_mm
uint16 armor_radius_mm         # 0=无强化信息

# ---- map（0x0303 操作手指令） ----
float32 map_target_x           # 目标坐标 m；发 ID 时为 0
float32 map_target_y
uint8 map_target_robot_id      # 点的敌方机器人 ID；发坐标时为 0
uint8 map_cmd_keyboard         # 按键键值
uint16 map_cmd_source          # 信息来源（区分操作手/云台手）

# ---- custom control（0x0311 自定义终端） ----
uint8 cc_version               # 应为 1
uint8 cc_message_type
uint16 cc_sequence             # 去重序号
uint8 r_outpost_status         # R 前哨四态，官方 1..4
uint8 b_outpost_status         # B 前哨四态
int32 r_mechanism_time         # R 基地激活计时 s
int32 b_mechanism_time         # B 基地激活计时 s
uint8 cc_valid_mask            # 字段有效位
uint16 cc_age_ms               # 数据年龄 ms   （不需要）
int16 cc_event_id              # 事件 ID，0=无   （这是什么）
int32 cc_event_param           # 事件参数  （这是什么）
