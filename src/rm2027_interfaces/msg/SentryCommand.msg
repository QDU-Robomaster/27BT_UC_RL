# 哨兵自主决策指令（上行，4 字段）
# 桥收到本消息后把 4 个字段分别打包为串口话题下发：
#   buy_bullet_num          → sentry_buy_bullet_num (uint16)
#   remote_buy_bullet_times → sentry_remote_buy_bullet_times (uint8)
#   remote_buy_hp_times     → sentry_remote_buy_hp_times (uint8)
#   state                   → sentry_state (uint8)
# 下位机 SentryProtocol 收到后编码 0x0120 组帧发裁判服务器
#
# ★ 计数为绝对值：兑换发弹量只能单调递增、远程兑换次数每次只能 +1，
#   违规由裁判服务器判非法不执行；取值合法性由决策层保证（确认看 sentry_info 回读）
# ★ 阵亡确认复活由下位机自动完成，不经本消息
uint16 buy_bullet_num           # 兑换发弹量累计值（绝对值，要考虑操作手）
uint8 remote_buy_bullet_times   # 远程兑换弹量请求次数（绝对值，+1 递增，要考虑操作手）
uint8 remote_buy_hp_times       # 远程兑换血量请求次数（绝对值，+1 递增，要考虑操作手）
uint8 state                     # 姿态：1 进攻 / 2 防御 / 3 移动（操作手能不能切换？）
