# 一个前哨站的雷达快照（占位定义，需雷达组核对）
bool known          # 本槽位是否有效
uint8 owner         # 归属：0 未知 / 1 己方 / 2 对方 / 3 争夺
int32 hp            # 血量，-1 = 未知
uint8 control       # 占领进度，0-100（%）
bool alive          # 是否还在场
