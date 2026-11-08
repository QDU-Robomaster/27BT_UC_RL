# 2027固定槽位：[1,3,4,6,7]；6号空中槽不参与地面目标，填known=false。
bool known          # 本槽位是否有效
uint8 robot_id      # 机器人 ID（含阵营偏移，红1/3/4/6/7，蓝101/103/104/106/107）
uint8 robot_type    # 兵种编号（2027 阵容：1 重装 / 3 步兵 / 4 步兵 / 6 空中 / 7 哨兵）
float32 x_m         # 场地系 x，单位 m
float32 y_m         # 场地系 y，单位 m
bool visible        # 本帧是否被看到（看得到不代表活着）
bool alive_known    # 存活状态是否已知
bool alive          # 是否存活（alive_known 为 false 时无效）
