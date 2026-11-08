# 2027哨兵快照契约。包名沿用rm2026；雷达组必须复制本工作区全部msg原文件。
std_msgs/Header header        # frame_id 必须是约定的雷达场地系（固定 referee_field）
int32 faction                 # 本方阵营：FACTION_RED / FACTION_BLUE
float32 source_age_ms         # 数据在雷达侧的年龄，单位 ms（用于算新鲜度）
int32 kills                   # 雷达判定的累计击杀数，-1 = 未知
uint32 pipeline_epoch         # 处理管线代号（重启/重置时必须变化，旧帧作废）
uint64 sequence               # 帧序号（防旧帧覆盖新帧）
SentryRadarEnemy[5] enemies   # 5 个敌人
SentryRadarMate[5] mates      # 5 个队友
SentryRadarOutpost[2] outposts # 2 个前哨：0 己方 / 1 对方

int32 FACTION_RED=1           # 红方
int32 FACTION_BLUE=2          # 蓝方
