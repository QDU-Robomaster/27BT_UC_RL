> **历史文档（2026-10-31后不再作为当前实现依据）**：坐标已统一裁判系，观测已升级v6-103。当前说明见 [修复记录](audit_20261031.md)、[各组交接](team_handover_20261031.md)、[观测v6](observation_v6.md)。旧文中的“已验证/已实现”须以新文档和代码为准。

# 训练好的 RL 怎么接进来

> 一句话：**训练好的模型只需要接一个话题 `/sentry/rl/decision`。**
> 观测、掩码、安全、执行全在 `sentry_decide` 里，推理节点是独立进程，替换它不影响任何其他模块。

---

## 1. 拓扑

```
sentry_decide（C++，已在跑）
  ├─ 发布 /sentry/rl/observation   Float64MultiArray(88)
  ├─ 发布 /sentry/rl/mask          Int32MultiArray
  ├─ 发布 /sentry/rl/schema_hash   String（transient_local，只发一次）
  └─ 订阅 /sentry/rl/decision      Int32MultiArray(13)   ← 你的模型接这里

你的 RL 节点（Python / C++ 都行）
  ├─ 订阅 obs + mask，校验 schema
  ├─ 推理 → 解码成 13 个整数
  └─ 以 5 Hz 发布 decision
```

超时 500 ms 内没有新 decision → 自动落保底，不会停车也不会失控。

---

## 2. 观测格式（118 维，顺序固定）

> ⚠️ **本节已被 `docs/observation_v5.md` 取代（132 维，`sentry-obs-v5-132`）。**
> v4 里有 26 个维度在 2027 协议下永远填不出来（对方机器人血量、5 个 mate 槽位里的 2 个等），
> 另有若干语义与协议不符（前哨"控制度"其实是 3 档状态、`in_combat` 有权威来源）。
> 下面这张表保留作历史对照，**不要再按它实现**。

| 下标 | 字段 | 说明 |
|---:|---|---|
| 0 | `seq` | 必须回填到 decision |
| 1 | `stamp_ms` | |
| 2 | `hp` | |
| 3 | `hp_max` | |
| 4 | `shots` | 允许发弹量 |
| 5 | `alive` | 0/1 |
| 6 | `pos.x` | |
| 7 | `pos.y` | |
| 8 | `chassis_yaw` | 车头朝向（rad） |
| 9 | `gimbal_relative` | 云台相对角（rad） |
| 10 | `folded` | 0/1 |
| 11 | `region` | 0 己方低 / 1 己方高 / 2 中间高地 / 3 敌方低 / 4 敌方高 |
| 12 | `phase` | 0 pre / 1 outpost / 2 post / 3 late |
| 13 | `nav_running` | 0/1 |
| 14 | `t_match_s` | 比赛已过秒数 |
| 15 | `phase_remain_s` | |
| 16 | `radar_state` | 0 OK / 1 STALE / 2 LOST |
| 17 | `radar_age_ms` | |
| 18 | `action_age_s` | |
| 19 | `switch_count_5s` | |
| 20 | `base_hp` | -1 未知 |
| 21 | `control_deg` | -1 未知 |
| 22 | `coins` | -1 未知 |
| 23 | `since_supply_s` | 距上次领到弹多少秒；-1 = 还没领过 |
| 24 | `supply_ready` | 0/1，现在去补给区**估计**能不能领到（官方不给这个字段，靠弹数跳增 + 60 s 周期推） |
| 25 | `dist_home` | 到最近 `zone=home` 点的距离；-1 = 没有这种点 |
| 26 | `dist_supply` | 到最近 `zone=supply` 点的距离；-1 = 没有 |
| 27 | `since_hp_drop_s` | 距上次掉血多少秒（估算脱战） |
| 28 | `dist_nearest_enemy` | 雷达可见 ∪ 自瞄跟踪里最近的敌人距离；-1 = 没有 |
| 29 | `in_combat` | 0/1，掉血 3 s 内或敌人 5 m 内。交火中弹/血不足时 BT 会**主动导航脱战**，不是原地等 |
| 30–34 | `outpost[0]` | owner, hp, control, alive, known |
| 35–39 | `outpost[1]` | 同上（对方前哨） |
| 40–44 | `mate[0]` | alive, known, rel.x, rel.y, lane |
| 45–49 | `mate[1]` | |
| 50–54 | `mate[2]` | |
| 55–59 | `mate[3]` | |
| 60–64 | `mate[4]` | |
| 65–70 | `enemy[0]` | visible, known, type, id, rel.x, rel.y |
| 71–76 | `enemy[1]` | |
| 77–82 | `enemy[2]` | |
| 83–88 | `enemy[3]` | |
| 89–94 | `enemy[4]` | |
| 95 | `aim_count` | 自瞄当前跟踪到的目标数（0–5） |
| 96–99 | `aim[0]` | tracking, id（装甲号）, distance_m, bearing_body |
| 100–103 | `aim[1]` | 同上 |
| 104–107 | `aim[2]` | 同上 |
| 108–111 | `aim[3]` | 同上 |
| 112–115 | `aim[4]` | 同上 |
| 116 | `kill_count` | 雷达按灯条判定的累计击杀；**-1 = 未知（雷达未接）** |
| 117 | `since_kill_s` | 距上次确认击杀多久；-1 = 未知 |

> 自瞄块来自 `target_frame`（`ArmorTrackerTarget`）：`distance_m = |position|`，
> `bearing_body = atan2(position.y, position.x)`，坐标系为公开 B 系（x 右 / y 前）。
> 转 ROS `base_link`：`x_ros = y_B`，`y_ros = -x_B`。

> 未知量用 `-1` 或 `known=0` 表示；**不要把未知填成 0 当真值**。

---

## 3. 掩码格式

```
[0]        allow_free_fire (0/1)   ← 允许"目标由自瞄自选"（雷达丢失时）
[1]        allow_fire (0/1)        ← 此刻是否存在可开火的目标
[2]        allow_buy_ammo (0/1)    ← 现在买弹是否合理（弹少、有钱、已脱战）
[3]        allow_buy_hp (0/1)      ← 现在买血是否合理（血少、有钱、已脱战）
[4]        n_points
[3..]      allowed_points 的 id 列表
[ ]        n_targets
[ ]        allowed_targets 的 id 列表
[ ]        n_tunnels
[ ]        allowed_tunnels 的下标列表
```

`allow_free_fire` 与 `allow_fire` 的区别：
`allow_free_fire` 是权限（允许自瞄自己挑），`allow_fire` 是状态（现在扣扳机有没有意义）。
`allow_fire = 0` 时，fire 头应当被 mask 掉，避免模型学成"对空气开火"。

**动作里用的是"掩码列表的下标"，不是原始 id。** 解码时再映射回去。

`allowed_targets` = 雷达已知目标 ∪ 自瞄当前跟踪到的目标（**只装机器人 id**）；
两者都为空时才 `allow_free_fire = true`（自瞄全权）。

前哨**不在** `allowed_targets` 里：用 `target_type=2` + `target_id=0`（己方）/`1`（对方）选择。
（旧版 `typed-targets-v1` 的 `65536/65537` token 编码已废弃，见 `rl_training_doc.md` §3.4。）

> 已知限制：`allowed_ops` 还没发布，参考节点把操作固定为 0。要支持买弹/回血，先把它加进掩码格式。

---

## 4. 动作头约定

| 头 | 长度 | 语义 |
|---|---|---|
| nav | `len(points) + 1` | 前 N 个对应 `allowed_points`，最后一个 = HOLD |
| tunnel | `len(tunnels) + 1` | 最后一个 = 不过洞 |
| target | `len(targets) + 2` | 0 = NONE，1..K = `allowed_targets`，K+1 = FREE_FIRE |
| fire | 1 | sigmoid，>0.5 视为允许 |

解码规则（参考节点 `encode()` 已实现）：

```
point   = allowed_points[nav_idx]       或 -1（HOLD）
tunnel  = allowed_tunnels[tun_idx]      或 -1
target  = (0,0) / (1, allowed_targets[i]) / FREE_FIRE
fire    = fire && (有目标 或 FREE_FIRE)  （Guard 还会再过滤一次）
```

---

## 5. 决策格式（13 个整数）

```
[0] target_point    点位 id / -1 保持
[1] tunnel_id       隧道下标 / -1
[2] target_type     0 无 / 1 机器人 / 2 前哨 / 3 基地
[3] target_id
[4] fire_allowed
[5] free_fire
[6] op.type
[7] op.param_a
[8] op.param_b
[9] op.id
[10] obs_seq        ← 必须回填，落后超过 2 帧会被丢弃
[11] buy_ammo        0/1，请求购买弹药（远程兑换，有延迟）
[12] buy_hp          0/1，请求购买血量
```

> `buy_ammo` / `buy_hp` 只有在对应掩码位为 1 时才允许；否则 Guard 会清掉并可能记为违规。

---

## 6. 启动自检（必须做，否则等于没接）

1. **schema 哈希**：订阅 `/sentry/rl/schema_hash`，与模型包里的哈希比对；不一致 → **不发布任何决策**（让车走保底），并报错。
2. **维度**：观测必须是 118 维，否则丢弃。
3. **归一化统计**：`mean/std` 必须随模型一起保存，节点里加载同一份。
4. **动作维度**：模型输出头长度要与当前掩码长度兼容（掩码是动态长度，取前 `len` 个 logits）。

---

## 7. 参考节点

`src/sentry_decide/tools/rl_inference_node.py`

只改三处：

| 位置 | 改什么 |
|---|---|
| `load_model()` | 你的模型格式（torch / onnx / tensorrt） |
| `_split_heads()` | 你的输出头拆分方式 |
| `decide()` | 采样策略（argmax 或按概率采样） |

其余（订阅、掩码解析、动作解码、`obs_seq` 回填、dry_run、schema 校验）不用动。

运行：

```bash
# 影子：只打印，不发布
python3 src/sentry_decide/tools/rl_inference_node.py --ros-args \
  -p model:=/path/model.pt -p schema_hash:=sentry-obs-v4-118 -p device:=cuda -p dry_run:=true

# 正式
python3 src/sentry_decide/tools/rl_inference_node.py --ros-args \
  -p model:=/path/model.pt -p schema_hash:=sentry-obs-v4-118 -p device:=cuda -p dry_run:=false
```

---

## 8. 上线三阶段

BT 侧用 `profile` 参数控制是否采纳 RL：

| profile | 行为 | 用途 |
|---|---|---|
| `0` shadow | **只听保底**，RL 决策只记录 | 首次上车、对比行为 |
| `1` assist | 听 RL，分歧记录 | 正常使用 |
| `2` safe | 听 RL；退化且与保底分歧时听保底 | 保守期 |

```bash
ros2 run sentry_decide sentry_decide_node --ros-args -p profile:=0   # 先影子
ros2 run sentry_decide sentry_decide_node --ros-args -p profile:=1   # 再放开
```

建议顺序：**影子 20 局 → assist 20 局 → safe 作为兜底保留**。

---

## 9. 延迟预算

| 项 | 预算 |
|---|---|
| 决策周期 | 200 ms（5 Hz） |
| 观测→推理→发布 | < 80 ms |
| BT 超时 | 500 ms |

推理超过 150 ms 时：降到 4 Hz，或换 ONNX/TensorRT，或把模型切小。**不要靠"多等一会"**，超时就会落保底。

---

## 10. 故障排查

| 现象 | 可能原因 | 处理 |
|---|---|---|
| 车一直走保底 | 没收到 decision / schema 不匹配 / `obs_seq` 落后 | 看 `/sentry/rl/schema_hash` 与节点日志 |
| 车不动 | nav 头一直选 HOLD，或点位全被掩码挡掉 | 打印 decision 与掩码 |
| 频繁撤点重发 | 动作抖动 | 最小保持 1 s + Guard 的 3 帧确认 |
| 开火不生效 | 被 Guard 清（折叠中 / 无目标 / 雷达恢复后 free_fire 失效） | 正常行为 |
| 观测维度不对 | schema 变更 | 重新对齐 golden vector |
| 有 decision 但不变 | 节点卡住 | 加心跳日志；BT 侧 500 ms 会落保底 |

---

## 11. 交给接手 AI 的清单

- [ ] 把参考节点的 `load_model()` / `_split_heads()` 换成你的模型
- [ ] 模型包里写入 `schema_hash`、`mean`、`std`
- [ ] 用 dry_run 跑 1 局，确认 118 维观测与动作解码正确
- [ ] 与 C++ golden vector 对比一次 obs/mask（逐位一致）
- [ ] profile=0 跑 20 局，对比 RL 决策与保底决策的分歧率
- [ ] profile=1 跑 20 局，确认门禁指标
- [ ] 保留 profile=2 作为现场兜底
- [ ] 交付：模型 + schema 哈希 + 复现命令 + 评估报告
