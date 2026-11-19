> 更新：本文件记录早期调查和讨论。坐标与标定方案已由后续用户确认替换，以 [coordinate_pipeline.md](coordinate_pipeline.md) 为准：A转换红蓝，B应用map标定，决策不变换；阈值默认0.05/0.10m，可通过启动参数覆盖。

# 2026-11-19 跨分支接口与地图标定核对

## 1. 结论与边界

本文件只读核对现有代码和全部本地/远端分支，并冻结下一阶段使用的坐标原则。未修改转接桥、A、B、C 的代码、接口、执行树或运行配置；没有开始正式训练。

当前结论：

1. GitHub 最早的提交 faaeebc 只有 LICENSE。地图与点表首次出现在另一条孤儿根 19a34a0，不是最初提交自带。
2. 历史上出现过 tools/align_map.py 用至少三个洞中心拟合 SE(2) 的文档设计，但该脚本没有进入任何 Git 对象或分支。现有历史只有 render_buff_points.py 和 verify_geometry.py，没有六点最小二乘、残差或留一验证实现。
3. 六洞中心当前既用于过洞几何，也实际作为 Nav2 NavigateThroughPoses 的中间位姿；不是只用于画图。
4. A 有采购/姿态的最终结果消息；没有单独的 ROS 在途状态消息。决策客户端能知道自己已提交且尚未收到终态，但这不是 A 发布的状态。
5. C 当前只有收到 request_id 的回执，没有成功、失败、超时、命中或任务终态。
6. 决策自身直接订阅 /odom；B 的反馈只取 phase == 2 作为过洞禁火事实。导航耗时、途经点进度、动作年龄和 B 内部状态不进入模型。
7. 当前 B 的坐标实现与你确认的目标协议存在一处需要后续授权的冲突：B 按阵营重新组合导航标定。按你的要求，最终必须保留一份与阵营无关的 T_decision_from_map，红蓝语义旋转在另一层完成。

## 2. 全部分支和历史的核对

核对前执行了 git fetch --all --prune，工作树未清理、未覆盖。

远端和本地主要引用如下：

| 引用 | 提交 | 内容 |
|---|---|---|
| origin/main / 根提交 | faaeebc | 仅 LICENSE |
| main | 1fc757c | 从孤儿根 19a34a0 导入点表、洞表、地图 JSON、绘图脚本，再整理增益点 |
| codex/independent-point-config / origin | a9aa343 | 从 baf8cbe 分叉，增加点用途、官方区域元数据、静态校验和独立验证记录 |
| codex/official-inputs / origin | 12cea0a | 当前实现线，含 A/B/C 常驻执行器和输入有效性改造 |
| refs/stash | 4a0691a | 早期暂停的输入改动，不是提交分支 |
| Codex checkpoint 引用 | 302db99 | 会话检查点树，内容和当前实现线相同来源 |

最先有内容的是两条互不共享父提交的线：

    faaeebc (LICENSE only)
    19a34a0 (map, points, tunnels, render script) -> 1fc757c
                                             \n                                              merge 3f5a37d -> baf8cbe

baf8cbe 才首次发布完整 ROS 工作区，因此最早完整坐标变换代码是这里的 apply_frame_transform 和 navigation_to_referee，不是 faaeebc。

codex/independent-point-config 的实际功能提交是：

- d67644a：增加点用途、官方区域号和红蓝侧别元数据，不改批准的 45 点几何。
- 683c5c4：取消仅凭前哨建筑 HP=0 创建保底任务。
- da7cfb2、a9aa343：独立工作顺序和软件验证记录。

这条分支没有地图中心到决策中心的拟合实现。它对 tools/align_map.py 的引用来自更早文档，属于未随代码提交的设计描述。

## 3. A / B / C 当前真实接口

### A：采购与姿态

代码入口：

- [referee_executor.cpp](../src/sentry_decide/src/referee_executor.cpp)
- [referee_client.cpp](../src/sentry_decide/src/referee_client.cpp)
- [RefereeIntent.msg](../src/rm2027_interfaces/msg/RefereeIntent.msg)
- [RefereeResult.msg](../src/rm2027_interfaces/msg/RefereeResult.msg)

输入为 /referee/intent，一次只执行一种 operation：

| operation | 载荷 | A 的实际目标 |
|---|---|---|
| REMOTE_AMMO | 无 | 远程买弹累计次数 +1 |
| LOCAL_AMMO | ammo_amount | 非远程累计允许发弹量 + 增量 |
| REMOTE_HP | 无 | 远程买血累计次数 +1 |
| POSTURE | posture、strengthened | 姿态编码 1..6 |

每个动作槽在一次请求开始时冻结目标，并持续发送。终态发布到 /referee/result：

| status | 含义 |
|---|---|
| SUCCEEDED | 在 1.1 s 内观察到回读达到冻结目标 |
| FAILED | 参数不可表达，或首次发送后 1.1 s 内未达到目标 |

终态按 request_id + operation 关联。迟到成功不能改写已经发布的 FAILED，没有自动重试。

不存在独立 ROS 在途消息。RefereeExecutor 内部的 slot 有 active 状态；决策侧的 RefereeClient::busy() / waiting() 只能说明本地客户端仍有已提交、未收到匹配终态的请求。如果模型动作合法性需要同槽忙碌事实，应作为掩码/控制器条件，不把它当作 A 的观测字段。

### B：导航

代码入口：

- [NavigationTarget.action](../src/rm2027_interfaces/action/NavigationTarget.action)
- [navigation_ros.cpp](../src/sentry_decide/src/navigation_ros.cpp)
- [navigation_bt_nodes.cpp](../src/sentry_decide/src/navigation_bt_nodes.cpp)

决策只发送：

    target_point_id: int32
    route_point_ids: int32[]

route_point_ids 是按顺序先到的途经点，可以为空。B 自行查点、判区、选洞、处理操作手占用、折叠和 Nav2。

B 的 action 只有成功和取消两种终态，没有 FAILED 业务终态。非法最终点或途经点 ID 在接受阶段直接拒绝。持续反馈和独立 phase 话题值为：

| phase | 含义 |
|---:|---|
| 0 | 空闲 |
| 1 | 普通导航 |
| 2 | 过洞（含模式/折叠/展开） |
| 3 | 操作手占用 |

第一版模型不从 B 读取耗时、途经点进度、动作年龄或内部状态。决策只读取 phase，且只把 phase == 2 用作向 C 发出禁火的事实。

B 当前订阅 /odom，类型为 nav_msgs/msg/Odometry，要求 header.frame_id == map。这只用于 B 自己判区和区域记账；决策自己的导航位姿仍直接订阅 /odom，不经过 B。

六洞中心已经参与导航。TraverseTunnel 将非零 center 和出口对正点一起提交给 NavigateThroughPoses。

### C：自瞄

代码入口：

- [AimCommand.msg](../src/rm2027_interfaces/msg/AimCommand.msg)
- [AimReceipt.msg](../src/rm2027_interfaces/msg/AimReceipt.msg)
- [aim_executor.cpp](../src/sentry_decide/src/aim_executor.cpp)
- [aim_client.cpp](../src/sentry_decide/src/aim_client.cpp)

当前四话题链为：

    决策 -> /aim_executor/intent
    C    -> /aim_executor/command
    自瞄 -> /aim_executor/receipt
    C    -> /aim_executor/result

决策命令字段只有：

    request_id
    target_type
    target_id
    fire
    free_fire

自瞄回执和 C 结果都只有 request_id。C 的重传与去重只证明当前编号到最后一次同编号回执的送达关系：

- ��容变化时才生成新 request_id。
- 未收到匹配回执时每 20 ms 重传。
- 收到匹配回执后停止重传，并由 C 子树发布一次相同编号的 result。
- 没有成功、失败、超时、命中、击杀或任务完成语义。

第一版不把 C 内部状态、回执年龄或旧 AimAction 数据送入模型。AimCommand/AimReceipt 保留为执行接口，不是模型输入。

## 4. 冻结的坐标原则

标定对象固定为：

    Nav2 map  <->  官方决策坐标系 decision

定义唯一矩阵：

    T = T_decision_from_map
    p_decision = T * p_map
    p_map      = inverse(T) * p_decision

这套协议要求：

1. 标定完成一次并持久化上海矩阵；比赛运行期不再拟合。
2. 矩阵与 own_team 无关。红蓝切换不得重新计算、旋转或替换该矩阵。
3. 阵营只负责解释己方/敌方、点所属侧和目标归属。
4. 同一物理任务的 map 坐标只有一份。红蓝决策视图中的对称表示属于语义/点表映射层，反变换后必须得到同一 map 点。
5. 六洞按物理洞 ID 一一对应。决策侧中心从官方地图和 tunnels.yaml 读取，map 侧中心由实测后填写。
6. 位置和位移进入同一坐标系后再组模型输入；禁止在适配层、模型预处理层和动作逆映射层重复旋转。

### 当前代码冲突

当前 B 的实现是：

    红色 nav_to_field = T_red
    蓝色 effective     = S ∘ T_red
    S(x,y)            = (28-x, 15-y)

代码位置：[core.cpp](../src/sentry_decide/src/core.cpp) 的 navigation_to_referee，以及 [navigation_ros.cpp](../src/sentry_decide/src/navigation_ros.cpp) 的 make_pose。

这与最新要求“同一 T_decision_from_map、阵营旋转和 map 标定分层”不一致。按受保护模块约束，本轮没有修改 B。后续修改必须先向用户列出具体接口/执行树/配置变化并取得明确授权。

## 5. 六洞拟合格式

当时工作区新增的工具：`src/sentry_decide/tools/calibrate_tunnel_transform.py`（未随本文档提交）。

生成待填模板：

    python3 src/sentry_decide/tools/calibrate_tunnel_transform.py \
      --tunnels src/sentry_decide/config/geometry/tunnels.yaml \
      --output /tmp/map_tunnel_centers.yaml \
      --emit-template

模板必须填满六个 physical_id、六个 decision_tunnel 和六组 map_center：

    schema: rm2027-map-tunnel-centers-v1
    pairs:
      - physical_id: hole-1
        decision_tunnel: own_road_tunnel
        map_center: [x_map, y_map]
      # 另外五条，必须覆盖 tunnels.yaml 的全部名称且不重复

拟合并持久化：

    python3 src/sentry_decide/tools/calibrate_tunnel_transform.py \
      --pairs map_tunnel_centers.yaml \
      --tunnels src/sentry_decide/config/geometry/tunnels.yaml \
      --model similarity \
      --max-point-residual-m <要求上限> \
      --max-loo-residual-m <要求上限> \
      --output src/sentry_decide/config/calibration/map_to_decision.yaml

残差上限必须显式给出，没有安全默认值。工具支持：

- similarity：旋转、平移、缩放最小二乘。
- rigid：强制尺度为 1 的旋转和平移拟合。
- 每点残差和 RMS。
- 六次留一验证及留一最大残差。
- 正逆 3×3 齐次矩阵持久化。
- 输入完整性、有限值、重复 ID、缺失/重复洞名和退化点集校验。

输出中的 team_independent: true 是协议常量；产物不接受 own_team，也没有按阵营分支。

当时工作区的测试：`src/sentry_decide/test/map_calibration_test.py`（未随本文档提交）。当前 4 项通过，覆盖精确相似变换、刚性模型、逆变换往返、重复物理 ID 拒绝、完整报告和六折留一。

## 6. 每场 own_team 的唯一来源

每场比赛必须从同一个人工入口显式给出 own_team：red 或 blue。该输入必须：

- 没有 auto、空串或配置文件默认值。
- 本局内只读；换边必须重启比赛运行。
- 由决策与 B 接收同一个值。
- 不触发地图标定重算。
- 不改变标定文件、六洞物理中心或 map 目标。
- 只驱动己方/敌方语义、区域解释和点 ID 的队侧解释。

决策 [main.cpp](../src/sentry_decide/src/main.cpp) 与 B [navigation_ros.cpp](../src/sentry_decide/src/navigation_ros.cpp) 已经对缺失/非法值拒绝启动；当前尚未实现一个同时启动两者的单一比赛入口。该入口及移除 B 中阵营相关矩阵重组的改法属于受保护范围，需后续明确授权。

## 7. PPO 第一版可冻结与仍待确认

已确定：

- PPO；小型 MLP；短历史；动作头和合法性掩码；不使用 LSTM。
- 动作输出固定点 ID，不回归任意坐标。
- 自身位置直接来自 /odom 并进入决策，不经过 B。
- 不输入导航耗时、途经点进度、动作年龄或人工接管标志。
- B.phase == 2 只用于 C 禁火。
- A 请求终态可用；A 的 ROS 在途状态不存在。
- C 当前只有 request_id 回执。

不能直接复用当前 103 维 DecisionInput：

- 它包含 action_age_s。
- 它包含 nav_state 和 faction 等与最新输入边界不一致的旧字段。
- 它没有短历史。
- 它仍以固定裁判坐标为业务源，需与实际 T_decision_from_map 协议重新核对。

下一版应在任务/动作权限冻结后生成新的 schema hash 和字段表。旧 sentry-obs-v8-103 不得改名冒充新输入；正式训练继续暂停。
