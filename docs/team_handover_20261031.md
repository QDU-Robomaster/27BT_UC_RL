## 当前坐标约定更新（2026-11-01）

[own_team与固定地图解耦](map_identity_decoupling_20261101.md)覆盖下方旧版几何说明：红蓝共用decision.yaml己方点表own_field及同一nav_to_field；不再旋转配置。雷达/裁判原始位置继续是referee_field，RosPorts在输入时转成own_field。RL为v7-103/own-field-v2，不重复旋转。own_team仍处理敌我、前哨/RFID选边与采购发送者。

--- 以下按此前接口阶段保留 ---

# 2027哨兵各组接口交接（2026-10-31）

本文件列出外部团队需要实现和验证的事项。当前工作区已完成接收/发布和保护逻辑；不代表外部设备已实现。请以源码消息定义和本文件为当前契约，旧 `ec_iface_spec_2027.md` / `open_questions.md` 的历史描述不可作为已完成证明。

## 全员统一坐标

唯一决策地图为 `referee_field`（m）：原点为红方补给站附近围挡交点；+X沿长边指向蓝方，+Y沿短边指向红方停机坪/机库侧，遵循通信协议0x020B。红蓝不改变全局坐标定义。

旧点表“我家”用户确认属于红方，已按 `(28-x,15-y)` 整体迁移。当前红方家点ID100为 `(2.61,1.52)`，对侧蓝方家点为 `(25.39,13.48)`。点ID仍表达战术用途；蓝方运行时决策节点按开局人工own_team:=blue把所有战术点/隧道/前哨/高地旋转180°，观测位置仍是固定裁判系。己方身份由开局人工指定red/blue，不由裁判ID确认或否决；决策和串口桥使用同一设置，换边重启。

只保留一处运行时变换 `nav_to_field`：

```
p_field = R(yaw) p_nav + [dx,dy]
p_nav   = R(-yaw) (p_field - [dx,dy])
```

前者用于导航odom→决策位置；后者用于决策Goal→导航map。默认未标定而禁用，确认恒等变换也必须显式 `enabled: true`。不再用虚拟odom yaw推底盘/云台方向。雷达和裁判数据不经过导航变换。

## 电控组

| 编号 | 必须实现/修复 | 验收 |
|---|---|---|
| EC-01 | 用 `src/ros2_libxr/include/ros2_libxr/referee_2027.hpp` 的wire定义实现SharedTopic收发；USART1及USART6 CRC通过原始帧送 `ref_frame`；收到 `ref_tx` 内容按cmd_id组裁判帧并选择bus | 对比抓包逐字节，不能使用zip里旧的referee_state代替 |
| EC-02 | 实现fold_cmd及chassis_state，真实限位/到位反馈；未知/运动中不报完成 | 1折叠/2展开；状态0未知/1折叠中/2已折叠/3展开中/4已展开；持续刷新，断流1秒上位机判未知 |
| EC-03 | `chassis_data` 的vx/vy单位m/s，w单位rad/s；不得继续当[-1,1]摇杆缩放。ROTOR必须使用目标w，0必须停转 | 0.2m/s前进实测、正负侧移实测、±w及0测试；速度参考系由导航最终输出确定 |
| EC-04 | 固件本地控制看门狗，底盘/云台/发射独立超时，零指令不表示切回RC；`HostData` last_*_time当前未消费 | 拔USB/杀NUC进程，所有旧控制指令失效；不依赖NUC能发最后一包 |
| EC-05 | 修 `User/xrobot.yaml` 的INDEPENDENT目标模块 `Gimbal` 为正确底盘实例；同步生成入口、补齐VT13/Launcher等真实装配 | 0/1/2/3逐模式实测，缺模块名在启动时报错，不静默丢绑定 |
| EC-06 | 统一20261029裁判结构，别直接memcpy旧结构；0x0201的输出位在16而非12，0x0204为7字节 | 已知字节向量核对全部实际使用命令；不要只验CRC |
| EC-07 | 自瞄topic、数据域、USB口、float布局与自瞄组统一，单一进程独占一条物理串口 | 确认是否分两个CDC；不能让两个进程竞争同一个tty |

SharedTopic：`0x5A + len[3,BE] + topic_crc32[4,LE] + timestamp_us[8,BE] + CRC8 + payload + CRC8`。裁判帧：`0xA5 + data_length[2,LE] + seq + CRC8 + cmd_id[2,LE] + data + CRC16`。不要把cmd_id算进data_length。

| topic | 方向 | payload |
|---|---|---|
| ref_frame | 电控→NUC | 136B：bus:u8, seq:u8, len:u16, tick_ms:u32, raw[128]；raw含完整裁判帧 |
| ref_tx | NUC→电控 | 136B：cmd_id:u16, len:u16, bus:u8, rsv[3], data[128]；data只含裁判内容数据段 |
| chassis_data | NUC→电控 | 12B float vx/vy/w，SI单位 |
| chassis_mode | NUC→电控 | u8，0 RELAX/1 INDEPENDENT/2 ROTOR/3 FOLLOW |
| fold_cmd | NUC→电控 | u8，1折叠/2展开 |
| chassis_state | 电控→NUC | 22B，详见同名wire结构；不得用“推测已折叠”占位 |
| ahrs_quaternion | 电控→NUC | 16B，Eigen内存x/y/z/w |
| yawmotor_angle | 电控→NUC | float，rad；当前zip来自电机abs_angle减yaw_zero |

买弹/回血由NUC转换 `0x0301/0x0120`；电控只组帧转发，**不要同时消费 `/sentry/buy_*` 再执行一次**。Int32意图话题保留用于观测，不是第二个执行入口。回执来自0x020D计数。

## 自瞄组

- AIM-01：实现 `/sentry/attack_cmd`（`std_msgs/Int32MultiArray`）：`[type,id,fire_allowed,free_fire]`，type=0无目标/1机器人/2前哨，前哨id=0己方侧/1对方侧（是位置索引，控制权会变化）。机器人ID用官方红1/3/4/7、蓝101/103/104/107；不能把装甲分类下标直接当官方ID。
- AIM-02：实现 `/sentry/aim_targets`（`Float64MultiArray`）：`[count, id,tracking,distance_m,bearing_camera,exposure_us, ...]`，0≤count≤5，每目标5项。公开B系 x右/y前，bearing=`atan2(y_B,x_B)`。ID须与雷达统一。发布空列表说明明确无目标；断流300ms决策视为未知。
- AIM-03：决策许可是上限，实际开火仍须自瞄的跟踪/对准/弹道门控；许可false或超时立即撤销发射。不要让Aimer::auto_fire独立绕过决策许可。
- AIM-04：相机帧、IMU、发射许可各自检查时效；相机卡死不允许最后一帧fire=true无限保持。电控也要有独立发射看门狗。
- AIM-05：本次zip只发送ahrs_quaternion，当前自瞄期待host/gimbal_quat等；由两组明确话题名、域和传输口，写入实际运行配置并验证。

## 雷达组

- RAD-01：**使用本工作区 `src/rm2026_vision_interface/msg/SentryRadar*.msg` 原文件**重新生成消息包。包名保留兼容，但内容是2027契约。同名不同字段顺序/宽度不能互通。当前分支引用的 `FACTION_UNKNOWN` 本地没有；无有效阵营时跳过发布，不依赖该常量。
- RAD-02：`enemies[5]` 固定角色槽为 **1、3、4、6、7**，本方红→敌ID101/103/104/106/107，本方蓝→1/3/4/6/7。空中6号槽保持known=false，决策不当作地面攻击目标。
- RAD-03：topic `/sentry/radar_snapshot`，QoS reliable depth1，`header.frame_id="referee_field"`，坐标直接是上述裁判场地系m。双方都不再交换轴/翻转/厘米缩放，转换在雷达生产侧完成。
- RAD-04：source_age_ms包含拍摄/融合到发布的处理年龄；epoch在重启/重置时变更，sequence单调。重复seq不会刷新数据寿命。默认300ms隐藏目标，1000ms判断链路lost。
- RAD-05：unknown不填假坐标；known=false。仅预测/猜测目标不要报visible=true；未知生死alive_known=false；无击杀源kills=-1。前哨/队友由裁判取得，雷达未接可靠源时保持known=false。
- RAD-06：当前Git分支只有ROS发布，未提供比赛中雷达→哨兵链路。需按通信协议机器人交互通道0x0301子内容0x0200–0x02FF约定物理传输/紧凑payload；不能把选手端0x0305当成哨兵接收接口。压缩、频率、丢包和重启策略由雷达/电控实现后提供抓包。最终NUC发布者必须满足上面的ROS契约。

## 导航组

- NAV-01：提供 `nav_to_field` 的dx/dy/yaw标定和至少3个不共线控制点误差；确认odom/goal使用的导航frame名（当前`map`）。对齐裁判围挡原点，不能仅对齐STL外包围盒。
- NAV-02：`/odom` 的位置为导航map坐标；orientation是固定虚拟朝向，已确认不会随底盘/云台转动。位置经过决策入口变换后用于裁判地图。输出≥10Hz，断流500ms决策取消运动。
- NAV-03：接收 `/goal_pose` PoseStamped，已由决策做逆变换到map；朝向w=1为导航虚拟参考，不是云台对准要求。`/nav_status` Int32=0idle/1running/2success/3failure；当前无Goal UUID，必须防旧Goal结果覆盖新目标，后续建议Nav2 action或带ID状态。
- NAV-04：`/nav_cancel` Empty收到后取消当前Goal并停止控制输出。只有导航能正常发布非零速度；决策零速/取消必须拥有可靠优先级，推荐在导航末端/电控入口实施速度仲裁，不能“谁最后发布谁赢”。
- NAV-05：穿洞由导航完成路径、对正、朝向及净空；决策只依次发入口→等fold反馈→已有洞中心→出口→等unfold反馈。导航必须确认成功意味着已到对正点。25秒超时会取消。
- NAV-06：`/current_region` Int32=0own_low/1own_high/2mid/3enemy_low/4enemy_high，按实际阵营解释；不是场地全局左右枚举。
- NAV-07：确认fake_vel_transform的最终输出frame是底盘还是云台，并在电控接口固定一次；参考上游 `/cmd_spin` 使用 `example_interfaces/Float32`，本地是 `std_msgs/Float32`，需适配/改配置，不能只同名。

## RL/仿真组

- 新schema `sentry-obs-v6-103`，唯一字段表 `src/sentry_decide/config/observation_schema.json`，打包函数 `observation_wire.cpp`；旧模型/归一化/绑定/哈希不能继续冒用v4。
- 输入统一 `/sentry/rl/input`（rm2027_interfaces/DecisionInput），观测和掩码原子成对。序号和时间戳是元数据，不能送入策略网络。动作仍13个int32，op字段保留为0。
- 6头：选点、选洞、选目标、开火、买弹、回血；固定ID词表，不能用“当前allowed列表的第几个”作为稳定logit语义。模型导出接口见推理节点文件说明。
- 103维包含阵营、待兑换状态、裁判血量/场地/姿态/经济/队友、雷达4台地面目标、自瞄5目标。无真实朝向、未验证的敌方HP/击杀/加密和热量常量不作输入。
- 更新仿真桥使其发布typed裁判话题、2027雷达消息、referee_field坐标和原子输入；虚拟导航图也需显式恒等标定。保持未知值/断流/乱序/延迟与实车同样处理。
- 更新奖励经济规则：回血费用随已比赛时间增加，恢复上限60%、受后勤系数、6秒延迟、死亡不退币；17mm远程每次100发、150币、6秒延迟、全队兑换上限。不得把请求回执当实际到账。
- 当前已迁移红方点表；旧simside/sync_points.py继续运行会覆盖回旧坐标，必须先升级。外部训练仓库的core_manifest、绑定源和schema由该仓库负责人重新同步；本轮未动其代码或训练状态。

## 完整接口仿真交接补充

复审A–D修复、训练输入来源约束及本轮两侧保底过洞复验证据见[复审修复记录](review_fixes_20261031.md)。当前模型bundle必须具备预处理和归一化来源信息；旧接口测试bundle需重新验证导出，不能沿用旧文件宣称兼容。

电控/裁判已提供PTY验收替身，走生产ros2_libxr编码解码；它证明上位机契约可互通，不代表zip内固件已实现。参考simside/tools/arena_serial.py及车端docs/simulation_interface_20261031.md。

导航需实现/确认Goal状态、取消、速度仲裁、折叠前停车及洞内路径净空。仿真SDK是替身，当前短局只验证运动/折叠链路，不能宣称六洞通行通过。实车定位标定仍未完成。

自瞄只能发布敌方地面机器人正式ID，仿真已排除空中槽并使用视轴相对方位。雷达快照faction表示本方（不是敌方），坐标固定裁判系；槽位1/3/4/6/7，敌方地面观测排除6。

训练使用v6-103/own-side-v1，决策日志新增明确接管原因。正式ROS训练入口为sentry_rl.ros_client，旧直接C++端口注入只作诊断；模型导出为TorchScript bundle，不直接加载训练checkpoint。PAUSE、ready=false和空argv保留。

### NAV-03：过洞路径保持与到位确认

2026-10-31保底复验查出simside导航每帧重判过洞，离开入口0.35m带就切回普通避障，导致绕行和25秒超时。已按ROS目标生命周期锁存路径、取消时释放，洞口要求8cm误差和≤0.12m/s停稳。两侧公路隧道已完成折叠→穿越→展开，各8.4s。实车导航实现需确认同等语义，不能用加大超时替代路径与到位修复。证据见[tunnel_timeout_fix_20261031.md](tunnel_timeout_fix_20261031.md)。

### NAV-起伏禁行：导航代价地图落实（2026-11-01，用户最终口径）

哨兵禁走起伏路段，由导航全局/局部代价地图或keepout实现。用户自行选点；决策不加入禁区、选点过滤或额外停车保护，不接管路径规划。维持现有goal/status/cancel/cmd_vel接口。仿真仅在导航替身的规划地图中禁行，实际运动仍经过生产ROS与PTY。[范围与验收要求](no_bumps_contract_20261101.md)。

### NAV-过洞途经点：沿用现有接口

决策依次下发入口→确认折叠→现有洞中心→出口→确认展开；导航按顺序完成目标。洞中心和出口之间不展开，完整穿越共用原25秒超时。中断后若中心已在车后方则直接到出口，不倒车补点。无需新增完整路径提案消息。
