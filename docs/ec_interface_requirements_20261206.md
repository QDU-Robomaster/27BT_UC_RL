# 电控接口与配合清单

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

> **文档说明（2026-12-06）**：本文是专门面向电控团队的持续同步接口清单，随决策/自瞄联调评审逐轮增量更新。本文**只聚焦电控与上位机之间的话题、载荷语义与运动/机构配合契约**，不涉及上位机内部 USB 端口复用或底层硬件布线安排；总架构与决策/自瞄侧设计见 [敌方位置估计与云台粗指向预瞄设计方案](gimbal_cue_and_track_estimator_design_20261206.md)，现行 310 字节载荷定义见 [01 通信约定](communication_design.md)。

---

## 一、已确定需要电控配合的事项

| 序号 | 模块/话题 | 已定要求与说明 | 状态 |
|---:|---|---|---|
| 1 | `sentry_ref` 载荷结构 | **维持现行 310 字节 / 116 字段布局不变**（见 [referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp) 与 [01 通信约定](communication_design.md)），不扩增或删改字段顺序；**不新增受击事件串口话题**。 | **已定** |
| 2 | `sentry_ref` 敌方坐标 `enemy_x[4]`, `enemy_y[4]` | 某敌方机器人（1、3、4、7 号）在雷达不可见、无有效定位或**超过 `1.0 s` 未收到该车新有效定位**时，电控必须将对应 `float` 覆写为 **IEEE 754 `NaN`**（禁止发 `0.0f` 或无限期重发旧缓存）。 | **已定** |
| 3 | `sentry_ref` 队友坐标 `heavy_x/y`, `standard_3_x/y`, `standard_4_x/y` | 某己方队友未收到定位、定位无效或**超过 `1.0 s` 未更新**时，电控同样覆写为 **IEEE 754 `NaN`**；**操作手目标 `map_target_x/y` 不适用 `NaN` 规则，无目标时仍保持 `(0.0f, 0.0f)`（严禁填 `NaN`）**。 | **已定** |
| 4 | `sentry_ref` 17mm 枪口热量字段（偏移 302～309） | 直接由电控经 `sentry_ref` → `ros2_libxr` → `/referee/state` 送达决策（不绕行自瞄）。约定：**未收到裁判系统首包热量上限前，保持 `self_shooter_barrel_heat_limit = 0`；收到后正常填入 `> 0` 的上限与当前 `self_17mm_barrel_heat`**。上位机据此判定热量有效。 | **已定** |
| 5 | `robot_game_ref`（电控 → 自瞄） | 继续由电控直接向自瞄发送 `robot_game_ref`（`RefereeTypes::RobotGameRefereePack`），与 `ros2_libxr` 的 310 字节 `sentry_ref` 互不干扰。 | **已定** |
| 6 | 姿态反馈 | 电控通过 `ahrs_quaternion` 上报相对于初始虚拟云台正轴的姿态。该轴由己方朝向对方，红蓝方向相反。电控无需提供 `ahrs_yaw_offset`。 | **已定** |
| 7 | 云台控制通道（`target_euler` / `fire_notify`） | 保持现有接口不变：`target_euler`（9 个 `float`，含 `rol/pit/yaw` 及一二阶导数）与 `fire_notify`（`bool isfire`）。同机自瞄视觉精瞄、云台水平粗指向预瞄、到位后 ±15° 扫视**共用同一套 `target_euler` 下发格式与路径**，电控无需新增云台预瞄或扫视模式。 | **已定** |
| 8 | 底盘 `ROTOR` 与交战自转 $\omega$ | **底盘处于 `ROTOR`（小陀螺，mode = 2）是响应角速度 $\omega$ 自转的前提**：上位机决策根据现有 `out_of_combat`、`injury_total_damage`、`remain_hp` 与视觉锁敌生成 $\omega$（`/sentry/spin_omega`）经导航栈合成下发；电控仅在 `ROTOR (2)` 下执行 $\omega$，处于 `FOLLOW (3)` / `RELAX (0)` / `INDEPENDENT (1)` 时硬件级忽略 $\omega$。 | **已定** |

---

## 二、待与电控确认的实车固件核对项

| 编号 | 待确认项 | 需要电控明确的具体内容 | 对系统联调的影响 |
|---:|---|---|---|
| **固件核对 1** | **电控可提供的数据** | 以用户提供的 `new_daohangxiaoche.zip` 核对电控可提供的数据。通信契约由决策侧定义，`ros2_libxr` 转接桥归决策侧负责（串口桥 4 项可靠性隐患已修）；电控按约定适配。`sentry_ref` 采用第 1 项的 310 字节布局。 | 实车发布情况待联调核实。 |
| **固件核对 2** | **`sentry_ref` 发送频率** | 明确实车端 `sentry_ref` 的实际发送周期/频率（目前上位机尚未在正式通信合同中冻结固定频率）。 | 用于上位机 `radar_stale_ms / radar_lost_ms / ref_stale_ms` 超时阈值与掉帧监控对齐。 |
| **固件核对 3** | **敌方属性未知值** | 核对未收到敌方属性数据时按 [RefereeSummary.msg](../src/rm2027_interfaces/msg/RefereeSummary.msg) 既有未知哨兵填写（`enemy_hp / enemy_bullet_17_remain` 填 `65535`，`enemy_major_status / enemy_sentry_posture` 填 `255`，禁止未知时填 `0`）。 | 用于区分“真实血量归零阵亡”与“未收到数据”。 |

---

## 三、持续更新记录

- **2026-12-06（第 1～2 轮对齐后建档）**：确认 310 B `sentry_ref` 保持不变；确立敌方/队友不可见填 `NaN`；确认 17mm 热量直走 `sentry_ref`（`limit > 0` 判有效）不经自瞄绕路；确立 `ROTOR` 为受击旋转前提与 `target_euler` 统一下发；保留实车固件核对项。
- **2026-12-06（第 3～4 轮补充）**：确立固定开局毁站下降沿兜底与途中 `free_fire` 自卫逻辑，并在 RL I/O v2 接入敌方属性；在第二节补充「固件核对 3」（敌方属性 `65535 / 255` 未知哨兵）。
- **2026-12-06（第 5 轮终版收口）**：明确敌/友坐标超 `1.0 s` 未更新清 `NaN`，且操作手 `map_target_x/y` 保持 `(0,0)` 严禁填 `NaN`；关闭受击自转归属存疑——采用决策侧基于现有裁判/视觉信号发 `/sentry/spin_omega` 经导航栈下发，电控仅 `ROTOR` 响应 $\omega$、不新增受击串口话题。
