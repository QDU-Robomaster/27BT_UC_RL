# 己方决策坐标与 map 标定

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

> **版本说明（2026-12-06 同步）**：本文描述已落地的 `own_team`、A 红蓝变换与 B 六洞标定 `/sentry_pose` 坐标流水线；最新决策观测与预瞄总方案见 [gimbal_cue_and_track_estimator_design_20261206.md](gimbal_cue_and_track_estimator_design_20261206.md)。

2026-11-19 用户确认并授权：A 做红蓝转换，B 做 map 标定，决策不做坐标变换。本次不新增定位质量检查、接收超时或等待定位流程。

## 坐标职责

- 官方场地 `referee_field`：固定红方参考，28 × 15 m。桥保持原始协议字段和坐标。
- 己方决策 `decision`：固定己方视角，沿用红方模板的数值。战略点、洞 ID、点坐标和区域语义均不随阵营改变。
- 导航 `map`：原点在己方低处，轴向固定为己方部署约定；不是补给点原点，也不是每次开机位置。每场复用同一套 map 基准并完成重定位。

A 从显式 `own_team:=red|blue` 得到阵营。红方官方位置直接使用；蓝方绝对位置变换为 `(28-x, 15-y)`。A 将红/蓝前哨、堡垒等状态映射为 own/enemy；原本已经是 ally/enemy 的字段保持含义。A 不加载 map 标定。

B 使用唯一相似变换：

```
p_decision = scale * R(theta) * p_map + translation
p_map = R(-theta) * (p_decision - translation) / scale
```

T 不随阵营变化。B 的 `/odom` 输入为 map 位姿，输出 `/sentry_pose` 为 `nav_msgs/Odometry`，`header.frame_id=decision`；位置应用相似变换，姿态左乘标定 yaw 旋转，缩放不作用于角度。此话题用于位姿，不提供转换后的速度或协方差。

决策直接读取 A 的 `/referee/state` 和 B 的 `/sentry_pose`，只解析位姿，不再订阅原始 `/odom` 或应用标定。决策向 B 提交战略点 ID；B 查询固定点表并用 T 的逆变换生成 Nav2 目标。区域划分也固定为己方模板，不按阵营再次交换区域。

同一战略 ID 在红蓝两场比赛中得到相同 map 目标。官方场地上的实际位置随阵营对称，但该变化已经由部署约定及 A 的输入转换处理。

## 操作手接口

桥保留 `/referee/summary` 的 `map_target_x/y`（数值实际为官方场地坐标）。**2026-11-25 用户明确确认：首次操作前下位机默认发官方坐标 `(0,0)`，操作手不会指定此点；比赛结束后下位机也恢复为 `(0,0)`。原始 `(0,0)` 必须直接作为无目标丢弃，在红蓝转换和 map 转换之前完成判断，不能转换后进入导航。** 特别注意：蓝方若先转换，会把无目标 `(0,0)` 变成 `(28,15)`，误触发人工导航。

首次有效操作后下位机持续发送最近目标；有新目标发新的，无新目标重发旧的。操作手不会再次点击完全相同的坐标，因此坐标变化才算新目标，同坐标按重发处理。比赛结束清空 B 的人工任务及坐标去重历史是用户确认的要求（后续与其余 B 优化一起按授权推进）。本场景不考虑上下位机重启，操作手不选机器人 ID。A 在原始坐标中判断目标存在性后发布：

- `has_operator_target`
- `operator_target_x/y`：己方决策坐标

B 从 `/referee/state` 获取上述字段及裁判状态，不再直接订阅 `/referee/summary`。任务接管、坐标去重、穿洞和交还仍由 B 处理。转换后 `(0,0)` 可以是有效目标，不能重新按原始协议哨兵值过滤。

## 一次六洞标定

所有比赛前，以红方部署为参考，将 map 中实测的六洞中心与官方红方模板的六洞中心逐一对应。统一缩放，不做 x/y 独立拉伸，不做镜像。标定保存后每场直接复用，不在线拟合。

```bash
python3 src/sentry_decide/tools/calibrate_tunnel_transform.py \
  --tunnels src/sentry_decide/config/geometry/tunnels.yaml \
  --output /tmp/map_tunnel_centers.yaml --emit-template
```

填写模板的六组 `map_center` 后：

```bash
python3 src/sentry_decide/tools/calibrate_tunnel_transform.py \
  --pairs /tmp/map_tunnel_centers.yaml \
  --tunnels src/sentry_decide/config/geometry/tunnels.yaml \
  --model similarity \
  --max-point-residual-m 0.05 \
  --max-loo-residual-m 0.10 \
  --output src/sentry_decide/config/calibration/map_to_decision.yaml
```

两个残差阈值是标定工具的启动参数，默认分别为 0.05 m 和 0.10 m，可在以后覆盖。距离在决策坐标系中度量。六点拟合或留一预测超限时返回 2、输出残差报告，不覆盖已有标定文件。这是标定验收，不是新增导航运行门槛。

在 B 使用的 `decision.yaml` 设置：

```yaml
map_calibration: calibration/map_to_decision.yaml
```

路径相对配置文件；工具输出的 scale、rotation_deg、translation 被加载为 B 的相似变换。保留内联 `nav_to_field` 作为既有仿真/测试配置入口，支持 `scale`（默认 1）；指定文件时优先使用文件。仓库默认未填实测数据，未生成虚假的实车标定。

## 启动与接口迁移

统一决策程序将唯一的 `own_team` 参数传给内部 A：

```bash
ros2 run sentry_decide sentry_decide_node --ros-args -p own_team:=red -p config_file:=/absolute/path/decision.yaml
ros2 run sentry_decide navigation_executor_node --ros-args -p config:=/absolute/path/decision.yaml
```

独立运行 A 时同样显式传入 `own_team:=red|blue`，不要同时启动统一程序内的 A 和独立 A。B 不再需要 own_team；通过 A 接收己方业务状态。决策保留原有阵营参数用于自瞄机器人身份接口，坐标上不再按阵营分支。

`RefereeState` 中原先 `_r_/_b_` 的字段更名为 `_own_/_enemy_`，原先 `r_mechanism_*/b_mechanism_*` 更名为 `own_mechanism_*/enemy_mechanism_*`；原始 `RefereeSummary` 不变。消息消费者需要随接口一起重编译。

观测契约已升级至 `sentry-obs-v11-149`（[RL I/O Contract v2](rl_io_contract.md)）。模型预处理不再旋转蓝方位置或位移；沿用既有机器人 ID 归一化处理。旧官方坐标数据/模型不能仅改版本标签冒充新坐标数据。

## 本轮验证

- `colcon build --packages-select rm2027_interfaces sentry_decide`：通过。
- `ctest --test-dir build/sentry_decide --output-on-failure -j 1`：16/16通过。
- `coordinate_chain_integration_test`：真实运行统一决策/A和B，Nav2使用测试action服务；红蓝分别验证31°旋转、平移(1,1)、统一缩放1.025的六洞拟合文件加载、位姿位置/姿态、A队友/敌人和前哨字段、同一战略ID的相同map目标，以及操作手经A到B的目标。测试标定为合成数据，非实车标定。
- `map_calibration_test`：验证正逆变换、拟合、留一报告、阈值默认值与覆盖、验收不合格时保留原文件。
- DeepSeek Harness通过 `/home/chengdong/deepseek-harness` 下的 `pnpm dsh --profile headless` 做了只读启动入口/测试影响清单（本轮执行会话10011，退出0，无文件修改）。其提出的蓝方覆盖、B位姿出口覆盖等由Codex补充并独立运行验收；核心实现未委派。
