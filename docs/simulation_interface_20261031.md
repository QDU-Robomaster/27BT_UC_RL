> 当前坐标契约为v8-103/referee-to-own-v3，见[固定裁判坐标与出生点NAV](referee_nav_frames_20261101.md)。下方旧版结果和坐标描述按当时版本保留。

# 完整接口仿真与上场配置

## 目录分工

- `/home/chengdong/27BT-UC`：车端决策、推理、消息和串口桥。
- `/home/chengdong/27BT-UC-simside`：Arena适配、虚拟电控/裁判、验收和回放。不上车。
- `/home/chengdong/rl_workspace/arena1_sim`：唯一物理引擎及Arena观战页。统一到上游e70c1f0（v0.8.0-beta.2），保留本地2773折叠麦轮模型及决策显示；采用上游原版场地和公路坡道。旧独立引擎已清理。
- `/home/chengdong/rl_workspace/sentry_rl`：训练接口和导出。保留PAUSE、ready=false、argv=[]，与决策共用上述统一引擎。

## 唯一仿真执行链

```text
Arena真值 → 官方裁判帧/SharedTopic → PTY → 生产ros2_libxr → 裁判/底盘ROS消息
Arena定位/雷达/自瞄/导航适配 → 正式ROS消息 → 生产sentry_decide
生产决策 → 目标/自瞄ROS消息 → 仿真导航/自瞄适配
仿真导航cmd_vel → 生产ros2_libxr → PTY chassis_data → Arena运动
生产折叠/采购 → 生产ros2_libxr → PTY fold_cmd/ref_tx → Arena规则执行
Arena实际受理/机构状态 → 裁判计数帧/底盘帧 → PTY → 生产反馈
```

不存在直接发布裁判摘要/折叠到位、直接调用决策内部Ports来通过验收的捷径。单元测试里的DebugPorts仍用于隔离逻辑测试，不作为全链通过证据。

仿真用data_source=sim并持续发布来源声明；接口名、类型和解析代码与实车相同，不伪装成real。使用隔离DDS域。本轮模拟定位map与裁判系为恒等变换，因此只在生成的仿真配置中enabled=true，车端未标定配置继续false。

Arena→裁判映射固定(x,15-y)，与己方红蓝无关；/odom四元数是固定导航虚拟朝向。车辆物理朝向不灌入导航yaw。最近点推断区域默认关闭，只靠导航协议/过洞记账；仿真SDK导航仍是导航替身，不能冒充真实导航性能验收。

## 启动与验收

```bash
source /opt/ros/jazzy/setup.bash
source /home/chengdong/27BT-UC/install/setup.bash
python3 /home/chengdong/27BT-UC-simside/tools/run_interface_sim.py \
  --team red --seconds 34 --profile 2 --test-policy --domain 194 \
  --fault-plan /home/chengdong/27BT-UC-simside/runs/faults.json \
  --replay --output /home/chengdong/27BT-UC-simside/runs/new-check
python3 /home/chengdong/27BT-UC-simside/tools/check_interface_run.py \
  /home/chengdong/27BT-UC-simside/runs/new-check --faults
```

`--test-policy`是接口刺激，不是训练模型；要检查导出的真实模型使用`--model /path/bundle.pt`。`--test-purchase`重复发送同一远程买弹计数，验证串口封装、引擎受理、幂等回执与6秒实际到账。该请求直接测试采购接口，不作为RL策略有效性的证据。

完整接口节点按单调时间判断超时，当前只支持实时速度。--no-realtime/--speed非1明确拒绝，避免把加速模拟当成正确超时验收。后续若需加速训练，应整体实现受控时钟/步进握手，不能只加快Arena。

## Arena可视化

运行目录中replay.json为Arena v4回放，逐帧带sentry_decision，由正式`/sentry/decision_trace`订阅得到。Arena观战页载入后显示己方哨兵、RL/保底、接管原因、离散点/隧道、攻击与采购。interfaces.jsonl保留原子观测、原始动作和裁判回执，decision_trace.json保留审计副本。

```bash
/home/chengdong/27BT-UC-simside/run_viewer.sh --port 8765
```

在RM对战页面选择“载入回放”。前端构建`npm run build`。3D渲染依赖浏览器WebGL；物理仿真和ROS验收不依赖浏览器。

## 开局人工指定己方

`own_team` 必填 `red` 或 `blue`，由操作者开局确定；不支持 auto，不使用裁判 0x0201 的机器人 ID 确认、覆盖或否决。本局参数只读，换边重启。决策和串口桥必须传同一值，仿真运行器会统一传入。

```bash
# 示例：本局己方红，两个节点使用同一个人工设置。
ros2 run ros2_libxr ros2_libxr_node --ros-args \
  -p port:=/dev/ttyACM0 -p own_team:=red
ros2 run sentry_decide sentry_decide_node --ros-args \
  -p config_file:=/home/chengdong/27BT-UC/src/sentry_decide/config/decision.yaml \
  -p data_source:=real -p own_team:=red -p profile:=0
```

己方红时敌方地面机器人 ID 为101/103/104/107，己方蓝时为1/3/4/7；前哨/RFID选边、战术点旋转和采购发送ID统一据此处理。裁判 ID 仍原样发布用于诊断；即使缺失、错误、过期，也不阻断敌我识别。血量、弹量、比赛状态及采购回执等数据依然使用原正式接口与时效检查。

模型共用 `own-side-v1` 敌我预处理：蓝方输入旋转到同一己方视角，官方攻击 ID 归一化为角色，队色不输入模型，执行时还原官方 ID。导航动作始终选现有离散点 ID，不生成任意坐标。尚无正式模型，训练保持暂停。

## 当前验收（2026-11-01）

最终代码冻结后，统一新版引擎的六洞各forward一方向通过6/6，普通ROS/PTY全链，源码清单前后一致。出洞后均到达原有离散目标，6535个20Hz物理帧；穿越8.7–11.8秒，出口误差0.72–2.26厘米。证据及六张真实Arena截图位于simside/runs/final_manual_team_v080_20261101。另有蓝方10秒完整接口诊断：186帧身份一致，重复采购只兑换一次，bad_commands=0。参见[本轮记录](collector_and_tunnels_20261101.md)。

## 验证边界

本轮验证接口传输、守卫、换边、故障接管、采购幂等与模型导出；短局对手默认静止。进入洞的矩形、收到折叠到位不等于完整穿过全部六洞。尚未证明：六洞双向完整物理通行、对抗策略优于保底、20局基线、全部奖励和正式训练。实车电控/雷达/导航/自瞄联调仍见team_handover_20261031.md。

## 证据位置

- 车端构建与8个CTest目标：`.cache/sim_interface_20261031/build.log`、`test.log`。
- 训练221项回归：`/home/chengdong/rl_workspace/sentry_rl/handoff/records/interface-v6-20261031/full-final.log`。
- 换边影子运行：simside/runs/blue_verified（YAML档位生效，110份原子输入）。
- 完整故障运行：simside/runs/acceptance；断言结果`.cache/sim_interface_20261031/fault-check.json`。
- 采购：simside/runs/purchase_verified，37份ref_tx、仅1次受理、实际弹量300→400。
- 导出与生产推理：simside/runs/deploy_contract及deploy_exit_verified，未训练的确定性网络，分别46/26份真实ROS输出；后者正常退出无异常。
- Arena前端TypeScript/Vite构建通过，只有打包体积提示。缺失2773外观采用同底盘301参考外观并显式标注，不修改碰撞/折叠参数。

历史复审中的“折叠必等25秒”不准确：折叠确认3秒、失败冷却5秒、单段导航25秒。洞center可以与折叠区中心不重合，未凭几何平均值擅改点位。

## 2026-11-01 导航分工与训练采集更新

用户最终确定起伏路段由导航代价地图禁行，决策不增加禁区、点位过滤或额外停车保护。实车要求交接导航组；仿真导航替身使用禁行地图副本。维持既有ROS目标/状态/速度接口，实际执行仍经生产串口桥和PTY。[分工契约](no_bumps_contract_20261101.md)。

过洞增加现有center途经点：入口到位→折叠确认→洞中心到位→出口到位→展开确认。中心和出口共用原25秒穿越时限；不增加自定义路径或速度协议。

训练Actor只接 `/sentry/rl/input`，原始采样通过 `/sentry/rl/decision` 返回；物理每帧真值仅通过 `/sentry/sim/training_frame` 进入奖励/终局采集器。tick0握手后才推进，按实际执行trace的obs_seq关联采样与Guard结果。停机截断不能假装裁判终局。ROS collector已实现，11项奖励仍缺、正式训练门禁未解除，PAUSE保留。
