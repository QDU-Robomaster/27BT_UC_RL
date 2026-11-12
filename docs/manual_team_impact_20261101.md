> 当前坐标契约为v8-103/referee-to-own-v3，见[固定裁判坐标与出生点NAV](referee_nav_frames_20261101.md)。下方旧版结果和坐标描述按当时版本保留。

# 人工红蓝确认改动影响复核（2026-11-01）

未发现生产敌我过滤、蓝侧几何旋转、前哨/RFID选边或采购发送者的功能回归。人工 own_team 必须在决策与串口桥两端一致，参数本局只读；裁判 robot_id 不再核实或否决人工队色。血量、比赛状态、裁判摘要等真实数据的时效检查保持。

本次修复了两个遗留适配问题：

- simside/tools/check_interface_run.py 的 --faults 仍要求已移除的 identity_unknown，34秒蓝方故障运行被旧脚本误判失败。现在验证人工队色已知且全程固定，可用 --own-team 明确核对，并要求 referee_stale 时停车、禁火、停采购。
- iface_dataflow.md、code_map.md 中的雷达己方 faction、蓝方敌人 ID、referee_field/nav_to_field 说明已同步；未改生产源码和模型契约。

验证结果：

- 蓝方故障运行：621份DecisionInput全程faction=2，RL断流/非法点/定位断流/雷达降级/裁判断流/底盘反馈断流均完成；79帧referee_stale全部停车禁火停采购。fault-check-before.log保留旧断言失败，fault-check-after.log为修复后通过。
- 反向检查：用错误的 --own-team red 检查蓝方记录被拒绝；临时副本中单帧改队色也被拒绝，原始数据不变。
- 已有蓝方采购回放复核：186份输入，重复指令只受理一次，bad_commands=0。
- 模拟侧38项回归通过。车端和训练生产源码未改，native verify_sources通过；未重复无变化的8项车端及238项训练全量。
- 新版人工蓝方ROS RL诊断：160个连续物理帧、35个随机未训练采样、32个执行片段；closed=true、failed=false。墙钟截止有1个未解边界，11项权威奖励仍缺，training_ready=false，拒绝正式PPO。证据为训练仓handoff/records/manual-team-impact-20261101/。
- 最终人工队色六洞证据仍为simside/runs/final_manual_team_v080_20261101，6/6单向静态用例通过；本轮前后逐文件复核，唯一差异是离线验收脚本check_interface_run.py，六洞运行器、导航、引擎、规则、配置与两个生产可执行文件全部相同。source-audit.json记录精确摘要，不伪称旧完整清单仍逐字相同。

保留唯一引擎/home/chengdong/rl_workspace/arena1_sim（上游v0.8.0-beta.2）。旧独立引擎此前已清理；用户数据/脏文件备份及六洞证据原样保留。训练PAUSE、ready=false、argv=[]保持，训练服务inactive/MainPID0。本次无正式训练、模型或检查点。

源码types.hpp中仍有一条描述fresh referee identity的旧注释；实现已按人工配置工作，当前不为这条非执行文字改动共享头及native来源指纹。
