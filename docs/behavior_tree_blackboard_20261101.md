# 行为树名称、黑板与端口（2026-11-01）

当前运行树的注册ID为 `Main`，对应 `trees/main.xml` 的 `<BehaviorTree ID="Main">`；根控制节点实例名为“哨兵决策主树”。所有控制/动作节点都有唯一中文 `name`，C++注册ID仍使用原英文名，因此既有节点类型和运行入口保持兼容。

## 数据放在哪里

每帧数据只保存在真正的 `BT::Blackboard` 中，不再在Context复制一份。`create_blackboard()`预先初始化以下强类型槽位，保证首帧前的待机日志也能读取。

| 黑板键 | C++类型 | 写入节点 | 主要读取节点 |
|---|---|---|---|
| `obs` | `Observation` | BuildObservation；SelectPhase回写阶段 | 掩码、保底、仲裁、过滤、导航、过洞 |
| `mask` | `Mask` | BuildMask | ChooseDecision、GuardDecision |
| `fallback` | `Decision` | PrepareDecision初始化，PickSupply/PickTaskPoint/PickAim逐步修改 | ChooseDecision |
| `raw` | `Decision` | ChooseDecision；Standby清空 | GuardDecision |
| `safe` | `Decision` | GuardDecision；TunnelAction清过洞请求；Standby清空 | 导航、自瞄、采购、过洞 |

配置、Ports、PlanState和受互斥锁保护的RL回调缓存继续保存在Context；执行节点的导航进度、过洞阶段和采购冷却保留为动作成员。ReactiveSequence抢占时会halt后续动作，但不会销毁节点，清理行为由原onHalted负责。BT的Parallel在当前执行器中依次推进子节点，不是新增多个决策线程。

节点用 `getInput<T>()`/`setOutput()`读写声明端口，每次tick重新读取当前值。缺失或错误类型不会悄悄回退到Context，异常仍由主节点取消导航、禁火、清零速度。

## XML里的绑定

```xml
<BuildObservation name="构建观测" obs="{obs}"/>
<BuildMask name="生成动作掩码" obs="{obs}" mask="{mask}"/>
<ChooseDecision name="仲裁RL与保底" obs="{obs}" mask="{mask}"
                fallback="{fallback}" raw="{raw}"/>
<GuardDecision name="过滤最终决策" obs="{obs}" mask="{mask}"
               raw="{raw}" safe="{safe}"/>
<TunnelAction name="执行过洞流程" obs="{obs}" safe="{safe}"/>
```

`SelectPhase.obs`、三段保底的 `fallback`、`TunnelAction.safe` 为INOUT，其余按实际依赖声明INPUT/OUTPUT。端口名不强制黑板键同名，例如 `obs="{sensed}"` 可改绑，运行代码会读取sensed。当前main.xml显式绑定所有业务端口；声明中的默认映射仅供简短子树和已有离线测试使用。

`SelectSide`只更新长期计划侧别，`IsMatchRunning`读取Ports及比赛重置记忆，二者没有虚构的每帧数据端口。`FallbackDecision`仍作为完整保底的可选节点注册，与三段保底二选一；Main继续使用原有拆分顺序。

## 编辑器节点模型

构建会从真实工厂声明自动生成节点模型，安装到：

`install/sentry_decide/share/sentry_decide/trees/nodes_model.xml`

Groot中先导入该节点模型，再打开同目录main.xml，即可查看自定义节点的端口类型、方向及说明。模型不手写，因此新增端口后重新构建就同步更新。需要单独导出时：

```bash
source /home/chengdong/27BT-UC/install/setup.bash
ros2 run sentry_decide sentry_decide_bt_models /tmp/sentry_nodes_model.xml
```

这只是节点类型模型，不包含实时黑板值；本轮没有新增Groot网络监控服务。实时决策仍通过原decision_trace/Arena显示。

## 保持的契约和验证

比赛门控、阶段/侧别选择、掩码、保底/RL仲裁、Guard和执行顺序沿用原逻辑。人工own_team、v6-103、own-side-v1、13整数动作、ROS话题、串口封装、25秒中心+出口预算不变。ChooseDecision用其输入观测的seq检查RL时效，生产BuildObservation产生的seq与Context帧计数相同。

车端4包构建无警告，9/9测试通过；新增测试验证显式重映射的数据流、缺失/错误类型拒绝、运行中动作读取新决策、过洞INOUT回写、未建首帧时待机清空以及中文名字/编辑器端口元数据。证据 `.cache/blackboard_20261101/build.log`、`test.log`、`test-result.log`。

main/头文件变化后训练native已重建并校验来源，238/238回归通过。记录 `/home/chengdong/rl_workspace/sentry_rl/handoff/records/blackboard-20261101/RESULT.md`。训练PAUSE、ready=false、argv=[]保持；未修改训练算法、奖励、引擎、地图或导航分工。

黑板新版正式ROS/PTY物理回归同样六洞6/6通过，验收进程退出0，运行前后来源清单一致。证据 `/home/chengdong/27BT-UC-simside/runs/blackboard_v080_20261101/`：6522个20Hz物理帧；3067份完整decision_trace与3067份DecisionInput均为103维且序号一致；入口→中心→出口、折叠/展开回执及出洞后原目标全部通过。穿越8.7–11.8秒、出口误差0.86–2.25厘米、bad_commands=0。范围为既有静态目标、红方六洞各forward一方向，不扩大为双向、实车或整局战术验收。

用户同期提供的外部审查报告已逐项只读核实，结论在[审查复核表](review_triage_20261101.md)。本次黑板改造没有顺带关闭折叠反馈、允许过期比赛状态、改串口写入策略或改变其他已定行为。
