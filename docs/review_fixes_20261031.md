# 复审修复：模型输入来源和目标过滤

## 范围

处理复审A/B/C/D与已确认的低优先级残留。保持正式训练暂停和现有cmd_vel断流全自由度停车语义。物理引擎、规则、地图和各组固件没有改动。

## A：防止训练与部署视角错位

生产输入继续从DecisionInput原子消息进入，执行车端共用canonical_observation。旧诊断ArenaTruthAdapter的位置与生产canonical位置存在X镜像差异，不是简单整体180度；其直接核心采集继续只允许诊断。

新CanonicalBatch只从InputPacket的线路快照构造。需要张量时重新运行共用预处理，不能以packet.canonical或一个手工own-side标签作为依据。归一化统计标记生产/诊断来源，禁止混用。NormalizedBatch保存采样时的冻结统计；PPO验证统计未变化及契约指纹，拒绝把普通张量作为生产输入。

checkpoint格式升级为3，保存来源缓冲、预处理指纹及归一化摘要，恢复时核对；失败更新后的同一实例仍可恢复完整检查点。模型导出要求模型与统计都具备生产入口来源，至少完成一次生产接口PPO更新，并绑定该更新使用的统计；更新失败或更新后单独修改统计不能导出。普通tensor诊断、旧checkpoint、未知来源不再能直接导出部署bundle。车端加载同时校验input_provenance、正数normalization_count、完整更新次数与mean/std/clip摘要。

预处理指纹同时绑定policy_contract.py源码与observation_schema.json。有效地面数据仍用own-side-v1数学约定，旧导出物缺少新来源信息需重新验证并导出。源码实现或特征表变更也会失配。

这是防止正常工程流程误用的检查，不是防恶意Python代码篡改或证明模型策略质量。模型来源元数据不代表训练已经完成、奖励已齐或适合上车。正式ROS PPO采集器仍待补齐。

## B：空中目标不拖垮有效地面输入

生产自瞄入口按开局人工指定己方只保留敌方地面1/3/4/7号，压紧跟踪槽位并更新count。核心组装、机器人白名单和目标选择共用敌我判定，空中/己方ID不能成为攻击目标。未配置 own_team=red/blue 时拒绝启动；裁判ID不用于身份确认。

共用Python预处理也提供防御性过滤：只忽略已确认敌方空中6号，保留同包地面跟踪；观测和目标掩码同时清理。未知或己方tracked ID仍拒绝，不能把协议错误悄悄改成有效数据。调用前的原始ROS数据保持不变。

## C/D：路径和隧道词表

训练侧共享契约支持SENTRY_POLICY_CONTRACT指定文件、SENTRY_DECISION_ROOT指定车端源码根目录，之后使用仓库相对位置与ament安装定位；显式错误路径报错，不静默回退到别的契约。

掩码解析检查线路整数范围与结构，不再把隧道数量写死为6。具体合法ID由模型Vocabulary与配置产生的掩码核对；新增第7条洞可以使用，未知ID仍拒绝。

## 低优先级残留

无效/非有限位姿不再用于选点距离。桥在己方身份未知时保留未知的己/敌前哨字段，不套蓝方摘要。清理没有消费者的allowed_ops、tx_seq_、空块及当前代码中旧发布频率/维度注释。

## 验证

- 车端sentry_decide与ros2_libxr构建通过，无编译警告；8个CTest目标全部通过，其中核心43项、配置14项、隧道11项、推理契约7项。包含真实ROS节点、Ports和虚拟串口生产桥。证据：`.cache/review_fixes_20261031/build.log`、`test-final.log`、`test-result-final.log`。
- 训练native桥由真实源文件重建，verify_sources通过；全量230项回归通过。证据：`/home/chengdong/rl_workspace/sentry_rl/handoff/records/review-fixes-20261031/build-final.log`、`full-final.log`。
- 首轮失败保留：车端1项旧用例要求无定位仍选点，训练5项旧夹具身份未知却要求攻击。已按当前语义修正测试，未放松生产守卫。
- Arena两侧各28秒完整接口保底复验，2773折叠麦轮，未载模型或测试RL；运动/折叠/裁判经PTY生产桥。穿越三个洞轴断面并在出口展开，折叠后穿越至展开分别8.2秒/8.6秒，出口误差6.36cm/6.30cm。`simside/runs/review_fixes_red_20261031`、`review_fixes_blue_20261031`保存物理回放、原子输入和串口统计，bad_commands均为0。仅覆盖两侧公路隧道该方向，未扩大为全部六洞验收。
- 红侧首次回放检查误报：物理24.85秒全展开，同张5Hz回放仍携带旧trace；下一张25.05秒已有region=2且tunnel=-1。完整20Hz决策记录显示先清锁、下一tick更新观测区域。检查器改为在生成配置的fold_stale_ms（本次1秒）内要求完成反馈，保留原物理判据；缺失或超时仍失败，3项回归通过。输出feedback_delay_s是回放采样差，不能当精确链路延迟。
- 保持PAUSE存在、ready=false、argv=[]；train.service为inactive/MainPID0。测试中的短PPO更新只验证接口和恢复，不是正式训练，无正式模型产出。

当前接入方法见[RL契约](rl_runtime_contract.md)。本轮前的备份为`.cache/review_fixes_20261031/before.tar.gz`；原训练保护清单仍是10月28日基线，没有把既有漂移批量刷新成已验收状态。
