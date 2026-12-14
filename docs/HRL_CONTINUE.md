# HRL 持续实施交接入口

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

> **私有仓库 `QDU-Robomaster/bsp-linux-autoaim` 使用边界（所有者 2026-12-05 定）**：自瞄仓库 `QDU-Robomaster/bsp-linux-autoaim` 为**私有上游仓库，严格只读**——严禁修改上游仓库内的任何内容，严禁向其提交、推送或上传任何东西，也不得将其私有代码或衍生内容上传至任何 GitHub 或公开位置；只允许在本地副本修改，绝不上传。本文档中涉及自瞄的任何需求、设计或联调步骤均受此边界约束。

更新日期：2026-12-06。本文为工作区交接入口与既有测试证据索引。**当前最新系统设计与电控接口要求以 [敌方位置估计、RL 观测升级与云台粗指向预瞄设计方案](gimbal_cue_and_track_estimator_design_20261206.md) 及 [电控接口与配合清单](ec_interface_requirements_20261206.md) 为唯一准绳。** 下方保留 2026-11-26 真实物理诊断与证据索引（`evidence/hrl_first_episode_20261126/*`）；遇任何旧版规则描述（如旧 105 槽封锁、固定开局仅事件退出或途中禁火）均以下述 2026-12-06 方案为准。

## 目标、授权与边界

用户要求持续实施到首局真实训练和学习更新完成，有问题汇报，不扩展为多种子正式训练。只保留完整HRL，不恢复保底、半RL或旧六头策略。工作区原本已有大量未提交改动，不能reset或把整个工作树变化归于本次工作。

桥、A/B/C及接口、树和运行配置原则上受保护。用户随后明确批准唯一B例外：保留最少过洞数优先，在同洞数合法候选中按当前位置到洞中心距离选择；完成第一洞后按新位置重新选第二洞。不随机，不重排洞表，不扩展导航action。用户确认决策开局先发136，确认本次到达成功后再发153。桥、A/C没有新修改授权。不要把本例外扩大为可任意修B。

主仓：`/home/chengdong/27BT-UC`。
训练仓：`/home/chengdong/rl_workspace/sentry_rl`。
仿真：`/home/chengdong/rl_workspace/arena1_sim`、`/home/chengdong/27BT-UC-simside`。
Python：`/home/chengdong/rl_workspace/.venv/bin/python`（已有torch2.7.1+cu128）；ROS Jazzy。未安装新依赖。

## 已实现及证据范围

1. 生产决策现行源码为 18 个 `int32` 完整联合动作，当前正按 [RL I/O Contract v2](rl_io_contract.md) 与 [总设计方案](gimbal_cue_and_track_estimator_design_20261206.md) 从历史 `v10-105` 升级（新增敌友 `NaN` 三段卡尔曼轨迹、17mm 热量直接解封、Goal 完成立即重选、以及 `GimbalCueSolver` 云台预瞄）。不得用仿真隐藏真值旁路策略输入。
2. `business_arrival.hpp`：当前目标导航成功推导具体业务点到位，隔离旧回执、人工接管与新局；到位不等于所有业务资格成立，前哨采购仍需完全控制。
3. `fixed_opening.hpp` 与 `main/BT` 接线：136 本次成功后 153；人工成功不推进；新局重置，普通树重建保留。2026-12-06 已定升级方案（待源码实施）：毁站退出新增 `outpost_enemy_hp > 0 → 0` 防假零下降沿兜底；前往 `153` 及恢复途中非过洞/非折叠段由决策下发 `(0,0,true,true)` 允许自瞄遇敌自卫，到 `153` 切 `(2,1,true,false)` 并同步发前哨预瞄角。**既有两段导航、C 意图与资源恢复物理验证基线仍待按新版继续深化，** `fixed_route_verified` 待实测后置真。
4. B的`navigation_core.cpp::select_next_tunnel`反向BFS筛选最少洞数候选，以当前位置到洞中心距离决胜；PrepareTunnel使用有效pose_field，当前洞锁定，CompleteTunnel清状态后下洞重选。未改接口/坐标/配置。测试含中心vs入口距离、配置顺序、合法候选及真实执行树两洞间改位置重选。
5. 训练仓新增`sentry_rl/hrl/{contracts,models,policy,learner,reward,trajectory,checkpoint}.py`：独立float64 Manager/Worker、条件动作概率重算、GAE/PPO、正式胜负+势差奖励、逐物理tick真实动作归账、终局和批次truncate/bootstrap、成对导出及受限checkpoint保存。**尚无完整采集器、真实更新入口或恢复验证。** checkpoint的“已验证环境快照”目前只是调用前置要求，不能因能保存文件而宣称环境可恢复。

验证：主仓CTest **16/16通过**，日志[导航回归](evidence/hrl_first_episode_20261126/navigation_ctest.log)、[构建](evidence/hrl_first_episode_20261126/navigation_build.log)。包含红蓝生产决策节点普通action桩的136→153验证；不等于物理ROS/PTY开局验收。一次未source环境失败、一次-j4下五帧窗口未齐；加载已有setup后完整-j2通过，未放宽精度/断流门限。

训练基础测试本次重跑**13/13通过**（[日志](evidence/hrl_first_episode_20261126/training_primitives.log)）；含合成更新、导出、概率/梯度、奖励审计及截断。**合成更新不是首局真实训练。** DeepSeek两次90秒限定账本/选洞复核超时，无完成报告，不计为独立审查通过。

## 当前运行状态与禁止误判

没有启动真实HRL训练，没有真实首局结果或学习更新，不存在可交付的已训练新模型。训练PAUSE、旧ready=false/argv空和原监督器未改。本轮测试进程已结束，没有需要继续等待的训练任务；接手时仍需重新检查进程状态。不要启动旧`run_interface_sim.py`当作新训练：其旧profile/动作格式和当前合同不符。

现有`tools/executor_sim/adapter.py`能启动真实桥/A/B/C（不含决策），Nav2替身驱动生产B。当前敌方idle和单本车链不能冒充既定双方策略组合训练。`training_feedback.py`目前没有逐tick决策屏障、暂停/恢复协议；不能按ROS到达时间或舍入比赛时间猜seq对应物理tick。

## 下一步，按依赖推进

1. 固定开局资源恢复与交战代码已接入，接下来进行物理验收，不能仅凭action桩通过声称开局闭环完成。恢复阈值与候选见下方最新记录。
2. 红蓝真实ROS/PTY验证136→own_near→153、实际中心/出口、折叠/展开及模式反馈，核对定位与点表同一decision坐标系。失败先定位，不扩大执行器修改授权。
3. 设计并实现可暂停headless采集链，保留部署A/B/C观测边界；真值只进入奖励账本。证明seq→物理tick精确对应，双方其他机器人采用已定策略池；禁止真值旁路与idle敌方替代。
4. 自然完整420秒/真实终局的非学习预验收，验证权威赛果、两侧控制势差、漏帧拒绝、采样前回报与每层动作回报对账。不能调用finish伪造终局。
5. 32768真实Worker动作/批，冻结两层策略；达到量后各环境在下个Manager重评边界采样前停住，终局pending_reset，封账保留bootstrap。完整环境快照/恢复、RNG和collector状态验证后才保存可恢复断点。不要默默缩批来满足“首局”。
6. seed101限定开发运行，记录首局真实轨迹、权威结果、两层样本数、参数前后hash/有限性、更新统计、成对模型及恢复证据。无多种子正式训练授权。任务未完成前保持目标active。

## 可复现命令

主仓：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
cmake --build build/sentry_decide -j 4
ctest --test-dir build/sentry_decide --output-on-failure -j 2
```

训练仓（cwd必须是训练仓）：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 /home/chengdong/rl_workspace/.venv/bin/python -m pytest tests/hrl/test_primitives.py -q
```

关闭pytest第三方插件自动加载是避免无关ROS launch_testing缺lark；没有安装依赖或降低算法断言。

设计依据：[总设计方案](gimbal_cue_and_track_estimator_design_20261206.md)、[电控配合清单](ec_interface_requirements_20261206.md)、[RL I/O Contract v2](rl_io_contract.md)、[训练实施规格](rl_training_implementation_spec.md)、[HRL设计](hrl_implementation_design.md)、[奖励](rl_reward_design.md)。遇任何历史叙述冲突，均以 2026-12-06 总方案与用户最新授权为准。

## 最近一次交战接入记录

生产 `run_fixed_opening`在导航推进后调用 `submit_fixed_opening_aim`。仅本次153导航成功后、敌方前哨已知存活且控制码2时指定 `(type=2,id=1)`，开火同时要求共享build_mask.allow_fire且非洞中；不自由开火。到位前/未知/己方控制发规范无目标禁火意图；人工阶段不发新意图。首次明确毁站放行自由阶段时仅撤一次开局意图，不持续覆盖RL。固定开局保持外部动作，不伪造RL样本。

完整CTest16/16：[日志](evidence/hrl_first_episode_20261126/opening_aim_ctest.log)。随后新增红蓝生产节点C攻击/控制变化断言，定向测试通过：[日志](evidence/hrl_first_episode_20261126/opening_aim_ros.log)。初次回归暴露单测未填有效pose以及旧断言把C未回执重传当新策略动作，修正测试初始化与请求ID断言；未改C合同。**此为ROS action桩测试，非物理摧毁验收。**

本次DeepSeek交战限定复核命令`timeout 60s pnpm dsh --profile headless ...`（cwd `/home/chengdong/deepseek-harness`）退出124，仅启动行，无完成结论；不计为独立复核通过。原日志`/tmp/hrl-first-episode/opening-aim-review.log`。

## 最近一次固定开局恢复接入（实现已写，物理效果未验收）

新增 `src/sentry_decide/src/fixed_opening.cpp`，仅在首次明确毁站前由main开局回调调用。沿用cfg既定阈值：HP<30%或弹<50触发；HP>=60%且弹>=150解除。只需回血、弹已满足解除线时，在100与控制已知且为0的201/203之间比较配置路线估算长度；需要免费弹时只用100。距离按B同样的最少洞数/最近中心选择，累计当前位置→入口→中心→出口→最终点，非Nav2绕障实际路径长度。不用前哨HP=0推断控制，不从未知资源解除恢复，不以到点判定回血完成。

恢复目的地在仍合法可达时保持，丢完全控制/新增补弹需求时重选；无可达目的地时不伪造可用点，暂停新导航并撤开局火力。恢复结束且位于own_low时重新走136→153；其他区域保留已完成的近洞事实。新局清恢复状态，人工任务不被开局抢占，自由阶段完全交给HRL。未增加自动花钱买血/买弹或姿态策略，未改桥/A/B/C。本次CMake仅增加决策源文件和复用既有导航纯函数的链接依赖。

资源状态单测覆盖：两侧前哨选择、控制丢失、低弹回家、真实HP/弹解除、未知资源拒绝、不可达恢复和恢复成功不能冒充136成功。初次构建因测试对C数组使用整体赋值失败，修为逐元素；当时shell未使用构建成功门控导致旧测试执行，与后续测试日志重叠，`opening_recovery_ctest.log`不作验收证据。后续构建成功后，确认两个测试句柄均退出，再独立运行完整CTest：[干净日志](evidence/hrl_first_episode_20261126/opening_recovery_ctest_clean.log)。完整干净回归16/16通过；红蓝生产节点低血抢占/HP未够保持/回读到线恢复的新增定向测试已通过，句柄4588退出0，[日志](evidence/hrl_first_episode_20261126/opening_recovery_ros.log)。没有仍需等待的恢复测试进程。

## 进行中：红方真实物理开局诊断

新增仅仿真侧adapter `--decision`选项：桥+B独立进程，加生产统一决策/A/C进程；禁止和probe并用，避免重复A/C。生产源码未因此修改。cmake install已同步当前编译产物。运行命令（cwd `/home/chengdong/27BT-UC-simside`）：`bash tools/executor_sim/run.sh --decision --team red --output /home/chengdong/27BT-UC-simside/runs/fixed_opening_red_20261126_01 --domain 181 --seconds 120 --duration 420 --seed 101`。工具句柄46829；stdout `/tmp/hrl-first-episode/opening-physics-red.log`。这是自然出生、全420秒赛规的120秒物理诊断，无RL模型/采集更新；敌方idle，不可算训练。应先检查句柄及输出，不能只因文件存在判断运行成功或重新启动。待核验136→own_near→153实际轨迹、折叠、C与source_manifest。

物理首跑46829已退出0，120秒实际完成136→own_near入口/中心/出口→153；但敌方前哨控制码未映射（fixture默认0），C正确未开火，因此不是完整开局验收通过。仿真侧lower_machine.py新增官方阵地control/controller到0/1/2映射与真实outpost_destroyed事件到latest_event映射（不凭HP=0造事件），协议离线6/6通过。未改桥/A/C。纠正后红方句柄26594，目录simside/runs/fixed_opening_red_20261126_02，domain182；蓝方句柄65811，目录simside/runs/fixed_opening_blue_20261126_01，domain183。均seed101、120秒诊断、原420秒赛规、无RL无学习；运行中不得修改adapter、lower_machine、导航源或配置，以免source_manifest失效。

物理红02/蓝01句柄26594/65811均退出0，路线与C指定开火成立但前哨无掉血。仿真自瞄替身缺pitch，补用sdk.aim_at/aim_pitch后红03/蓝02句柄70487/77839仍退出0但无命中（168次shot/impact、无outpost_hit）。继续定位到：替身把裁判HP结构当装甲观测，缺armor_plates/kind，SDK按错误瞄准高度射击。改为公共obs.outposts的实际装甲几何，非引擎隐藏真值，未改变生产C。新增engine_event诊断日志。当前红04句柄81340（domain186，目录simside/runs/fixed_opening_red_20261126_04），蓝03句柄12349（domain187，目录simside/runs/fixed_opening_blue_20261126_03），均120秒seed101，无RL无更新。仍待完成和核验，不能因发火命令或shot事件即宣称摧毁。新审计工具`tools/verify_fixed_opening_physics.py RUN_DIR`要求完成状态、连续物理帧、实际折叠通过中心、四段导航、权威摧毁/事件映射和随后自由阶段理由同时成立；不是训练验收。

红04/蓝03运行中已真实摧毁：红方60.666666667s、tick1213摧毁blue前哨，蓝方61.716666667s、tick1234摧毁red前哨；均出现权威outpost_destroyed并映射[2,111/11,0]。决策随后rl_reason=missing_or_stale（无模型，正确停止开局且不替代RL），已观察到建筑重建至500HP后仍不重回固定开局。不能将后续500HP误判为未摧毁。待原120秒进程结束及source_manifest/完整审计。

## 已完成：正常开局红蓝物理路径与自然毁站

红04句柄81340、蓝03句柄12349均退出0。每侧2400连续50ms物理帧，120秒自然诊断，无RL无学习、敌方idle。`tools/verify_fixed_opening_physics.py RUN_DIR`两侧均退出0：实际136距离约2.56cm、折叠状态洞中心约2.10cm、出口约1.60cm、153约7.1cm；四段Nav2替身目标均真实succeeded。原始manifest当前逐文件仍一致（source_mismatch空）。红60.666666667s、蓝61.716666667s权威outpost_destroyed，前哨HP1000→0，真实事件通过lower→PTY→桥→A→决策，随后missing_or_stale（没有模型，不产生替代动作）；建筑重建至500HP不重置首次毁站事实。

持久审计：[红方](evidence/hrl_first_episode_20261126/red04_physics_audit.json)、[蓝方](evidence/hrl_first_episode_20261126/blue03_physics_audit.json)。完整原始events、decision_trace、source_manifest和进程日志位于上述simside/runs目录。仅正常开局通过；**低血/低弹物理恢复、人工接管/失效边界、完整420秒对局、策略组合采集和学习更新仍未完成**。不等于实车/真实Nav2验证。fixed_route_verified生产字段仍false，不因一个场景成功就放宽全流程验证。

仿真接线补充的字段仅为公开裁判控制与真实毁站事件；自瞄替身使用公共obs.outposts装甲几何和SDK弹道，不给策略额外真值。其余fixture_only仍需逐项审计，不能将本诊断适配器直接用作训练观测。下一步优先解决低血恢复物理场景及采集的真实时钟/边界，避免把正常开局通过当完整开训资格。

## 低弹恢复首跑结果与导航替身根因（2026-11-26晚）

红14345/蓝79701均退出但不可用：红在约47秒被适配器自判`physics cannot keep realtime; run invalid`（status.json记录error，events仅935帧）；蓝跑满2400帧120秒但机器人卡死在出生点旁（蓝arena (26.64,8.80)，红镜像 (1.36,6.20)），全程无ammo_delivered、只有revision1单点目标[2.61,1.52]。B合同未违规：goal一直running，替身从不终止，生产B无法报失败。

根因（两跑相同，已用引擎离线复现确证）：Nav2替身`navigation.py`每拍全量重规划且无迟滞。恢复选100后出生点距SDK图顶点(26.94,8.75)约0.3m，恰在`remaining_route`的.3m"已到达即跳过"判定环上：环内东顶点被跳过、路径翻转到西线(24.24,8.75)产生纯-x指令；退回环外又翻回东线+x。实测x=26.64/26.65两侧首航点分别为(26.94,8.75)/(24.24,8.75)，指令(-0.743,-0.015)与(+0.154,-0.025)即两路线速度/2.5换算，反向对抗致永久原地振荡。东走廊几何：blue_base_pedestal平台(x∈[24.65,26.52],y∈[6.70,8.31])膨胀0.36后挡住对角视线，两条绕行代价接近是双稳态前提。红方另因与蓝方+他人策略验证系列并发致实时饥饿；两诊断必须串行且避开其他仿真负载。

修复（仅仿真侧`tools/executor_sim/navigation.py`，非保护模块，类文档本就承诺goal拥有其路线）：非直线分支路线按goal_key锁定，航点推进阈值0.25m（低于SDK的.3m跳过语义），仅当锁定路线下一腿被bumps封死或goal变更才重规划；出口连接段成功时同步记录锁定键。离线复现脚本曾因未注入`navigation.sdk`与lineup出生位偏差误报state=3，真实栈无此路径。生产桥/A/B/C、decision源码与配置零改动。

补给节奏确证：引擎`rulebook_2027.sentry.supply_grant`为每60秒100发（accumulates），初始40发时t≈60s只到140(<150解除线)、t≈120s达240。**120秒窗口物理上不可能看到恢复解除，与导航无关**；重跑改为--seconds 240覆盖100→两笔补给→解除→136→洞→153→开火。下一节记录重跑句柄。

## 红方_02重跑结果与第二层根因（2026-11-26深夜）

红_02（exec_225f0e0b）退出0、2400+帧240秒完整，未触发实时守卫，证明240秒墙钟在当前负载下可行；但机器人0.8秒即冻结在arena(1.512,6.650)直至终局，仍无补给、无后续导航。深化定位（引擎离线复现+源码核实）：

1. 引擎`physics.rs`对`arena.forbidden`区做硬约束：非空中机器人中心落入即被拉回`last`合法位并清零速度——这就是速度精确为0的"隐形墙"。相关禁区：base(无主,红(1.461,6.65,1.9×1.7)/蓝(24.639,6.65))、supply(队主,红(0,11.83,3.51×3.17)/蓝(24.49,0))、assembly、dart_station。红100在arena(2.61,13.48)位于己方supply区内合法，但出生点北向必经base禁区西缘。
2. 首版锁存修复有bug：`navigation.py`原实现每拍在检查前无条件`self.plan_arena=[start,goal]`（旧代码每拍重规划故无害）。锁存逻辑误把该直连双点当合法锁存计划保留——首拍西线绕行(1.061,6.25)→(1.061,8.75)正确，第二拍被直连[出生点,100]覆盖，机器人直插base禁区被引擎冻结。SDK图本身含base禁区墙（sdk.py:549），规划器输出一直正确，问题只在控制器计划管理。
3. 修正：直线走廊腿才种[start,goal]，其余goal变更即清空计划交由重规划；锁存/推进/失效重规划逻辑不变。修正后离线验证红蓝均4.9秒真实到达100（距目标5.8cm,state=2），路径走西侧通道绕开base禁区。生产桥/A/B/C与decision零改动；两处修改均在仿真侧navigation.py。

## 正在运行：正常开局回归+低弹重跑计划（2026-11-26 23:35起）

修复后先跑正常开局回归红_05（exec_f69cbf2a，domain191，120秒，seed101，无场景），验证隧道/开火路径未被navigation.py改动破坏，用tools/verify_fixed_opening_physics.py审计。通过后串行跑低弹恢复：红_03、蓝_03（各240秒，domain192/193，场景仅本车弹40）。红_02目录保留作冻结证据。无RL、无训练更新。
