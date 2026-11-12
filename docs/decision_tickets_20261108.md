# 决策系统任务索引（2026-11-08）

GitHub为任务跟踪入口。第1票真实来源与链路尚未验收，保持打开，待用户下周与接口组联调后确认。软件测试、模型审查或接收分支存在均不能代替联调成功。按用户要求，任务改按与该联调的解耦程度排程，详见[独立工作与验收边界](independent_work_plan_20261108.md)。

| 原票号 | GitHub任务 | 阻塞 |
|---|---|---|
| 01 | [[01] 接通必要官方输入并核对实际来源](https://github.com/Napolon711/27BT_UC/issues/1) | 无 |
| 02 | [[02] 完善配置点用途与区域限制](https://github.com/Napolon711/27BT_UC/issues/2) | 无 |
| 03 | [[03] 预重构：统一官方指令合并与防重](https://github.com/Napolon711/27BT_UC/issues/3) | 无 |
| 04 | [[04] 设计：冻结新版观测、动作及上下文契约](https://github.com/Napolon711/27BT_UC/issues/4) | #2；输入接收软件已有，真实来源待验 |
| 05 | [[05] 设计：收敛前哨、回血及姿态策略](https://github.com/Napolon711/27BT_UC/issues/5) | #2；输入接收软件已有，真实来源待验 |
| 06 | [[06] 落实指定目标与Q91逐目标禁火](https://github.com/Napolon711/27BT_UC/issues/6) | #4；外部自瞄行为待联调 |
| 07 | [[07] 落实固定开局及首次毁站放行](https://github.com/Napolon711/27BT_UC/issues/7) | #2, #6 |
| 08 | [[08] 实现前哨四态联合决策与生命周期](https://github.com/Napolon711/27BT_UC/issues/8) | #5 |
| 09 | [[09] 实现回家与9号前哨回血选择](https://github.com/Napolon711/27BT_UC/issues/9) | #5 |
| 10 | [[10] 实现官方资格驱动的复活闭环](https://github.com/Napolon711/27BT_UC/issues/10) | #3；资格接收软件已有，实际请求与结果待联调 |
| 11 | [[11] 实现主动姿态切换与强化](https://github.com/Napolon711/27BT_UC/issues/11) | #3, #5 |
| 12 | [[12] 扩展新版契约并贯通最小推理链路](https://github.com/Napolon711/27BT_UC/issues/12) | #4 |
| 13 | [[13] 实现完整路线候选与树执行](https://github.com/Napolon711/27BT_UC/issues/13) | #12 |
| 14 | [[14] 实现全半档独立推理与唯一来源仲裁](https://github.com/Napolon711/27BT_UC/issues/14) | #7, #12 |
| 15 | [[15] 实现输出验收、恢复排程与计划交接](https://github.com/Napolon711/27BT_UC/issues/15) | #13, #14 |
| 16 | [[16] 实现完整RL与半RL协同生命周期](https://github.com/Napolon711/27BT_UC/issues/16) | #8, #15 |
| 17 | [[17] 迁移训练侧策略与预处理](https://github.com/Napolon711/27BT_UC/issues/17) | #9, #10, #11, #16 |
| 18 | [[18] 迁移生产采集与执行归因](https://github.com/Napolon711/27BT_UC/issues/18) | #17 |
| 19 | [[19] 迁移导出与部署契约校验](https://github.com/Napolon711/27BT_UC/issues/19) | #17, #18 |
| 20 | [[20] 落实协同奖励归因及训练前评估](https://github.com/Napolon711/27BT_UC/issues/20) | #16, #18 |
| 21 | [[21] 删除旧RL契约入口](https://github.com/Napolon711/27BT_UC/issues/21) | #19 |
| 22 | [[22] 完成真实接口联合验收与逐项覆盖报告](https://github.com/Napolon711/27BT_UC/issues/22) | #1, #20, #21 |

全部任务带ready-for-agent标签；标签不代表阻塞已解除。训练侧任务遵守训练仓的负责人权限，不能据此自动修改或启动训练。

原生阻塞关系由原34条调整为31条：移除#1对#4/#5/#6/#10的软件排程阻塞，将#1的真实联调明确设为#22的验收阻塞。接收软件与输入定义可供后续开发采用，不代表真实发布者、转发、执行或效果已获验收。所有Issue正文保留可读依赖。
