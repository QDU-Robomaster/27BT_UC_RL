# 业务点到位与本地购弹

2026-11-26，用户明确：补给区只有一个离散点，可用对应导航成功判断到位；同样适用于前哨、基地等业务点。本轮按此语义实现，桥和A/B/C未改。

决策Context维护自己当前提交的终点及完整途经点，读取现有带代次过滤的Ports导航结果。只有当前路线成功才记录该具体点已到位；新目标/不同路线由既有Ports切到RUNNING，取消和新局清空。人工接管使原成功失效：同一路线去重后残留的旧Success不能恢复资格，须再观察到RUNNING→Success或提交不同的新路线。普通决策树重建保留当前到位关联，与在途任务归长期Ports持有一致。

到位事实对具体点统一记录，包括100补给点、201/203前哨增益点、205/207堡垒增益点、210/212基地增益点。到位不自动等于所有业务许可。当前本地购弹允许100、己方基地增益点210，以及己方完全控制（控制码0）的201/203；普通前哨攻击点109/114不作为增益点。没有因“同为outpost/defend zone”扩大站点资格。其余点到位可供相应业务使用，不自动开放本地购弹。

本地购弹继续核对存活、比赛有效、金币、队伍额度、占槽及累计uint16容量。A接收端检查和HRL原子包`legality.local_ammo_available`使用同一个判定函数。`a_ready/local_ammo_eligibility_known`随必需观测有效而成立；未到位是已知不满足资格，不再被误写成整个动作合同不可获得。RFID特征仍保持UNAVAILABLE，没有把本地到位推导伪装成外部RFID观测，也没有增加模型特征。

代码：`business_arrival.hpp`、决策Context/BT提交和`main.cpp`合法性元数据。测试覆盖所有业务点的RUNNING/成功/取消语义、前哨完全控制与临时控制、攻击点排除、人工接管旧Success隔离；ROS集成验证导航至100成功后生产包购弹许可从false变true。固定开局路线门禁仍未完成，本轮不启动训练。

保护范围按本轮前既有62文件快照核对；已有工作区其他未提交变化不归本轮。构建/CTest日志位于`/tmp/business-arrival-build.log`、`/tmp/business-arrival-ctest.log`。

最终构建成功、全量CTest 16/16通过，62个受保护文件无变化。使用用户级deepseek-collaboration技能，在`/home/chengdong/deepseek-harness`以`timeout 60s pnpm dsh --profile headless`完成仅该头文件的只读核对，退出0；其报告确认初版结构包含当前成功、clear和具体点资格分离，但未验证调用路径。随后人工接管旧Success防护由Codex补充并用测试验收；不把该窄范围报告宣称最终完整审查。日志`/tmp/business-arrival-review.log`，无委派文件修改或训练。
