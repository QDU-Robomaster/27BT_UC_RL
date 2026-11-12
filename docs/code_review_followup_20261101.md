# 代码审查跟进（2026-11-01）

本轮先处理审查报告中的两个上车阻塞项：

- `src/sentry_decide/config/decision.yaml` 的实车默认 `caps.has_fold` 改为 `false`。折叠反馈闭环未接入时，决策层不会把跨区域点当成可执行过洞点，也不会因未知折叠状态误放行开火。
- `RosPorts::configure_navigation_frame()` 在 `nav_to_field.enabled=false` 时输出 STOP 级错误。未标定定位变换仍保持停车保护，但不再静默空转。

仿真入口 `run_interface_sim.py` 和 `run_tunnel_suite.py` 在隔离配置中显式设置 `has_fold=true`，因为仿真会通过 ROS/PTY 提供真实折叠状态；实车配置不会继承这个覆盖。

验证：车端构建通过，9 个测试无失败；simside 38 项回归通过；S1 改动后的 own-road tunnel 普通 ROS/PTY 验收通过（2773，折叠/中心/出口/展开/后续目标均通过）。其余 S2/S3 项目保留在原报告中，未在本轮扩大修改范围。
