# 备用旧版本说明

本分支（`backup/old-version-20261129`）保存的是 2026-11-29 首次发布的旧快照，共 130 个文件，tip 为原始提交 `e5804b0`（本文件之外不含任何其他改动）。

它已被 `main` 取代。`main` 当前发布的是决策侧代码 + 单一设计文档（`docs/hrl_implementation_design.md`）的精简版本，不含测试、验证工具与仿真内容。

## 与 main 的主要差异

本分支额外保留的内容：

- `docs/` 下共 14 份文档，其中 `main` 只保留 `hrl_implementation_design.md`：通信约定、坐标链路、决策执行器契约、RL I/O、奖励设计、算法研究、观测结构、实施规划、训练总方案，配套 `rl_goal_catalog.json`、`rl_strategy_split_draft.json`、`rl_training_design_config.json`，以及仿真接口交接文档 `rl_simulation_interface_handoff.md`
- 两个包的全部测试：`src/sentry_decide/test/`、`src/ros2_libxr/test/`
- 验证与审计工具：`tools/verify_*.py`，以及 `src/sentry_decide/tools/` 下的 `calibrate_tunnel_transform.py`、`iface_monitor.py`、`replay_divergence.py`、`reward_audit.py`、`verify_geometry.py`

本分支缺失、而 `main` 已有的内容：

- 自瞄通信侧：`src/ros2_libxr` 的 `autoaim_bridge_node.cpp`、`autoaim_wire.hpp`、`autoaim_bridge.yaml`、`autoaim_bridge.launch.py`，以及 `AimCue.msg`
- 决策侧的 `combat_spin`、`gimbal_cue`、`track_estimator` 模块（含头文件与实现）
- `src/sentry_decide/launch/sentry.launch.py` 四进程统一启动入口
- 隧道阶段门控与到位判定等后续修复

## 使用方式

仅作历史参考与回退留档，不要在此分支上继续开发。需要构建时注意：本分支的 `CMakeLists.txt` 仍带 `if(BUILD_TESTING)` 块，测试源码齐全，因此可以直接 `-DBUILD_TESTING=ON` 构建。
