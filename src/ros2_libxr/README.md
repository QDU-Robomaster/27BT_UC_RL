# ros2_libxr 转接桥

libxr 串口话题 ↔ ROS2 话题的**纯字段映射**。不做协议解析、不做裁判编码、无策略、不管时间。
接口唯一事实源：`docs/communication_design.md`。

## 话题（7 串口 ↔ 4 ROS2）

| 串口（LibXR SharedTopic over USB CDC） | 方向 | ROS2 |
|---|---|---|
| `sentry_ref`（RobotGameRefereePack 扩展版，线格式见 `include/ros2_libxr/referee_pack.hpp`） | 下→桥 | `/referee/summary`（`RefereeSummary`） |
| `fold_state`（uint8） | 下→桥 | `/fold_state`（`UInt8`） |
| `sentry_buy_bullet_num`（uint16） | 桥→下 | `/ref_tx`（`SentryCommand`）字段 1 |
| `sentry_remote_buy_bullet_times`（uint8） | 桥→下 | `/ref_tx` 字段 2 |
| `sentry_remote_buy_hp_times`（uint8） | 桥→下 | `/ref_tx` 字段 3 |
| `sentry_state`（uint8） | 桥→下 | `/ref_tx` 字段 4 |
| `fold_cmd`（uint8） | 桥→下 | `/fold_cmd`（`UInt8`） |

收到一条 `/ref_tx` 即把 4 个字段各发一帧串口话题；无缓存、无重发、无校验。
计数合法性（单调、+1）由决策层保证，裁判服务器负责校验；阵亡自动确认复活由下位机完成。

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | `/dev/ttyACM0` | USB CDC 设备 |
| `baud` | `115200` | USB CDC 忽略，兼容保留 |

## 代码结构

| 文件 | 作用 |
|---|---|
| `include/ros2_libxr/shared_topic.hpp` + `src/shared_topic.cpp` | LibXR SharedTopic 线格式：CRC8/CRC32、组帧、增量自恢复解析器 |
| `include/ros2_libxr/referee_pack.hpp` | sentry_ref 线格式（整字段、小端、紧凑；历史位段以原始字+位移表示） |
| `src/bridge_node.cpp` | 串口线程 + 7↔4 话题映射 |

## 测试

```
colcon test --packages-select ros2_libxr
```

`bridge_integration_test.py`：伪终端上模拟下位机收发，验证 sentry_ref→/referee/summary 全字段搬运、/ref_tx→4 条串口话题、fold 双向。
