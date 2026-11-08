> 历史v7方案：其“决策也使用己方坐标”的前提已由用户纠正。当前以[固定裁判坐标与出生点NAV](referee_nav_frames_20261101.md)及[观测v8](observation_v8.md)为准；下方记录只说明当时版本。

# own_team与固定导航地图解耦（2026-11-01）

用户确认：导航地图以己方侧为原点复用，红蓝两边地图内原点与轴向的定义相同；雷达仍发固定红方原点的裁判坐标。按此约定只需一份导航标定，不因own_team改变。

## 数据流

- decision.yaml的点、洞中心、对正点、前哨和高地全部固定为己方点表系own_field，红蓝不修改文件或运行时几何。
- 导航/odom：p_own = R(dyaw) p_nav + [dx,dy]；目标/goal_pose使用同一标定逆变换。own_team不参与这两条变换。
- 雷达原始referee_field：红方保持；蓝方(28-x,15-y)。敌/友位置只在RosPorts输入边界转换一次，官方敌人ID保持原值。队友车道相应反向。
- 裁判0x020B队友位置同样仅在输入适配层转换。原始ROS裁判/雷达话题仍保留红方坐标，不伪装成own_field。
- 自瞄相对视轴角、折叠反馈无需红蓝空间变换；敌人ID、前哨/RFID选边、采购发送者仍依赖人工own_team。
- RL收到的103维位置已经是own_field；共享预处理只清除元数据/队色、将敌方官方ID归一化为1/3/4/7，不再旋转位置和位移。

## 兼容性

线路升级sentry-obs-v7-103，共享预处理升级own-field-v2。旧v6蓝方数据为全局裁判坐标，不能当作本版本输入；旧模型/归一化来源被拒绝。当前无正式训练模型，训练保持PAUSE、ready=false、argv=[]。

实车nav_to_field.enabled继续false，尚未获得测量标定值；实现支持一次标定，不宣称实车已经标定完成。导航map必须按约定复用己方原点及轴向；若导航改成固定红方原点的全局地图，就不是同一输入约定。

## 验证

车端9个测试通过；两侧同一非恒等标定(平移10/20米、旋转90°)对同一odom得到相同own_field位置，并将同一目标还原为相同map坐标。原始蓝方雷达/裁判队友位置和敌人官方ID转换有独立断言，节点级两侧回家目标均为同一份点表坐标。

训练native重建及239项回归通过；模拟侧41项通过。蓝方公路洞ROS/PTY探针、蓝方重复采购通过。红蓝完整六洞分别6/6通过，两侧逐洞配置和导航三目标完全相同；13,038个20Hz物理帧，穿越8.7–11.8秒。两侧ROS RL采集各160帧正常闭环，仍因缺奖励/未解截断边界拒绝PPO；训练PAUSE保持。旧版本六洞记录保留为历史。

原始构建/测试/诊断记录：27BT-UC/.cache/map_identity_decoupling_20261101/；训练记录：rl_workspace/sentry_rl/handoff/records/map-identity-decoupling-20261101/。

最终证据：[红方六洞](/home/chengdong/27BT-UC-simside/runs/own_field_final_red_20261101/README.md)、[蓝方六洞](/home/chengdong/27BT-UC-simside/runs/own_field_final_blue_20261101/README.md)、[完整验证记录](/home/chengdong/27BT-UC/.cache/map_identity_decoupling_20261101/RESULT.md)。
