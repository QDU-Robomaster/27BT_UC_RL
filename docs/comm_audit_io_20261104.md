# Communication I/O audit — 2026-11-04

Scope: current `/home/chengdong/27BT-UC/src`, including current working changes; comparison with `.cache/libxr_update_20261104/ros2_libxr.before`; attached `new_daohangxiaoche.zip` read through Python `zipfile` only. No production/config/attachment changes. Static audit, not hardware verification. Source paths and line numbers below refer to current files unless explicitly prefixed `ZIP:`. No transport route is presumed to be the desired final design.

## 1. Current end-to-end facts

* The decision adapter is a ROS topic adapter, **not a Nav2 action client**. It publishes a `PoseStamped` and assumes running locally; it receives an uncorrelated integer status. No action goal acceptance/result/cancel acknowledgement exists here (`src/sentry_decide/src/ports_adapter.cpp:140-165,461-498`). A real navigation integration needs an agreed endpoint or an external adapter.
* `caps.has_fold: false` is the shipped real default (`src/sentry_decide/config/decision.yaml:13-24`). Both command and state APIs exist locally; that does not establish hardware capability. When enabled, the tunnel action requires folded feedback, traverses entry → center → exit, then unfolds (`src/sentry_decide/src/bt_nodes.cpp:274,376-490`).
* Current bridge USB **RX names**: `ref_frame,chassis_state,ahrs_quaternion,yawmotor_angle`; **TX names**: `chassis_data,chassis_mode,ref_tx,fold_cmd` (`src/ros2_libxr/src/bridge_node.cpp:250-260`). These are SharedTopic name CRCs, not ROS topic names.
* Attached active generated firmware registers USB host inputs only `chassis_data,chassis_mode,target_euler`, and outgoing data only `ahrs_quaternion,yawmotor_angle` (`ZIP:User/xrobot_main.hpp:664-683`, matching `ZIP:User/xrobot.yaml:224-239`). Thus velocity/mode and yaw/quaternion overlap; `ref_frame/ref_tx/chassis_state/fold_cmd` are **local bridge extensions absent from that active attachment configuration**. No application references to those four names were found in the archive. Other robot YAML files are examples, not proof of the active generated target.
* Firmware has `HostData` consumers for 12-byte chassis target, 1-byte mode, 36-byte Euler/derivatives, and bool launcher command (`ZIP:Modules/QDU-Robomaster/HostData/HostData.hpp:40-78,95-154`). Active USB does **not** register `fire_notify`, though HostData creates it (`ZIP:User/xrobot_main.hpp:495-497,668`). Current local bridge does **not** send either `target_euler` or `fire_notify`. Decision `/sentry/attack_cmd` has no production subscriber in `src`. Consequently the aim/fire physical path is not end-to-end established by either codebase.
* Local radar ROS snapshot subscription exists, but no production publisher/decoder for it exists in this workspace. New `referee/robot_interaction` preserves allowed opaque radar bytes; it does not synthesize the snapshot (`src/ros2_libxr/src/bridge_node.cpp:1011-1029`). Queueing bytes is not evidence of a selected radar contract or transport.
* Mode, small-rotor spin, and referee posture are three different controls. `base_set_mode` exists but current BT/main never call it. BT sends only zero `base_spin` in stop/tunnel paths. Referee posture is read into RL; current decision code never requests a posture change. No current RL head controls mode/spin/posture/free revive/paid revive/energy activation.

## 2. Every production decision ROS endpoint

`D→` means decision publishes; `→D` means decision subscribes. All configurable names below are current default topic map / YAML values; real and sim currently use the same names. Configurable `aim_view` is not subscribed. Most topics QoS depth 10; angle depth 50, radar reliable depth 1. Creation/registration: `src/sentry_decide/src/ports_adapter.cpp:85-151,157-443`; fixed referee subscriptions `:315-364`; runtime names mapped in `src/sentry_decide/src/main.cpp:130-173`.

| Direction / topic | Type and ALL consumed/emitted fields | Consumer / purpose / freshness and implementation |
|---|---|---|
| D→ `/goal_pose` | `geometry_msgs/PoseStamped`: stamp=ROS now, frame=`map`, x/y inverse calibrated from referee field, z=0, quaternion=(0,0,0,1) | Navigation goal. `nav_set_goal` refuses when calibration disabled; otherwise reports only ROS publication success. Goal orientation is fixed placeholder, not physical yaw. `ports_adapter.cpp:461-483`. |
| D→ `/nav_cancel` | `std_msgs/Empty` | Cancel and locally set idle; no acknowledgement. `:487-492`. |
| D→ `/cmd_vel` | `geometry_msgs/Twist`: linear.x=vx, linear.y=vy, angular.z=w; remaining components 0 | BT calls only zero velocity as explicit stop; navigation must supply nonzero velocity separately. `:502-509`; all `bt_nodes.cpp` calls inspected. Firmware uses AI source arbitration; all-zero has additional semantics below. |
| D→ `/move_mode` | `std_msgs/Int32` mode 0 relax,1 independent,2 rotor,3 follow | API and publisher exist, no current BT/main call. Return true means publication, not accepted physical mode. `:518-524`. |
| D→ `/cmd_spin` | `std_msgs/Float32` rad/s | Current calls zero only. Bridge replaces chassis.wz only in rotor and while spin fresh. No current mode entry call guarantees rotor selection. `:532-537`. |
| D→ `/target_euler` | `std_msgs/Float32MultiArray`, intended nine Euler, first/second derivative floats | Publisher exists, **never publishes**. No public gimbal command API. `:145-146,563-564`. |
| D→ `/gimbal_fold_cmd` | `std_msgs/UInt8`:1 fold,2 unfold (bridge also accepts0 hold) | Tunnel sends once per stage; state confirmation required. Return true is only publication. `:662-668`. Hardware mechanism absent from attachment registration. |
| D→ `/sentry/buy_ammo` | `std_msgs/Int32`,100 rounds | Legacy intent/diagnostic publication only after typed purchase accepted. No production bridge subscriber. Not the actual purchase transport. `:574-581`. |
| D→ `/sentry/buy_hp` | `std_msgs/Int32`,1 request, **not literal 1 HP** | Legacy intent/diagnostic, no production bridge subscriber. Comments describing HP units are stale. `:589-596,606-629`. |
| D→ `/sentry/attack_cmd` | `std_msgs/Int32MultiArray` exactly `[target_type,target_id,fire,free_fire]`; type0 unspecified,1 robot,2 outpost | AimAction sends filtered intent each tick; halt and tunnel send zeros. No local production receiver or bridge-to-firmware mapping. `:793-799`; `bt_nodes.cpp:185-198,381`. |
| D→ `/referee/sentry_command` | `rm2027_interfaces/SentryCommand`: purchase fills absolute exchange_allowance_total,remote_allowance_times,remote_hp_times; posture=0 preserve; booleans default false | Real purchase transport into bridge; **missing from iface registration table**. Timer every200ms retries/acks. `:151-152,606-659`. |
| →D `/nav_status` | `std_msgs/Int32`:0 idle,1 running,2 success,all other failure | No sequence/goal ID or stale guard. Old delayed success can refer to wrong goal. Navigation producer absent locally. `:157-169,495-498`. |
| →D `/current_region` | `std_msgs/Int32`:0..4 accepted, otherwise -1 | Navigation authority with local plan fallback. No age guard. `:174-182,910-913`; `core.cpp:816ff`. |
| →D `/odom` | `nav_msgs/Odometry`: pose.position x/y; orientation x/y/z/w only | Finite xy, quaternion norm within0.05; calibrated NAV→field xy/yaw; local monotonic receipt. Ignores header frame/stamp, velocity/covariance. `pose_stale_ms=500`. `:184-204,545-550`. Yaw is navigation virtual heading per `ports.hpp:32-34`, not physical chassis orientation. |
| →D `/yawmotor_angle` | `std_msgs/Float32` finite data minus zero offset | Cached relative gimbal yaw. **No stale/unknown gate**: initially0, old angle persists. Unit comment ambiguous, API says radians. `:209-215,557-560`. |
| →D `/gimbal_fold_state` | `std_msgs/Int32`:0 unknown,1 folding,2 folded,3 unfolding,4 unfolded | Invalid codes ignored; age>1000ms returns unknown. `:219-226,676-679`. |
| →D `/referee/summary` | `Float64MultiArray` 10 mandatory +4 optional fields listed next section | Summary validator, local receipt plus explicit source_age; stale>2000ms invalid. `:237-271,689-695`. |
| →D `/sentry/aim_targets` | `Float64MultiArray`:count0..5 then exactly count×(robot_id,tracking,distance_m,bearing_body,stamp_us) | All finite, integer ID/count, nonnegative distance/stamp; only tracking hostile attackable robots survive. Uses receipt age300ms, not image timestamp age. `:277-313,807-820`. |
| →D `/sentry/radar_snapshot` | `rm2026_vision_interface/SentryRadarSnapshot`, all fields appendix | Frame=`referee_field`, faction manually matches, source_age≥0, epoch/sequence reject non-increasing same epoch; fixed roles[1,3,4,6,7], aerial6 discarded. Per-slot finite/ID/type/control checks. Age=source_age+local elapsed; >300 stale,>1000 lost. `:367-443,733-780`. Any changed epoch accepted, no total epoch order. |
| →D `/sentry/data_source` | `std_msgs/String`, exact lower-case `sim` | Any observed sim latches forever; real-mode guard invalidates ref/aim/tactical and blocks purchases. Not authentication. `:116-138,1035-1049`. |
| →D `/referee/robot_hp` | `RobotHP`: enemy_base_hp,enemy_control_degree,damage_difference,ally_1/3/4_robot_hp | Tactical snapshot and 103D wire. Other fields available via summary or ignored. Local receipt≤2000ms. `:316-322,836-843`. |
| →D `/referee/field_event` | `FieldEvent`: supply_zone_active,small_energy_state,big_energy_state,own_highland_gain,outpost_r/b_control | Tactical/RL. Local receipt≤2000ms. Other fields not used. `:323-329,844-852`. |
| →D `/referee/ground_robot_position` | `GroundRobotPosition`: valid and x/y of heavy_engineer,standard_3,standard_4 | Three mates jointly known only when valid and all coordinates finite. Local receipt≤2000ms. z ignored. `:330-336,853-863`. |
| →D `/referee/projectile_allowance` | `ProjectileAllowance`:projectile_allowance_fortress | Tactical/RL; own17mm/coins read from summary. 42mm ignored. Local receipt≤2000ms. `:337-343,864`. |
| →D `/referee/rfid` | `RfidStatus`:supply_zone_own; own-team base_gain,fortress,outpost and opposite outpost | Tactical/RL; all terrain/tunnel RFID booleans currently ignored. Local receipt≤2000ms. `:344-350,878-885`. |
| →D `/referee/sentry_info` | `SentryInfo`: counts,exchangeable,out_of_combat,posture,strengthened,current applicable duration; exchanged allowance for purchase | Local receipt≤2000ms. Free/paid revive flags/cost and energy activation flag are received/cached but not used by decisions/RL. `:351-357,606-659,865-877`. |
| →D `/referee/robot_status` | `RobotStatus` message arrives, **no fields read** | Link accounting only; manually configured faction is authoritative. Cooling, heat limit,power flags,speed limit/power limit do not inform firing guard. `:358-364`. |

### Summary field order and age

`ports_adapter.cpp:237-271` and bridge `:1038-1090`: `[0 game_progress,1 hp,2 hp_max,3 remaining_17mm,4 coins,5 own_outpost_hp,6 raw_own_outpost_control_code,7 control_valid,8 phase_remaining_s,9 source_stamp_ms,10 own_base_hp,11 own_cumulative_control_degree,12 source_age_ms,13 enemy_outpost_hp]`. Minimum10 fields allowed, optional defaults -1 except age0. All finite; several integer-valued entries do not require mathematical integrality. Summary bridge at20Hz stops when oldest required game/status/allowance receipt exceeds2000ms. Optional HP/event values individually expire to unknown after2000ms. Summary source age is oldest mandatory bridge receipt, not firmware/referee sampling age. Decision adds time since summary receipt. Source timestamp is retained for diagnostics, never cross-clock subtracted. Bridge raw tick metadata does not feed that age. `own_base_hp()/own_control_deg()` only check summary receipt age, not source_age, but bridge blanks their old source values. Typed tactical topics use decision receipt only and carry no explicit per-field source age.

## 3. Bridge ROS endpoints and referee coverage

Publishers created at `src/ros2_libxr/src/bridge_node.cpp:264-307`; all message fields are in Appendix A. All relative names below resolve under root namespace in the shipped launch; namespacing can change them, whereas `/referee/summary` and `/yawmotor_angle` are absolute.

| Bridge publishes | Type | Upstream command / actual default reachability / consumer |
|---|---|---|
| `referee/raw` | RefereeFrame | Allowed CRC-valid frames (and invalid-frame diagnostic path), optional publish_raw=true; before filter changed this turn raw was broader. No decision consumer. |
| `referee/game_status` | GameStatus |0x0001 enabled; decision uses summary instead. |
| `referee/game_result` | GameResult |0x0002 parser exists **default filtered out**; no decision consumer. |
| `referee/robot_hp` | RobotHP |0x0003 enabled; decision tactical+summary. |
| `referee/field_event` | FieldEvent |0x0101 enabled; decision tactical+summary. |
| `referee/warning` | RefereeWarning |0x0104 parser exists **default filtered out**; no decision consumer. |
| `referee/robot_status` | RobotStatus |0x0201 enabled; summary HP; direct decision subscription statistics only. |
| `referee/power_heat` | PowerHeat |0x0202 parser exists **default filtered out**; no decision consumer. |
| `referee/robot_pos` | RobotPosition |0x0203 parser exists **default filtered out**; no decision consumer; not substituted for navigation odom. |
| `referee/buff` | RobotBuff |0x0204 parser exists **default filtered out**; no decision consumer. |
| `referee/damage` | RobotDamage |0x0206 parser exists **default filtered out**; no decision consumer. |
| `referee/projectile_allowance` | ProjectileAllowance |0x0208 enabled; summary/tactical. |
| `referee/rfid` | RfidStatus |0x0209 enabled; tactical subset. |
| `referee/ground_robot_position` | GroundRobotPosition |0x020B enabled; tactical mate positions. |
| `referee/sentry_info` | SentryInfo |0x020D enabled; tactical/purchase, many unsupported actions remain data-only. |
| `referee/robot_interaction` | RobotInteraction |0x0301 enabled; bus0,6..118-byte data,subcmd0x0200..02FF,sender=own sentryID+2 (radar),receiver=own sentry; opaque≤112 user bytes. No decision consumer/decoder. |
| `/referee/summary` | Float64MultiArray |14 fields as above; only while mandatory source fresh. |
| `/yawmotor_angle` | Float32 |Native float SharedTopic; raw value unconverted. Decision relative-angle consumer. |
| `/gimbal_fold_state` | Int32 |Derived chassis_state fold0..4,invalid→0. Decision fold age guard. |
| `serial/gimbal_joint_state` | sensor_msgs/JointState |Names pitch,yaw; quaternion→pitch asin clamp and cached motor yaw; stamped ROS now. Requires ever received both, but no individual age checks or quaternion norm validation; old/new pairing possible. No local production subscriber. |
| `chassis/state` | ChassisState |22-byte custom wire: vx,vy,wz,fold_state,posture,buffer_energy_j,power_w,tick_ms; no decision subscriber. posture cached as fallback. |

Bridge subscribes exactly five topics (`:310-381`): `/cmd_vel` Twist→12-byte chassis_data; `/move_mode` Int32→1-byte chassis_mode and immediate velocity; `/cmd_spin` Float32→cached rate and rotor velocity; `/gimbal_fold_cmd` UInt8→1-byte fold_cmd; `referee/sentry_command` SentryCommand→repeated0x0301/0x0120 in136-byte ref_tx. **No ROS RefereeTx subscription exists** despite that message being defined. No general upstream raw-command API; only SentryCommand is wired.

Bridge default read-only whitelist is nine commands `[0001,0003,0101,0201,0208,0209,020B,020D,0301]` (`bridge.yaml:26-29`, `bridge_node.cpp:191-199,627-628`). It does not prove firmware forwards them. Broader parsers and message declarations remain present. New command additions require considering both local allowlist and firmware upstream forwarding, not changing one side in isolation.

## 4. Transport and firmware contract

`src/ros2_libxr/include/ros2_libxr/referee_2027.hpp:36-100`: packed little-endian raw structs; RefFrameWire136B=(bus u8,seq u8,len u16,tick_ms u32,raw128); RefTxWire136B=(cmd_id u16,len u16,bus u8,reserved3,data128); ChassisStateWire22B=(3 floats,fold u8,posture u8,energy u16,power u16,tick u32); MoveVecWire12B=(vx,vy,wz float); QuatWire16B=(x,y,z,w float). Native name CRC + SharedTopic framing is used, not DDS serialization. Local `send_topic` writes until error but returns void; callers cannot prove delivery or acknowledgement (`bridge_node.cpp:450-479`).

Firmware overlap facts:

| Wire name | Local bridge | Attached active firmware |
|---|---|---|
| chassis_data | TX12B, finite vx/vy/angular.z | RX HostChassisTarget float vx,vy,w12B; present active USB. |
| chassis_mode | TX1B0..3 | RX HostChassisMode mode byte; active wiring has event binder. |
| target_euler | No TX path in current bridge | RX nine floats36B; active USB. Decision only dormant ROS publisher. |
| fire_notify | No TX path | HostData bool type exists, but **not active USB registry**. |
| yawmotor_angle | RX float; republishes | Active TX. Need sign,zero,units contract to interpret it physically. |
| ahrs_quaternion | RX Eigen coefficient order xyzw, pitch only | Active TX. Must confirm sensor mounting/frame, normalization/freshness; navigation virtual quaternion is a different source. |
| fold_cmd | TX byte0..2 | No active RX registration or corresponding mechanism found. Need design, actuation and feedback source, not only rename. |
| chassis_state | RX22B, publishes fold/posture/velocity/energy/power | No active TX registration/publisher found. |
| ref_frame | RX136B custom wrapper then official CRC parser | No active TX registration/custom raw forwarding found. Existing Referee module has local decoded topics; that is not this raw bridge contract. |
| ref_tx | TX136B custom wrapper; firmware expected to build official frame | No active RX registration/custom send handler found. |

`ZIP:HostData.hpp:172-183` treats all-zero chassis vector as `chassis_online=false`; nonzero true. Thus ROS zero-stop cannot automatically be equated with final motor braking: downstream CMD arbitration/RC mode decides the effect. `HostCMD` feeds AI source at`:204-205`. `last_chassis_time_/last_gimbal_time_/last_fire_time_` are updated/stored but this module has no timer that expires them (`:122-138,224-226`). A bridge200ms watchdog only protects a still-running upper bridge; firmware timeout/arbitration needs explicit verification. This is a design question, not a claim that a particular stop implementation has been accepted.

Mode vs spin: bridge ROS positive y comment says left, `Ports` comment says right; bridge copies y unchanged (`ports.hpp:128-131`, `bridge_node.cpp:314-320`). Current BT zero-only means no observed nonzero conflict there, but navigation's nonzero command frame must be agreed. Rotor maps fresh spin into chassis.wz; other modes use cmd_vel.angular.z (`:495-499`). Timeout sends all-zero every timer callback and zeroes spin (`:1094-1112`). Navigation velocity and decision stop share topic with no local mux/ownership acknowledgement. Physical stop and mode authority remain unresolved.

## 5. Action and feature coverage, including data absent from the referee standard

### Purchases, revival, posture, energy

Local purchase is real code, not merely legacy Int32 intents (`ports_adapter.cpp:606-659`). It only accepts exactly100 ammo or1 remote heal request; requires fresh referee+SentryInfo, running+alive, authoritative out_of_combat, no pending/cooldown, counters<15; ammo cost150 and exchangeable≥100; HP cost50+ceil(elapsed/3). Builds absolute monotone counters from referee state, retries200ms ≤12s. Counter acknowledgement clears pending and adds6s effect wait; timeout keeps pending latch until phase/reset/late acknowledgement. This can stall all future purchases without an operator recovery path; flag for agreed recovery policy, not an automatic counter skip.

Bridge SentryCommand supports all declared fields (`bridge_node.cpp:1142-1214`): free revive confirmation, paid revive confirmation, cumulative allowance, remote ammo/hp count,posture1..6,energy activation. It requires fresh SentryInfo and game running, validates max counters and +1 bounds, preserves posture when0 (referee preferred, chassis fallback), uses monotone maxima, wraps0x0120 into0x0301 sender own7/107 receiver0x8080,bus0; rate5Hz,hold3s. No receive acknowledgment for physical action, server counters are acknowledgement. Current decision purchase always leaves revive/energy false and posture0. **There is no autonomous free/paid revival, posture selection, energy activation, or non-remote cumulative allowance action in the current BT/RL.** `can_free_respawn,can_buy_respawn,respawn_cost_coin,energy_mechanism_activatable` are parsed/published/cached but absent from 103D RL wire. Do not ask “what is the referee field?” when the field already exists; ask who owns the policy/action and whether to expose it.

### Fire and aiming

Guard uses faction,alive,fold ready/not folded,shots>0,hostile target or fallback free-fire; enemy/aim identities are filtered (`core.cpp:959-966,1481-1483`, `bt_nodes.cpp:984-994`). This is a high-level permission, not trigger timing or lower motor interlock. No heat/cooling/launcher power flag input is used by current decision; those declared RobotStatus fields are only bridge publications and direct stats subscription. Local `/sentry/attack_cmd` receiver, stale-permit policy, merger with aim's trigger recommendation, fire_notify wire emission, and firmware expire-to-inhibit behavior are not defined end-to-end. Hardware-specific fold,fire permit,spin are still legitimate contract needs even when the official referee standard has no such field.

Aim input bearing has naming discrepancy: Ports says public B x right,y forward,z up and `atan2(y,x)` (`ports.hpp:66-74`); RL schema labels it `bearing_camera`; callback copies supplied scalar (`ports_adapter.cpp:310-311`, `observation_wire.cpp:91`, `observation_schema.json:94`). Do not infer this angle from navigation virtual yaw. Need aim team's exact bearing convention and timestamp age handling. `stamp_us` received but not used to reject old exposure data; only ROS receipt age gates it.

### RL and diagnostics: all production endpoints

`main.cpp:194,240-282,309,420,494,507-535`; `tools/rl_inference_node.py:64-65,148-161`:

| Topic / direction | Type / exact contract |
|---|---|
| decision→ `/sentry/rl/schema_hash` | String transient-local depth1 `sentry-obs-v8-103`; published immediately. |
| decision→ `/sentry/rl/observation` | Float64MultiArray103D, diagnostic split view of same observation. |
| decision→ `/sentry/rl/mask` | Int32MultiArray `[allow_free_fire,allow_fire,allow_buy_ammo,allow_buy_hp,npoints,pointIDs…,ntargets,robotIDs…,ntunnels,tunnelIDs…]`. Outposts do not occupy robotIDs. |
| decision→ inference `/sentry/rl/input` | DecisionInput(header,sequence,schema_hash,observation[],mask[]),atomic observation+mask; actual inference subscribes this instead of split streams. |
| inference→ decision `/sentry/rl/decision` | Int32MultiArray exactly13:pointID,tunnelID,targetType0..2,targetID,fire,free,opType=0,opA=0,opB=0,opID=0,obs_seq,buyAmmo,buyHP. Last four operation slots reserved and must0; cannot encode missing posture/revive actions through them today. |
| decision→ `/sentry/decision_trace` | String JSON of t/seq/source/rl state,raw/fallback/safe decisions,mask,obs; also optional local JSONL trace file. |
| decision→ `/sentry/iface_status` (configurable) | String JSON link name/topic/type/direction,count,dropped,rate,last age; purchase command not registered, dormant gimbal publisher registered, so not complete end-to-end health. iface_monitor subscribes this only. |

Six learned heads are navigation,tunnel,target,fire,ammo,hp. Inference derives free-fire from mask/target selection. RL is checked against local receipt<500ms,obs sequence lag,mask,consecutive valid samples and cooldown; default profile0 shadow (`bt_nodes.cpp:877-965`; YAML`:11,56-69`). No mode/spin/posture/revive/energy head. `observation_wire.cpp:13-95` has103 features; full indexed inventory Appendix B. Deliberately absent from wire:virtual yaw,physical relative yaw,fold code,enemy alive,kill count,raw source timestamps,temperature/heat/power. Some remain internal guard/state; omission is not proof those data were never received. Mate RL positions come from referee0x020B, not radar mate slots; four ground enemy slots come from radar, aerial6 omitted. `battery_ratio` and `power_limit_w` stay unknown defaults in RefereeSnapshot; no adapter assignment currently populates them.

### Odin / other external process boundary

No Odin-named production node or endpoint is implemented under this workspace `src` (text and endpoint creation search). The local implementation therefore cannot establish whether Odin owns localization, navigation, aiming, or any transport in deployment. This requires the external process/launch graph, not an invented ROS mapping. `/sentry/aim_view` is a dormant configurable name; `/target_euler` is a dormant decision publisher; mode has callable API but no BT caller; spin only emits zero; RefereeTx is a declaration without ROS subscriber. These differ from live but externally unconnected endpoints such as attack_cmd, fold_cmd and sentry_command.

## 6. Current-working-tree comparison (baseline is not a Git commit)

`diff -u .cache/libxr_update_20261104/ros2_libxr.before/src/bridge_node.cpp src/ros2_libxr/src/bridge_node.cpp` shows changes: explicit nine-command allowlist; opaque RobotInteraction publisher/0x0301 allowed radar envelope filter; fold command validation0..2; incoming fold/posture range sanitation; documentation now correctly says firmware builds ref_tx official frame and allowlist must match firmware. Most transport, summary, purchase, mode/spin handling already existed in baseline. The new changes do not add missing firmware producers/consumers, snapshot decoder, aim/fire integration, or Nav2 action client. `.cache/.../rm2027_interfaces.before` lacks new RobotInteraction definition. Baseline and current both contain declared but unwired capability surfaces; do not infer that a compiling bridge has hardware parity.

## 7. Concrete grilling questions that code cannot answer

These are decisions/evidence requests, not piecemeal implementation instructions. Recommended boundary: choose owners/contracts first; retain current fail-closed defaults until verified. No request to settle known official bit positions already found in source.

1. Which **deployed target and firmware build** is authoritative: attached generated navigation-small-car target, a sentry target, or a future modified build? Provide chosen owners for velocity/mode,yaw/quaternion,fold actuator/state,referee receive/transmit,aim trigger. Recommendation: one versioned cross-team matrix against the actual flashed build; do not assume USB is final route.
2. For each referee/radar/aim path, which transport is selected: existing firmware topics,raw forward extension,direct serial/direct network,ROS bridge,or another existing service? What already runs on the deployed machine? Recommendation: reuse proven route where available; `ref_frame/ref_tx` remain proposals until firmware agrees.
3. Does this chassis physically support fold/unfold? What sensor/conditions prove each0..4 state, what deadlines/retry/cancel behavior is safe, and who owns fault recovery when stuck folded? Recommendation: keep has_fold=false until command and state loop are verified; simple command echo is not completed feedback.
4. What does zero velocity do under RC/AI arbitration, what independent lower watchdog expires stale commands, and who owns velocity during normal navigation vs stop/tunnel? Recommendation: demonstrate stop after upper-node death and link loss, then select mux/priority policy. Need exact x/y axes,units,rotor sign and mode-switch behavior from chassis owner.
5. Does navigation consume `/goal_pose,/nav_cancel,/nav_status` already, or require Nav2 action? How are goal IDs,status freshness,cancel completion,goal orientation and costmap tunnel constraints handled? Recommendation: choose one adapter contract with correlated acknowledgments; calibrate NAV→referee instead of using current zero placeholder.
6. Who consumes attack_cmd, how is **fire permission AND aim trigger** enforced, what timeout inhibits fire, and which existing path reaches the launcher? Are heat/power interlocks guaranteed below decision? Recommendation: explicit final launcher owner,permit expiry and inhibit tests, not a boolean name alone. Confirm aim bearing axes/sign and image_timestamp clock/age behavior.
7. Who owns normal/strengthened posture, free revive,paid revive,energy activation,cumulative non-remote allowance: operator,rule BT,RL or another controller? If RL controls any, what observation/action/reward and authority constraints are required? Recommendation: separate explicit decisions for each; current code has data fields but no action policy. A purchase packet default false can also interact with another controller's revive confirmation; command ownership must avoid competing publishers.
8. What is the agreed allied radar payload and snapshot producer (including positions,visibility,alive,kill count,source age,epoch/sequence), and which source is authoritative for each fact? Recommendation: do not fabricate private0x0200..02FF payload from official envelope. Confirm kills meaning/reset separately from alive and from referee team damage_difference.
9. When an unacknowledged purchase exceeds12s, who may cancel/retry/recover, and what evidence avoids double increment after reconnect/restart? Recommendation: preserve absolute counter idempotency; agree a recovery procedure before enabling autonomous purchases.
10. Which currently excluded referee streams are required for operational safety or policy (launcher power/heat,warning,damage,buff,independent position)? Recommendation: decide based on actual consumers and lower interlock responsibilities; parser existence does not justify bandwidth or omission by itself.

## Appendix A. Complete message field inventory

The following machine-generated declaration list includes every `.msg` field, including currently unused and non-referee-standard fields. Constants are included separately by `=`. Consumption/reachability above distinguishes data availability from use. Each line is `source line: ROS declaration`.

### `src/rm2027_interfaces/msg/ChassisState.msg`

```text
5: std_msgs/Header header
7: float32 vx
8: float32 vy
9: float32 wz
10: uint8 fold_state
11: uint8 posture
12: uint16 buffer_energy_j
13: uint16 power_w
14: uint32 tick_ms
```

### `src/rm2027_interfaces/msg/DecisionInput.msg`

```text
2: std_msgs/Header header
3: uint32 sequence
4: string schema_hash
5: float64[] observation
6: int32[] mask
```

### `src/rm2027_interfaces/msg/FieldEvent.msg`

```text
5: std_msgs/Header header
7: uint32 event_data
8: uint32 event_data_2
12: uint8 supply_zone_active
14: uint8 small_energy_state
16: uint8 big_energy_state
19: uint8 fortress_r_state
21: uint8 fortress_b_state
24: uint8 base_gain_r_state
26: uint8 base_gain_b_state
28: bool own_highland_gain
31: uint8 central_highland_r_state
33: uint8 central_highland_b_state
36: uint8 outpost_gain_r_state
38: uint8 outpost_gain_b_state
41: uint8 outpost_r_control
43: uint8 outpost_b_control
47: uint8 base_r_control
49: uint8 base_b_control
51: uint16 enemy_dart_last_hit_time_s
54: uint8 enemy_dart_last_hit_target
56: uint8 rmul_r_highland_activate
58: uint8 rmul_r_highland_control
60: uint8 rmul_b_highland_activate
62: uint8 rmul_b_highland_control
64: uint8 rmul_center_activate
66: uint8 rmul_center_control
```

### `src/rm2027_interfaces/msg/GameResult.msg`

```text
3: std_msgs/Header header
5: uint8 winner
```

### `src/rm2027_interfaces/msg/GameStatus.msg`

```text
3: std_msgs/Header header
5: uint8 GAME_TYPE_RMUL = 1
6: uint8 GAME_TYPE_RMUC = 2
7: uint8 GAME_TYPE_RMUT = 3
8: uint8 GAME_TYPE_RMUA = 4
9: uint8 GAME_TYPE_RMUL_3V3 = 5
10: uint8 GAME_TYPE_RMUL_1V1 = 6
12: uint8 PROGRESS_NOT_START = 0
13: uint8 PROGRESS_PREPARATION = 1
14: uint8 PROGRESS_SELF_CHECKING = 2
15: uint8 PROGRESS_COUNT_DOWN = 3
16: uint8 PROGRESS_RUNNING = 4
17: uint8 PROGRESS_GAME_OVER = 5
20: uint8 game_type
22: uint8 game_progress
24: uint16 stage_remain_time
26: uint64 sync_time_stamp
```

### `src/rm2027_interfaces/msg/GroundRobotPosition.msg`

```text
5: std_msgs/Header header
7: geometry_msgs/Point heavy_engineer
8: geometry_msgs/Point standard_3
9: geometry_msgs/Point standard_4
10: bool valid
```

### `src/rm2027_interfaces/msg/PowerHeat.msg`

```text
5: std_msgs/Header header
7: uint16 buffer_energy
8: uint16 shooter_17mm_heat
9: uint16 shooter_42mm_heat
```

### `src/rm2027_interfaces/msg/ProjectileAllowance.msg`

```text
3: std_msgs/Header header
5: uint16 projectile_allowance_17mm
6: uint16 projectile_allowance_42mm
7: uint16 remaining_gold_coin
8: uint16 projectile_allowance_fortress
```

### `src/rm2027_interfaces/msg/RefereeFrame.msg`

```text
14: std_msgs/Header header
16: uint8 BUS_MAIN = 0
17: uint8 BUS_VIDEO = 1
19: uint8 bus
20: uint8 seq
21: uint32 tick_ms
22: uint16 len
23: uint16 cmd_id
24: uint8[] raw
```

### `src/rm2027_interfaces/msg/RefereeTx.msg`

```text
7: std_msgs/Header header
9: uint8 BUS_MAIN = 0
10: uint8 BUS_VIDEO = 1
12: uint16 cmd_id
13: uint8 bus
14: uint8[] data
```

### `src/rm2027_interfaces/msg/RefereeWarning.msg`

```text
3: std_msgs/Header header
5: uint8 level
6: uint8 offending_robot_id
7: uint8 count
```

### `src/rm2027_interfaces/msg/RfidStatus.msg`

```text
5: std_msgs/Header header
7: uint32 rfid_status
8: uint16 rfid_status_2
11: bool supply_zone_own
12: bool assembly_own
13: bool base_gain_r
14: bool base_gain_b
15: bool fortress_r
16: bool fortress_b
17: bool central_highland_r
18: bool central_highland_b
19: bool outpost_r
20: bool outpost_b
21: bool highland_own
22: bool rmul_r_highland
23: bool rmul_b_highland
24: bool rmul_center
25: bool terrain_cross_own_center_down
26: bool terrain_cross_own_center_up
27: bool terrain_cross_enemy_center_down
28: bool terrain_cross_enemy_center_up
29: bool terrain_cross_own_highway_down
30: bool terrain_cross_own_highway_up
31: bool terrain_cross_enemy_highway_down
32: bool terrain_cross_enemy_highway_up
33: bool tunnel_own_highway_down
34: bool tunnel_own_highway_mid
35: bool tunnel_own_highway_up
36: bool tunnel_near_own_trapezoid_low
37: bool tunnel_near_own_trapezoid_mid
38: bool tunnel_near_own_trapezoid_high
39: bool tunnel_far_own_trapezoid_far
40: bool tunnel_far_own_trapezoid_mid
41: bool tunnel_far_own_trapezoid_near
44: bool tunnel_enemy_highway_down
45: bool tunnel_enemy_highway_mid
46: bool tunnel_enemy_highway_up
47: bool tunnel_near_enemy_trapezoid_low
48: bool tunnel_near_enemy_trapezoid_mid
49: bool tunnel_near_enemy_trapezoid_high
50: bool tunnel_far_enemy_trapezoid_far
51: bool tunnel_far_enemy_trapezoid_mid
52: bool tunnel_far_enemy_trapezoid_near
```

### `src/rm2027_interfaces/msg/RobotBuff.msg`

```text
3: std_msgs/Header header
5: uint8 recovery_buff
6: uint16 cooling_buff
7: uint8 defence_buff
8: uint8 vulnerability_buff
9: uint16 attack_buff
```

### `src/rm2027_interfaces/msg/RobotDamage.msg`

```text
3: std_msgs/Header header
5: uint8 armor_id
6: uint8 hp_deduction_reason
7: uint16 hit_sequence
8: int16 hit_position_x
9: int16 hit_position_y
```

### `src/rm2027_interfaces/msg/RobotHP.msg`

```text
6: std_msgs/Header header
8: uint16 ally_1_robot_hp
9: uint16 reserved
10: uint16 ally_3_robot_hp
11: uint16 ally_4_robot_hp
12: int16 damage_difference
13: uint16 ally_7_robot_hp
14: uint16 outpost_r_hp
15: uint16 ally_base_hp
16: uint16 outpost_b_hp
17: uint16 enemy_base_hp
18: uint16 ally_control_degree
19: uint16 enemy_control_degree
```

### `src/rm2027_interfaces/msg/RobotInteraction.msg`

```text
2: std_msgs/Header header
3: uint8 bus
4: uint8 seq
5: uint32 tick_ms
6: uint16 data_cmd_id
7: uint16 sender_id
8: uint16 receiver_id
9: uint8[<=112] user_data
```

### `src/rm2027_interfaces/msg/RobotPosition.msg`

```text
5: std_msgs/Header header
7: float32 x
8: float32 y
9: float32 angle
```

### `src/rm2027_interfaces/msg/RobotStatus.msg`

```text
3: std_msgs/Header header
5: uint8 robot_id
6: uint8 robot_level
7: uint16 current_hp
8: uint16 maximum_hp
9: uint16 shooter_barrel_cooling_value
10: uint16 shooter_barrel_heat_limit
11: uint16 chassis_power_limit
12: float32 shooter_initial_speed
13: bool power_gimbal_output
14: bool power_chassis_output
15: bool power_launcher_output
```

### `src/rm2027_interfaces/msg/SentryCommand.msg`

```text
9: std_msgs/Header header
12: bool confirm_respawn
14: bool confirm_buy_respawn
16: uint16 exchange_allowance_total
18: uint8 remote_allowance_times
20: uint8 remote_hp_times
22: uint8 posture
24: bool activate_energy_mechanism
```

### `src/rm2027_interfaces/msg/SentryInfo.msg`

```text
3: std_msgs/Header header
5: uint32 sentry_info
6: uint16 sentry_info_2
7: uint64 sentry_info_3
11: uint16 exchanged_projectile_allowance
13: uint8 remote_allowance_exchange_times
15: uint8 remote_hp_exchange_times
17: bool can_free_respawn
19: bool can_buy_respawn
21: uint16 respawn_cost_coin
25: bool out_of_combat
27: uint16 team_allowance_exchangeable
29: uint8 posture
31: bool energy_mechanism_activatable
33: bool posture_strengthened
37: uint8 attack_pose_remain_s
39: uint8 defence_pose_remain_s
41: uint8 move_pose_remain_s
43: uint8 strengthened_attack_remain_s
45: uint8 strengthened_defence_remain_s
47: uint8 strengthened_move_remain_s
```

### `src/rm2026_vision_interface/msg/SentryRadarEnemy.msg`

```text
2: bool known
3: uint8 robot_id
4: uint8 robot_type
5: float32 x_m
6: float32 y_m
7: bool visible
8: bool alive_known
9: bool alive
```

### `src/rm2026_vision_interface/msg/SentryRadarMate.msg`

```text
2: bool known
3: bool alive
4: float32 x_m
5: float32 y_m
6: uint8 lane
```

### `src/rm2026_vision_interface/msg/SentryRadarOutpost.msg`

```text
2: bool known
3: uint8 owner
4: int32 hp
5: uint8 control
6: bool alive
```

### `src/rm2026_vision_interface/msg/SentryRadarSnapshot.msg`

```text
2: std_msgs/Header header
3: int32 faction
4: float32 source_age_ms
5: int32 kills
6: uint32 pipeline_epoch
7: uint64 sequence
8: SentryRadarEnemy[5] enemies
9: SentryRadarMate[5] mates
10: SentryRadarOutpost[2] outposts
12: int32 FACTION_RED=1
13: int32 FACTION_BLUE=2
```

## Appendix B. Complete 103D observation wire

Source: `src/sentry_decide/config/observation_schema.json:9-113`, actual serializer `src/sentry_decide/src/observation_wire.cpp:13-95`. Sequence/stamp are metadata. Unknowns generally serialize as -1.

```text
0: seq
1: stamp_ms
2: t_match_s
3: phase_remain_s
4: phase
5: hp
6: hp_max
7: shots
8: coins
9: alive
10: pose_known
11: pos_x
12: pos_y
13: region
14: nav_state
15: ref_age_ms
16: radar_state
17: radar_age_ms
18: aim_age_ms
19: own_base_hp
20: enemy_base_hp
21: ally_control_degree
22: enemy_control_degree
23: damage_difference
24: posture
25: posture_strengthened
26: posture_remain_s
27: out_of_combat
28: fortress_allowance
29: team_allowance_exchangeable
30: remote_ammo_times
31: remote_hp_times
32: supply_zone_active
33: small_energy_state
34: big_energy_state
35: highland_gain
36: supply_rfid
37: own_outpost_rfid
38: enemy_outpost_rfid
39: base_rfid
40: fortress_rfid
41: dist_home
42: dist_nearest_enemy
43: action_age_s
44: switch_count_5s
45: in_combat
46: own_outpost_known
47: own_outpost_hp
48: own_outpost_control
49: enemy_outpost_known
50: enemy_outpost_hp
51: enemy_outpost_control
52: mate_1_position_known
53: mate_1_hp
54: mate_1_dx_map
55: mate_1_dy_map
56: mate_3_position_known
57: mate_3_hp
58: mate_3_dx_map
59: mate_3_dy_map
60: mate_4_position_known
61: mate_4_hp
62: mate_4_dx_map
63: mate_4_dy_map
64: enemy_1_known
65: enemy_1_visible
66: enemy_1_dx_map
67: enemy_1_dy_map
68: enemy_3_known
69: enemy_3_visible
70: enemy_3_dx_map
71: enemy_3_dy_map
72: enemy_4_known
73: enemy_4_visible
74: enemy_4_dx_map
75: enemy_4_dy_map
76: enemy_7_known
77: enemy_7_visible
78: enemy_7_dx_map
79: enemy_7_dy_map
80: aim_count
81: aim_0_tracking
82: aim_0_robot_id
83: aim_0_distance_m
84: aim_0_bearing_camera
85: aim_1_tracking
86: aim_1_robot_id
87: aim_1_distance_m
88: aim_1_bearing_camera
89: aim_2_tracking
90: aim_2_robot_id
91: aim_2_distance_m
92: aim_2_bearing_camera
93: aim_3_tracking
94: aim_3_robot_id
95: aim_3_distance_m
96: aim_3_bearing_camera
97: aim_4_tracking
98: aim_4_robot_id
99: aim_4_distance_m
100: aim_4_bearing_camera
101: faction
102: purchase_pending
```

## Validation status caveat

This report is a static read audit; no tests or hardware runs were performed by this audit worker. Coordinator reports `.cache/libxr_update_20261104/test_acceptance.log` previously had 10 passing checks, but the subsequent `test_boundary.log` run (after adding a 113-byte interaction rejection case) failed an existing source-age assertion waiting 40 ms against a 50 ms summary timer. Treat that as an unresolved test timing issue requiring inspection; do not claim the current final suite passes. Implementation remains paused, so this audit did not alter that test. Baseline comparison is the `.cache` snapshot; the workspace has no committed Git baseline (a later git initialization does not establish history).
