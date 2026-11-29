#!/usr/bin/env python3
"""Whole-node test on isolated DDS, no physical robot or serial device."""
import os
os.environ['ROS_DOMAIN_ID']='199'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import json
import importlib.util
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.action import ActionServer
from rm2027_interfaces.action import NavigationTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import String, UInt8, Int32MultiArray
from std_srvs.srv import Trigger
from rm2027_interfaces.msg import RefereeSummary, DecisionInput, AimCommand, AimReceipt, RefereeIntent

rclpy.init();node=rclpy.create_node('decision_node_test')
inputs=[];goals=[];packets=[];model_inputs=[]
aim_commands=[];aim_results=[];purchases=[]
node.create_subscription(AimCommand,'/aim_executor/command',aim_commands.append,10)
node.create_subscription(RefereeIntent,'/referee/intent',purchases.append,10)
node.create_subscription(AimReceipt,'/aim_executor/result',aim_results.append,10)
aim_receipts=node.create_publisher(AimReceipt,'/aim_executor/receipt',10)
node.create_subscription(DecisionInput,'/sentry/rl/input',inputs.append,10)
node.create_subscription(String,'/sentry/rl/observation_packet',lambda msg: packets.append(json.loads(msg.data)),10)
node.create_subscription(String,'/sentry/rl/model_input',lambda msg: model_inputs.append(json.loads(msg.data)),10)
def execute_navigation(handle):
    goals.append(handle.request)
    handle.succeed()
    return NavigationTarget.Result()
nav_server=ActionServer(node,NavigationTarget,'/navigation_executor/navigate',execute_navigation)
refpub=node.create_publisher(RefereeSummary,'/referee/summary',10)
odompub=node.create_publisher(Odometry,'/sentry_pose',10)
foldpub=node.create_publisher(UInt8,'/fold_state',10)
sourcepub=node.create_publisher(String,'/sentry/data_source',10)
rlpub=node.create_publisher(Int32MultiArray,'/sentry/rl/decision',10)
actor_enabled=False
root=Path(__file__).resolve().parents[3]
source=(root/'src/sentry_decide/config/decision.yaml').read_text().replace(
    'nav_to_field: {enabled: false','nav_to_field: {enabled: true')
proc=None
adapter=None
contract_spec=importlib.util.spec_from_file_location("contract",root/"src/sentry_decide/tools/policy_contract.py")
contract=importlib.util.module_from_spec(contract_spec);contract_spec.loader.exec_module(contract)
with tempfile.TemporaryDirectory(prefix='sentry-node-test-') as tmp:
    config=Path(tmp)/'decision.yaml';config.write_text(source)
    # decision.yaml 用相对路径引用几何真源，临时目录里必须有一份同样的 geometry/
    shutil.copytree(root/'src/sentry_decide/config/geometry',Path(tmp)/'geometry')
    log=open(Path(tmp)/'node.log','w+')
    base=[sys.argv[1],'--ros-args','-p',f'config_file:={config}',
          '-p',f'tree_file:={root}/src/sentry_decide/trees/main.xml']
    try:
        # Never silently infer a side from telemetry or a default.
        for team_args in ([], ['-p','own_team:=auto'], ['-p','own_team:=green']):
            result=subprocess.run(base+team_args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                  text=True,timeout=5)
            assert result.returncode!=0 and 'own_team' in result.stdout, result.stdout
        removed=subprocess.run(base+['-p','own_team:=red','-p','profile:=1'],
                               stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=5)
        assert removed.returncode!=0 and 'profile has been removed' in removed.stdout
        adapter=subprocess.Popen([sys.executable,str(root/'src/sentry_decide/tools/hrl_observation_node.py')],stdout=log,stderr=log)
        ref=RefereeSummary()
        ref.referee_alive=True; ref.game_progress=4; ref.stage_remain_time=300
        ref.total_damage_ally=4294967295;ref.total_damage_enemy=4294967294
        ref.self_17mm_barrel_heat=120;ref.self_shooter_barrel_heat_limit=100
        ref.remain_hp=400; ref.max_hp=400; ref.bullet_17_remain=300
        ref.outpost_r_hp=1000; ref.outpost_b_hp=1000
        ref.ally_base_hp=10000; ref.outpost_r_control=0; ref.outpost_b_control=0
        odom=Odometry();odom.pose.pose.orientation.w=1.0
        def pump(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                refpub.publish(ref)
                if actor_enabled and inputs:
                    # A real RL actor is substituted only at the decision input seam.
                    seq=inputs[-1].sequence
                    rlpub.publish(Int32MultiArray(data=[1,seq,8,0,0,0,0,0,100,0,0,0,0,0,0,0,0,0]))
                odompub.publish(odom);foldpub.publish(UInt8(data=4))
                rclpy.spin_once(node,timeout_sec=0.04)
        for team,faction,home in (
                ('red',1,(2.61,1.52)), ('blue',2,(2.61,1.52))):
            actor_enabled=False
            inputs.clear();goals.clear();aim_commands.clear();aim_results.clear();packets.clear();model_inputs.clear()
            assert not hasattr(ref, 'robot_id'), 'identity comes only from own_team'
            odom.pose.pose.position.x=home[0]-.6;odom.pose.pose.position.y=home[1]+.5
            proc=subprocess.Popen(base+['-p',f'own_team:={team}'],stdout=log,stderr=log)
            # DDS发现完成时间不固定，等实际首帧和B请求，不以固定1.3秒猜测就绪。
            deadline=time.monotonic()+5.
            while time.monotonic()<deadline:
                pump(.1)
                if proc.poll() is not None: break
                if inputs and inputs[-1].observation[101]==faction and inputs[-1].observation[10]==1 and inputs[-1].observation[23]==4294967295.: break
            if proc.poll() is not None:
                log.seek(0);raise AssertionError(log.read())
            assert inputs and inputs[-1].schema_hash=='sentry-obs-v10-105', '等待决策观测就绪超时'
            assert len(inputs[-1].observation)==105 and inputs[-1].sequence==inputs[-1].observation[0]
            assert list(inputs[-1].observation[23:25])==[4294967295.,4294967294.], 'uint32 total damage survives ROS float64'
            assert list(inputs[-1].observation[103:105])==[0.,0.], 'unconfirmed heat validity cannot be inferred from nonzero heat'
            deadline=time.monotonic()+3.
            while time.monotonic()<deadline and not any(p['ready'] for p in model_inputs):pump(.1)
            ready=[p for p in model_inputs if p['ready']]
            assert ready, '10Hz adapter failed to produce a complete five-frame input'
            encoded=ready[-1]['observation']
            assert len(encoded)==contract.WINDOW_DIM
            assert encoded[-contract.MODEL_DIM+contract.MODEL_FEATURES.index('total_damage_ally')]==4294967295
            assert packets and packets[-1]['sources']['referee']['source_age_ms'] is None
            assert all(p['sources']['pose']['local_age_ms'] is not None for p in packets if p['frame_valid'])
            assert packets[-1]['legality']['a_ready'] is True
            assert packets[-1]['legality']['local_ammo_eligibility_known'] is True
            assert packets[-1]['legality']['local_ammo_available'] is False
            assert packets[-1]['opening']['free_decision'] is False
            assert [g.target_point_id for g in goals]==[136,153], 'fixed opening sends 136 then 153 after success'
            ref.remain_hp=80;pump(.3)
            assert goals[-1].target_point_id==100, 'opening low HP takes the nearby home recovery route'
            ref.remain_hp=200;pump(.2)
            assert goals[-1].target_point_id==100, 'navigation success does not stand in for HP recovery'
            ref.remain_hp=240;pump(.4)
            assert [g.target_point_id for g in goals][-2:]==[136,153], 'real HP recovery resumes the fixed near-tunnel opening'
            assert packets[-1]['opening']['free_decision'] is False, 'recovery does not fabricate first destruction'
            # At the fixed highland point, hostile enemy outpost is the sole
            # designated target; changing control removes permission to fire.
            if team=='red':ref.outpost_b_control=2
            else:ref.outpost_r_control=2
            pump(.3)
            assert any(c.target_type==2 and c.target_id==1 and c.fire and not c.free_fire for c in aim_commands), 'fixed opening reaches C with enemy outpost intent'
            if team=='red':ref.outpost_b_control=0
            else:ref.outpost_r_control=0
            pump(.3)
            assert aim_commands[-1].target_type==0 and not aim_commands[-1].fire, 'friendly control withdraws opening fire'
            ref.latest_event_id=2;ref.latest_event_param_1=111 if team=='red' else 11
            pump(.15)
            assert packets[-1]['opening']['free_decision'] is True, 'explicit new enemy destruction event opens free decisions'
            goals.clear() # Subsequent assertions concern free RL only, after the fixed opening.
            opening_aim_ids={c.request_id for c in aim_commands}
            assert opening_aim_ids and aim_commands[-1].target_type==0 and not aim_commands[-1].fire, 'opening exits with canonical no-fire intent'
            identity=ready[-1]['metadata']['producer_instance']
            assert identity==packets[-1]['producer_instance']
            def check_side():
                assert inputs[-1].observation[101]==faction
                xy=inputs[-1].observation[11:13]
                expected=(home[0]-.6,home[1]+.5)
                assert all(abs(a-b)<1e-6 for a,b in zip(xy,expected)), (team,xy,expected)
                assert goals, f'{team}: missing home target submitted to B'
                assert all(g.target_point_id==100 and not g.route_point_ids for g in goals), (team,goals)
            # Free stage without a model must not create new commands. C may retry
            # the unacknowledged fixed-opening intent under its existing contract.
            assert not goals and all(c.request_id in opening_aim_ids for c in aim_commands), 'missing RL must leave existing executors alone'
            # Legacy 13-integer actions must not activate a hidden old policy path.
            rlpub.publish(Int32MultiArray(data=[100,-1,0,0,0,0,0,0,0,0,inputs[-1].sequence,0,0]))
            pump(.2)
            assert not goals and all(c.request_id in opening_aim_ids for c in aim_commands), 'old six-head wire must be rejected'
            rlpub.publish(Int32MultiArray(data=[1,2147483647,8,0,0,0,0,0,100,0,0,0,0,0,0,0,0,0]))
            pump(.1)
            assert not goals, 'future sequence cannot be executed or poison recovery'
            actor_enabled=True
            deadline=time.monotonic()+2.
            while time.monotonic()<deadline and not goals: pump(.1)
            pump(.15)
            assert packets[-1]['legality']['arrived_business_point']==100
            assert packets[-1]['legality']['local_ammo_available'] is True
            check_side()  # Summary has no robot ID; manual identity is authoritative.
            pump(.15)
            assert aim_commands, 'unified executable must run the independent C node'
            assert node.get_node_names().count('aim_executor')==1
            aim_id=aim_commands[-1].request_id
            previous_aim_count=len(aim_commands)
            reload_client=node.create_client(Trigger,'/sentry/reload_decision_tree')
            assert reload_client.wait_for_service(timeout_sec=2.)
            previous_sequence=inputs[-1].sequence
            model_inputs.clear()
            reload_future=reload_client.call_async(Trigger.Request())
            pump(.4)
            assert reload_future.done() and reload_future.result().success
            assert 'decision_epoch=1' in reload_future.result().message
            assert inputs[-1].sequence>previous_sequence,'rebuild must retain application sequence'
            assert packets[-1]['opening']['free_decision'] is True, 'Decision rebuild preserves same-match destruction evidence'
            assert not any(p['ready'] and p['metadata']['decision_epoch']==1 for p in model_inputs), 'rebuild must refill all five frames'
            check_side()
            assert len(aim_commands)>previous_aim_count
            assert aim_commands[-1].request_id==aim_id, 'Decision rebuild must retain C pending command ID'
            assert not aim_results, 'C must wait indefinitely for a matching receipt'
            aim_receipts.publish(AimReceipt(request_id=aim_id))
            pump(.2)
            assert len(aim_results)==1 and aim_results[-1].request_id==aim_id
            previous_aim_count=len(aim_commands);pump(.15)
            assert len(aim_commands)==previous_aim_count, 'matching receipt must stop C retries'
            node.destroy_client(reload_client)
            old_seq=inputs[-1].sequence;pump(2.2)
            assert inputs[-1].sequence>old_seq,'summaries without identity must sustain decisions'
            check_side()
            client=AsyncParameterClient(node,'sentry_decide')
            assert client.wait_for_services(timeout_sec=2.)
            future=client.set_parameters([Parameter('own_team',value='blue' if team=='red' else 'red')])
            pump(.3)
            assert future.done() and not future.result().results[0].successful,'own_team is fixed for this run'
            check_side()
            # Full RL A actions use the unchanged A topic/client, with shared budget.
            actor_enabled=False
            ref.out_of_combat=True; ref.can_remote_ammo=True; ref.can_remote_heal=True
            ref.remaining_gold_coin=200; ref.team_allowance_left=500
            pump(.2); purchases.clear()
            seq=inputs[-1].sequence
            rlpub.publish(Int32MultiArray(data=[1,seq,8,1,0,1,4,0,100,0,0,0,0,0,0,0,0,0]))
            pump(.2)
            assert not purchases, 'individually affordable heads cannot spend the same gold twice'
            ref.remaining_gold_coin=500; pump(.2)
            seq=inputs[-1].sequence
            rlpub.publish(Int32MultiArray(data=[1,seq,8,1,0,1,4,0,100,0,0,0,0,0,0,0,0,0]))
            pump(.4)
            assert sorted(p.operation for p in purchases)==[1,3,4], purchases
            posture=next(p for p in purchases if p.operation==4)
            assert posture.posture==2 and posture.strengthened, posture
            before=len(purchases);pump(.2)
            assert len(purchases)==before, 'same sequence cannot resubmit purchases'
            # Data-source protection is independent of manual identity.
            sourcepub.publish(String(data='sim'));pump(.3)
            count=len(inputs);pump(.3)
            assert len(inputs)==count,'source guard remains tripped despite new referee data'
            assert model_inputs and not model_inputs[-1]['ready'], 'no packets must clear encoded window'
            proc.terminate();proc.wait(timeout=3);proc=None
        print('PASS: pure RL pause, old wire rejected, explicit RL goals on both sides, reload/C receipts, immutable team and source guard')
    finally:
        if proc:
            proc.terminate()
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
        if adapter:
            adapter.terminate()
            try:adapter.wait(timeout=3)
            except subprocess.TimeoutExpired:adapter.kill();adapter.wait()
        log.close()
nav_server.destroy();node.destroy_node();rclpy.shutdown()
