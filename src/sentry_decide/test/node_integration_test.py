#!/usr/bin/env python3
"""Whole-node test on isolated DDS, no physical robot or serial device."""
import os
os.environ['ROS_DOMAIN_ID']='199'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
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
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger
from rm2027_interfaces.msg import RefereeSummary, DecisionInput, AimCommand, AimReceipt

rclpy.init();node=rclpy.create_node('decision_node_test')
inputs=[];goals=[]
aim_commands=[];aim_results=[]
node.create_subscription(AimCommand,'/aim_executor/command',aim_commands.append,10)
node.create_subscription(AimReceipt,'/aim_executor/result',aim_results.append,10)
aim_receipts=node.create_publisher(AimReceipt,'/aim_executor/receipt',10)
node.create_subscription(DecisionInput,'/sentry/rl/input',inputs.append,10)
def execute_navigation(handle):
    goals.append(handle.request)
    handle.succeed()
    return NavigationTarget.Result()
nav_server=ActionServer(node,NavigationTarget,'/navigation_executor/navigate',execute_navigation)
refpub=node.create_publisher(RefereeSummary,'/referee/summary',10)
odompub=node.create_publisher(Odometry,'/odom',10)
foldpub=node.create_publisher(UInt8,'/fold_state',10)
sourcepub=node.create_publisher(String,'/sentry/data_source',10)
root=Path(__file__).resolve().parents[3]
source=(root/'src/sentry_decide/config/decision.yaml').read_text().replace(
    'nav_to_field: {enabled: false','nav_to_field: {enabled: true')
proc=None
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
        ref=RefereeSummary()
        ref.referee_alive=True; ref.game_progress=4; ref.stage_remain_time=300
        ref.remain_hp=50; ref.max_hp=400; ref.bullet_17_remain=300
        ref.our_outpose=1000; ref.outpost_r_hp=1000; ref.outpost_b_hp=1000
        ref.red_base=10000; ref.outpost_r_control=0; ref.outpost_b_control=0
        odom=Odometry();odom.pose.pose.orientation.w=1.0
        def pump(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                refpub.publish(ref)
                odompub.publish(odom);foldpub.publish(UInt8(data=4))
                rclpy.spin_once(node,timeout_sec=0.04)
        for team,faction,home,opposite_id in (
                ('red',1,(2.61,1.52),107), ('blue',2,(2.61,1.52),7)):
            inputs.clear();goals.clear();aim_commands.clear();aim_results.clear()
            ref.robot_id=107 if team=='red' else 7
            odom.pose.pose.position.x=home[0]-.6;odom.pose.pose.position.y=home[1]+.5
            proc=subprocess.Popen(base+['-p',f'own_team:={team}'],stdout=log,stderr=log)
            # DDS发现完成时间不固定，等实际首帧和B请求，不以固定1.3秒猜测就绪。
            deadline=time.monotonic()+5.
            while time.monotonic()<deadline:
                pump(.1)
                if proc.poll() is not None: break
                if inputs and inputs[-1].observation[101]==faction and inputs[-1].observation[10]==1 and goals: break
            if proc.poll() is not None:
                log.seek(0);raise AssertionError(log.read())
            assert inputs and inputs[-1].schema_hash=='sentry-obs-v8-103', '等待决策观测就绪超时'
            assert len(inputs[-1].observation)==103 and inputs[-1].sequence==inputs[-1].observation[0]
            def check_side():
                assert inputs[-1].observation[101]==faction
                xy=inputs[-1].observation[11:13]
                expected=(home[0]-.6,home[1]+.5)
                if team=='blue':expected=(28-expected[0],15-expected[1])
                assert all(abs(a-b)<1e-6 for a,b in zip(xy,expected)), (team,xy,expected)
                assert goals, f'{team}: missing home target submitted to B'
                assert all(g.target_point_id==100 and not g.route_point_ids for g in goals), (team,goals)
            check_side()  # Works before any referee id has arrived.
            pump(.15)
            assert aim_commands, 'unified executable must run the independent C node'
            assert node.get_node_names().count('aim_executor')==1
            aim_id=aim_commands[-1].request_id
            previous_aim_count=len(aim_commands)
            reload_client=node.create_client(Trigger,'/sentry/reload_decision_tree')
            assert reload_client.wait_for_service(timeout_sec=2.)
            previous_sequence=inputs[-1].sequence
            reload_future=reload_client.call_async(Trigger.Request())
            pump(.4)
            assert reload_future.done() and reload_future.result().success
            assert 'decision_epoch=1' in reload_future.result().message
            assert inputs[-1].sequence>previous_sequence,'rebuild must retain application sequence'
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
            for referee_id in (opposite_id,0):
                ref.robot_id=referee_id
                old_seq=inputs[-1].sequence;pump(.4)
                assert inputs[-1].sequence>old_seq,'referee identity must not stop decisions'
                check_side()
            old_seq=inputs[-1].sequence;pump(2.2)
            assert inputs[-1].sequence>old_seq,'stale referee identity must not stop decisions'
            check_side()
            client=AsyncParameterClient(node,'sentry_decide')
            assert client.wait_for_services(timeout_sec=2.)
            future=client.set_parameters([Parameter('own_team',value='blue' if team=='red' else 'red')])
            pump(.3)
            assert future.done() and not future.result().results[0].successful,'own_team is fixed for this run'
            check_side()
            # Data-source protection is independent of manual identity.
            sourcepub.publish(String(data='sim'));pump(.3)
            count=len(inputs);pump(.3)
            assert len(inputs)==count,'source guard remains tripped despite new referee data'
            proc.terminate();proc.wait(timeout=3);proc=None
        print('PASS: required manual team, both side goals, absent/wrong/stale referee IDs, immutable team, source guard')
    finally:
        if proc:
            proc.terminate()
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
        log.close()
nav_server.destroy();node.destroy_node();rclpy.shutdown()
