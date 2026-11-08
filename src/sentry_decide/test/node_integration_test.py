#!/usr/bin/env python3
"""Whole-node test on isolated DDS, no physical robot or serial device."""
import os
os.environ['ROS_DOMAIN_ID']='199'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import subprocess
import sys
import tempfile
import time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, Int32, String
from rm2027_interfaces.msg import RobotStatus, DecisionInput

rclpy.init();node=rclpy.create_node('decision_node_test')
inputs=[];goals=[]
node.create_subscription(DecisionInput,'/sentry/rl/input',inputs.append,10)
node.create_subscription(PoseStamped,'/goal_pose',goals.append,10)
refpub=node.create_publisher(Float64MultiArray,'/referee/summary',10)
idpub=node.create_publisher(RobotStatus,'/referee/robot_status',10)
odompub=node.create_publisher(Odometry,'/odom',10)
foldpub=node.create_publisher(Int32,'/gimbal_fold_state',10)
sourcepub=node.create_publisher(String,'/sentry/data_source',10)
root=Path(__file__).resolve().parents[3]
source=(root/'src/sentry_decide/config/decision.yaml').read_text().replace(
    'nav_to_field: {enabled: false','nav_to_field: {enabled: true')
proc=None
with tempfile.TemporaryDirectory(prefix='sentry-node-test-') as tmp:
    config=Path(tmp)/'decision.yaml';config.write_text(source)
    log=open(Path(tmp)/'node.log','w+')
    base=[sys.argv[1],'--ros-args','-p',f'config_file:={config}',
          '-p',f'tree_file:={root}/src/sentry_decide/trees/main.xml']
    try:
        # Never silently infer a side from telemetry or a default.
        for team_args in ([], ['-p','own_team:=auto'], ['-p','own_team:=green']):
            result=subprocess.run(base+team_args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                  text=True,timeout=5)
            assert result.returncode!=0 and 'own_team' in result.stdout, result.stdout
        ref=Float64MultiArray(data=[4.,50.,400.,300.,0.,1000.,0.,1.,300.,100.,10000.,0.,0.,1000.])
        odom=Odometry();odom.pose.pose.orientation.w=1.0
        status=None
        def pump(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                refpub.publish(ref)
                if status is not None: idpub.publish(status)
                odompub.publish(odom);foldpub.publish(Int32(data=4))
                rclpy.spin_once(node,timeout_sec=0.04)
        for team,faction,home,opposite_id in (
                ('red',1,(2.61,1.52),107), ('blue',2,(2.61,1.52),7)):
            inputs.clear();goals.clear();status=None
            odom.pose.pose.position.x=home[0]-.6;odom.pose.pose.position.y=home[1]+.5
            proc=subprocess.Popen(base+['-p',f'own_team:={team}'],stdout=log,stderr=log)
            pump(1.3)
            if proc.poll() is not None:
                log.seek(0);raise AssertionError(log.read())
            assert inputs and inputs[-1].schema_hash=='sentry-obs-v8-103'
            assert len(inputs[-1].observation)==103 and inputs[-1].sequence==inputs[-1].observation[0]
            def check_side():
                assert inputs[-1].observation[101]==faction
                xy=inputs[-1].observation[11:13]
                expected=(home[0]-.6,home[1]+.5)
                if team=='blue':expected=(28-expected[0],15-expected[1])
                assert all(abs(a-b)<1e-6 for a,b in zip(xy,expected)), (team,xy,expected)
                assert goals, f'{team}: missing manual-side home goal'
                assert all(abs(g.pose.position.x-home[0])<1e-6 and
                           abs(g.pose.position.y-home[1])<1e-6 for g in goals), (team,goals)
            check_side()  # Works before any RobotStatus has arrived.
            for referee_id in (opposite_id,0):
                status=RobotStatus(robot_id=referee_id)
                old_seq=inputs[-1].sequence;pump(.4)
                assert inputs[-1].sequence>old_seq,'referee identity must not stop decisions'
                check_side()
            status=None;old_seq=inputs[-1].sequence;pump(2.2)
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
node.destroy_node();rclpy.shutdown()
