"""ROS inference seam using a temporary untrained TorchScript diagnostic pair."""
import json
import os
os.environ['ROS_DOMAIN_ID']='193'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import rclpy
from std_msgs.msg import String, Int32MultiArray
from hrl_torch_test import write_pair
from hrl_runtime_test import state, mask, legal
from inference_contract_test import packet


def main():
    rclpy.init();node=rclpy.create_node('hrl_inference_probe')
    messages=[];traces=[]
    sub=node.create_subscription(Int32MultiArray,'/sentry/rl/decision',messages.append,10)
    trace_sub=node.create_subscription(String,'/sentry/rl/inference_trace',lambda m:traces.append(json.loads(m.data)),10)
    pub=node.create_publisher(String,'/sentry/rl/observation_packet',1)
    root=Path(__file__).resolve().parents[1]
    proc=None;sequence=0;operator=False;ready_a=True;free_opening=True
    with tempfile.TemporaryDirectory(prefix='hrl-ros-diagnostic-') as tmp:
        directory=Path(tmp);write_pair(directory)
        log=(directory/'process.log').open('w+')
        def pump(seconds):
            nonlocal sequence
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                sequence+=1
                p=packet(sequence,producer_instance='ros-fixture',observation=state(sequence).tolist(),mask=mask(),
                         navigation_phase=3 if operator else 0,legality=legal(a_ready=ready_a),
                         opening={'free_decision':free_opening})
                pub.publish(String(data=json.dumps(p)))
                rclpy.spin_once(node,timeout_sec=.02)
                time.sleep(.025)
                assert proc.poll() is None, 'HRL process exited'
        try:
            command=[sys.executable,str(root/'tools/hrl_inference_node.py')]
            proc=subprocess.Popen(command,stdout=log,stderr=log)
            pump(.9)
            assert not messages and any(t['reason']=='no_model' for t in traces), 'no-model must emit no actions'
            proc.terminate();proc.wait(timeout=5);proc=None
            traces.clear();messages.clear()
            proc=subprocess.Popen(command+['--ros-args','-p',f'model_directory:={directory}'],stdout=log,stderr=log)
            deadline=time.monotonic()+6
            while time.monotonic()<deadline and not messages:pump(.1)
            if not messages:
                log.flush();log.seek(0);raise AssertionError(log.read())
            assert all(len(m.data)==18 and m.data[0]==1 for m in messages)
            assert all(m.data[2]==2 and m.data[8]==109 and m.data[9]==0 for m in messages)
            # DDS orders each topic, not action vs trace topics. Drain trace callbacks
            # instead of requiring the first action's trace to arrive first.
            pump(.2)
            actual=[t['decision'] for t in traces if t['decision']]
            assert actual and actual[-1]['worker']['goal']==2
            operator=True;pump(.3);messages.clear();pump(.25)
            assert not messages, 'operator occupation must not produce replacement/CANCEL actions'
            operator=False;traces.clear();pump(.3)
            assert not messages, 'operator release needs five new samples'
            pump(.4)
            assert messages and any(t['decision'] and t['decision']['manager'] for t in traces)
            ready_a=False;pump(.2);messages.clear();pump(.3)
            assert not messages and traces[-1]['reason']=='legality_unavailable'
            ready_a=True;free_opening=False;pump(.3)
            assert not messages and traces[-1]['reason']=='fixed_opening_not_verified'
            print('PASS: real paired TorchScript ROS inference; no-model, exact wire, Goal reset, ownership and missing-contract gates')
        finally:
            if proc:
                proc.terminate()
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:proc.kill();proc.wait()
            log.close()
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
