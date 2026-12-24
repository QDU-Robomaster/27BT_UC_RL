#!/usr/bin/env python3
"""B 的真实 ROS action 边界，Nav2 用可控 action server 替换。"""
import os
os.environ['ROS_DOMAIN_ID']='191'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import subprocess
import sys
import tempfile
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.task import Future
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, UInt8
from rm2027_interfaces.action import NavigationTarget
from rm2027_interfaces.msg import RefereeState

rclpy.init()
node=rclpy.create_node('b_contract_test')
records=[]; folds=[]; modes=[]; phases=[]; feedback=[]; nav_readies=[]
ref=RefereeState(); ref.referee_alive=True; ref.game_progress=4
odom=Odometry(); odom.header.frame_id='map'; odom.pose.pose.orientation.w=1.
odom.pose.pose.position.x=3.; odom.pose.pose.position.y=3.
fold=4
mode=2
refpub=node.create_publisher(RefereeState,'/referee/state',10)
odompub=node.create_publisher(Odometry,'/odom',10)
foldpub=node.create_publisher(UInt8,'/fold_state',10)
modepub=node.create_publisher(UInt8,'/chassis_mode',10)
node.create_subscription(UInt8,'/chassis_mode_cmd',lambda m:modes.append(m.data),10)
node.create_subscription(UInt8,'/fold_cmd',lambda m:folds.append(m.data),10)
node.create_subscription(UInt8,'/navigation_executor/phase',lambda m:phases.append(m.data),10)
node.create_subscription(Bool,'/navigation_executor/nav_ready',lambda m:nav_readies.append(m.data),10)
abort_next = False
async def execute_nav(h,kind,result_type):
    global abort_next
    f=Future(); records.append((kind,h,f))
    await f
    if h.is_cancel_requested: h.canceled()
    elif abort_next:
        abort_next = False
        h.abort()
    else: h.succeed()
    return result_type()
async def execute_pose(h): return await execute_nav(h,'pose',NavigateToPose.Result)
def cancel_nav(h):
    for _,handle,f in records:
        if handle.goal_id==h.goal_id and not f.done(): f.set_result(True)
    return CancelResponse.ACCEPT
servers=[ActionServer(node,NavigateToPose,'/navigate_to_pose',execute_pose,cancel_callback=cancel_nav)]
client=ActionClient(node,NavigationTarget,'/navigation_executor/navigate')
sent_fold = None
sent_mode = None

def pump(seconds):
    global sent_fold, sent_mode
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        refpub.publish(ref); odompub.publish(odom)
        # 每种状态变化只上传一帧，确认后继续使用缓存，不依赖连续状态流。
        if sent_fold != fold and foldpub.get_subscription_count() > 0:
            foldpub.publish(UInt8(data=fold))
            sent_fold = fold
        if sent_mode != mode and modepub.get_subscription_count() > 0:
            modepub.publish(UInt8(data=mode))
            sent_mode = mode
        rclpy.spin_once(node,timeout_sec=.01)
def until(predicate,seconds=4.):
    end=time.monotonic()+seconds
    while not predicate() and time.monotonic()<end: pump(.03)
    assert predicate(),'等待条件超时'
def submit(point,route=()):
    goal=NavigationTarget.Goal(target_point_id=point,route_point_ids=list(route))
    future=client.send_goal_async(goal,feedback_callback=lambda m:feedback.append(m.feedback.phase))
    until(future.done); return future.result()
def result(h):
    f=h.get_result_async(); until(f.done); return f.result().status
def arrive(index=-1):
    kind,h,f=records[index]
    assert kind=='pose'
    pose=h.request.pose
    odom.pose.pose=pose.pose
    assert not f.done(); f.set_result(True)
root=Path(__file__).resolve().parents[3]
proc=None
with tempfile.TemporaryDirectory(prefix='b-contract-') as tmp:
    cfg=yaml.safe_load((root/'src/sentry_decide/config/decision.yaml').read_text())
    cfg['geometry']=str(root/'src/sentry_decide/config/geometry')
    cfg['nav_to_field']={'enabled':True,'dx':0.,'dy':0.,'dyaw_deg':0.}
    config=Path(tmp)/'decision.yaml'; config.write_text(yaml.safe_dump(cfg))
    with open(Path(tmp)/'node.log','w+') as log:
        try:
            proc=subprocess.Popen([sys.argv[1],'--ros-args','-p',f'config:={config}'],stdout=log,stderr=log)
            until(client.server_is_ready); pump(.2)
            # 接受阶段拒绝非法最终点和任意非法途经点。
            assert not submit(999999).accepted
            assert not submit(100,[999999]).accepted
            h=submit(100); assert h.accepted
            until(lambda:len(records)==1); arrive(); assert result(h)==GoalStatus.STATUS_SUCCEEDED
            # 已成功的 handle 不得在下个请求到来时再次 abort。
            h=submit(100); until(lambda:len(records)==2)
            cancel=h.cancel_goal_async(); until(cancel.done)
            assert result(h)==GoalStatus.STATUS_CANCELED
            # 人工占用中两个决策请求都不能执行或误报成功；新请求替换旧请求是取消。
            ref.has_operator_target=True; ref.operator_target_x=4.; ref.operator_target_y=4.
            until(lambda:len(records)==3)
            old=submit(100); new=submit(100)
            assert result(old)==GoalStatus.STATUS_CANCELED
            future=new.get_result_async(); pump(.2)
            assert len(records)==3 and not future.done()
            arrive(); ref.out_of_combat=True; pump(9.5)
            assert len(records)==3 and not future.done(), '未满十秒不得交还或成功'
            until(lambda:len(records)==4,2.)
            assert not future.done(), '交还但未到最新决策点仍应运行'
            arrive(); until(future.done)
            assert future.result().status==GoalStatus.STATUS_SUCCEEDED
            # 到入口后先确认FOLLOW，模式与机构命令在确认前持续发送。
            ref.out_of_combat=False
            h=submit(3); until(lambda:len(records)==5)
            assert records[-1][0]=='pose'
            assert not modes and not folds
            until(lambda: bool(phases) and phases[-1] == 1)
            arrive(); until(lambda:len(modes)>=3)
            assert set(modes)=={3} and not folds and len(records)==5
            mode=3; until(lambda:len(folds)>=3)
            pump(.2); mode_count=len(modes)
            fold=1; pump(.3)
            assert len(modes)==mode_count and set(folds)=={1}
            assert len(records)==5 and phases[-1]==2
            fold=2; until(lambda:len(records)==6)
            pump(.2); fold_count=len(folds)
            pump(.2); assert len(folds)==fold_count
            kind,traverse_handle,_=records[-1]
            assert kind=='pose'
            pose=traverse_handle.request.pose
            assert abs(pose.pose.position.y-1.)<1e-6
            # 洞内人工新点和决策取消都不能改变当前穿越。
            ref.operator_target_x=12.; ref.operator_target_y=6.
            cancel=h.cancel_goal_async(); until(cancel.done); assert result(h)==GoalStatus.STATUS_CANCELED
            pump(.2); assert len(records)==6 and not traverse_handle.is_cancel_requested
            arrive(); until(lambda:folds.count(2)>=3)
            fold=3; before=len(folds); pump(.3)
            assert len(folds)>before and len(modes)==mode_count
            assert len(records)==6 and phases[-1]==2
            fold=4; until(lambda:modes.count(2)>=3)
            pump(.2); fold_count=len(folds)
            pump(.2)
            assert len(folds)==fold_count and len(records)==6 and phases[-1]==2
            mode=2; until(lambda:len(records)==7)
            pump(.2); mode_count=len(modes)
            pump(.2); assert len(modes)==mode_count
            assert records[-1][0]=='pose'
            p=records[-1][1].request.pose.pose.position
            assert abs(p.x-12.)<1e-6 and abs(p.y-6.)<1e-6
            # 对当前活跃的人工导航目标 (12, 6) 验证：
            # 1) ABORTED 后 B 按退避间隔（默认 2.0 s）自动重发同一目标；
            abort_next=True; records[-1][2].set_result(True)
            until(lambda:len(records)==8, 4.5)
            p_retry=records[-1][1].request.pose.pose.position
            assert abs(p_retry.x-12.)<1e-6 and abs(p_retry.y-6.)<1e-6
            # 2) /navigation_executor/nav_ready 反映桥在线；桥销毁重建后 B 自动续传当前目标。
            until(lambda:bool(nav_readies) and nav_readies[-1] is True)
            old_server=servers.pop(); old_server.destroy()
            until(lambda:bool(nav_readies) and nav_readies[-1] is False, 5.0)
            servers.append(ActionServer(node,NavigateToPose,'/navigate_to_pose',execute_pose,cancel_callback=cancel_nav))
            until(lambda:len(records)==9, 5.0)
            p_reconn=records[-1][1].request.pose.pose.position
            assert abs(p_reconn.x-12.)<1e-6 and abs(p_reconn.y-6.)<1e-6
            arrive()
            # 比赛结束返回取消，独立节点仍在运行。
            end_goal=submit(100); ref.game_progress=5
            assert result(end_goal)==GoalStatus.STATUS_CANCELED
            assert proc.poll() is None
            print('PASS: B ROS action 接受/成功/取消/人工占用/十秒交还/过洞/模式与机构持续发送闭环/ABORTED退避重发/桥重连续传/比赛结束')
        except BaseException:
            log.flush(); log.seek(0); print(log.read(),file=sys.stderr); raise
        finally:
            if proc:
                proc.terminate()
                try: proc.wait(timeout=3)
                except subprocess.TimeoutExpired: proc.kill(); proc.wait()
for server in servers: server.destroy()
client.destroy(); node.destroy_node(); rclpy.shutdown()
