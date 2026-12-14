#!/usr/bin/env python3
"""Real A -> B -> decision topics with fitted similarity and mocked Nav2."""
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer
from rm2027_interfaces.action import NavigationTarget
from rm2027_interfaces.msg import RefereeSummary, RefereeState, DecisionInput
from std_msgs.msg import UInt8

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src/sentry_decide/tools'))
import calibrate_tunnel_transform as cal
import policy_contract as contract


def main():
    rclpy.init()
    node = rclpy.create_node('coordinate_chain_test')
    poses, states, goals, observations = [], [], [], []
    node.create_subscription(Odometry, '/sentry_pose', poses.append, 10)
    node.create_subscription(RefereeState, '/referee/state', states.append, 10)
    node.create_subscription(DecisionInput, '/sentry/rl/input', observations.append, 10)
    summary_pub = node.create_publisher(RefereeSummary, '/referee/summary', 10)
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    fold_pub = node.create_publisher(UInt8, '/fold_state', 10)
    mode_pub = node.create_publisher(UInt8, '/chassis_mode', 10)

    def execute(handle):
        goals.append(handle.request.pose)
        handle.succeed()
        return NavigateToPose.Result()
    server = ActionServer(node, NavigateToPose, '/navigate_to_pose', execute)
    client = ActionClient(node, NavigationTarget, '/navigation_executor/navigate')
    # Nontrivial rotation + translation + scale. map origin is a low-side point,
    # not the supply strategic target.
    truth = cal.Similarity(scale=1.025, rotation_rad=math.radians(31), tx=1.0, ty=1.0)
    config = yaml.safe_load((ROOT/'src/sentry_decide/config/decision.yaml').read_text())
    config['geometry'] = str(ROOT/'src/sentry_decide/config/geometry')
    tunnels = cal.load_decision_tunnels(Path(config['geometry'])/'tunnels.yaml')
    points = yaml.safe_load((Path(config['geometry'])/'points.yaml').read_text())['points']
    point = next(p for p in points if p['id'] == 100)
    target = (point['x'], point['y'])
    expected_map = truth.inverse().apply(target)
    base = (2.8, 1.8)
    mate = (3.8, 2.8)
    enemy = (4.8, 3.8)
    target_results = []
    processes = []
    with tempfile.TemporaryDirectory(prefix='coordinate-chain-') as directory:
        directory = Path(directory)
        pairs = [dict(physical_id=f'hole-{i}', decision_tunnel=name,
                      map_center=list(truth.inverse().apply(center)))
                 for i, (name, center) in enumerate(tunnels.items())]
        (directory/'pairs.yaml').write_text(yaml.safe_dump(dict(schema=cal.PAIRS_SCHEMA, pairs=pairs)))
        assert cal.main(['--pairs', str(directory/'pairs.yaml'), '--tunnels',
                         str(Path(config['geometry'])/'tunnels.yaml'), '--output',
                         str(directory/'calibration.yaml')]) == 0
        config['map_calibration'] = 'calibration.yaml'
        (directory/'decision.yaml').write_text(yaml.safe_dump(config))
        try:
            for team in ('red', 'blue'):
                poses.clear(); states.clear(); goals.clear(); observations.clear()
                summary = RefereeSummary()
                summary.referee_alive = True
                # Keep opening in low-HP home recovery (point 100) so it never enters the 153 tunnel while direct B goal 100 is exercised.
                summary.game_progress = 4
                summary.remain_hp = 100; summary.max_hp = 400
                summary.bullet_17_remain = 300
                summary.outpost_r_hp, summary.outpost_b_hp = 321, 263
                summary.outpost_r_control, summary.outpost_b_control = 1, 2
                summary.fortress_r_state, summary.fortress_b_state = 1, 2
                summary.outpost_r_mechanism_time, summary.outpost_b_mechanism_time = 12, 34
                official = lambda p: (28-p[0], 15-p[1]) if team == 'blue' else p
                summary.heavy_x, summary.heavy_y = official(mate)
                summary.standard_3_x, summary.standard_3_y = official(mate)
                summary.standard_4_x, summary.standard_4_y = official(mate)
                summary.enemy_x = [official(enemy)[0]] * 4
                summary.enemy_y = [official(enemy)[1]] * 4
                odom = Odometry(); odom.header.frame_id = 'map'
                odom.pose.pose.position.x, odom.pose.pose.position.y = truth.inverse().apply(base)
                map_yaw = .23
                odom.pose.pose.orientation.z = math.sin(map_yaw/2)
                odom.pose.pose.orientation.w = math.cos(map_yaw/2)
                log = open(directory/f'{team}.log', 'w+')
                # 四进程架构：D/A/B 各自独立进程；A 负责裁判红蓝变换，B 是唯一 /odom 变换方。
                processes = [subprocess.Popen([sys.argv[1], '--ros-args', '-p', f'own_team:={team}',
                    '-p', f'config_file:={directory}/decision.yaml', '-p',
                    f'tree_file:={ROOT}/src/sentry_decide/trees/main.xml'], stdout=log, stderr=log),
                    subprocess.Popen([sys.argv[2], '--ros-args', '-p',
                    f'config:={directory}/decision.yaml'], stdout=log, stderr=log),
                    subprocess.Popen([sys.argv[3], '--ros-args', '-p',
                    f'own_team:={team}'], stdout=log, stderr=log)]
                def pump():
                    summary_pub.publish(summary); odom_pub.publish(odom)
                    fold_pub.publish(UInt8(data=4)); mode_pub.publish(UInt8(data=2))
                    rclpy.spin_once(node, timeout_sec=.02)
                    assert all(p.poll() is None for p in processes), 'node exited'
                def until(predicate):
                    end = time.monotonic()+8
                    while not predicate() and time.monotonic()<end: pump()
                    if not predicate():
                        log.flush(); log.seek(0)
                        raise AssertionError(f"poses={len(poses)} states={len(states)} observations={len(observations)} goals={len(goals)}\n" + log.read())
                until(lambda: poses and states and observations and observations[-1].observation[contract.FEATURE['pose_known']] == 1)
                def close(actual, expected):
                    assert all(abs(a-b)<1e-5 for a,b in zip(actual,expected)), (actual, expected)
                pose = poses[-1].pose.pose
                close((pose.position.x, pose.position.y), base)
                close((pose.orientation.z, pose.orientation.w),
                      (math.sin((map_yaw+truth.rotation_rad)/2), math.cos((map_yaw+truth.rotation_rad)/2)))
                close(observations[-1].observation[contract.FEATURE['pos_x']:contract.FEATURE['pos_y']+1], base)
                close((states[-1].heavy_x, states[-1].heavy_y), mate)
                close((states[-1].enemy_x[0], states[-1].enemy_y[0]), enemy)
                assert states[-1].outpost_own_hp == (263 if team == 'blue' else 321)
                assert states[-1].outpost_enemy_hp == (321 if team == 'blue' else 263)
                assert states[-1].outpost_own_control == (2 if team == 'blue' else 1)
                assert states[-1].fortress_own_state == (2 if team == 'blue' else 1)
                assert states[-1].outpost_own_mechanism_time == (34 if team == 'blue' else 12)
                assert not states[-1].has_operator_target  # Blue (0,0) sentinel stays absent.
                # Exercise a real B action on the low-side supply strategic target.
                summary.game_progress = 4
                until(client.server_is_ready)
                goals.clear()
                future = client.send_goal_async(NavigationTarget.Goal(target_point_id=100))
                until(future.done); assert future.result().accepted
                res_future = future.result().get_result_async()
                until(lambda: res_future.done() and goals)
                close((goals[-1].pose.position.x, goals[-1].pose.position.y), expected_map)
                target_results.append((goals[-1].pose.position.x, goals[-1].pose.position.y))
                # Operator input follows bridge -> A -> B, and reaches the same map goal.
                goals.clear()
                summary.map_target_x, summary.map_target_y = official((3.2, 2.2))
                until(lambda: states[-1].has_operator_target and goals)
                close((states[-1].operator_target_x, states[-1].operator_target_y), (3.2, 2.2))
                close((goals[-1].pose.position.x, goals[-1].pose.position.y), truth.inverse().apply((3.2,2.2)))
                if team == 'blue':
                    summary.map_target_x, summary.map_target_y = 28., 15.
                    until(lambda: states[-1].has_operator_target and
                          states[-1].operator_target_x == 0 and states[-1].operator_target_y == 0)
                for p in processes: p.terminate()
                for p in processes: p.wait(timeout=5)
                processes = []; log.close()
                # Drain old publishers before starting the other faction.
                end=time.monotonic()+.3
                while time.monotonic()<end: rclpy.spin_once(node,timeout_sec=.02)
            close(target_results[0], target_results[1])
            print('PASS: fitted calibration -> B -> decision; A red/blue + operator; identical strategic map goal')
        finally:
            for p in processes:
                if p.poll() is None: p.terminate()
            for p in processes: p.wait(timeout=5)
    server.destroy(); client.destroy(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
