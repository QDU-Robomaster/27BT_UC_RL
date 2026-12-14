#!/usr/bin/env python3
"""Exercise A over real ROS topics: uint16 counters, FIFO, replay, posture, timeout."""
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rm2027_interfaces.msg import (
    RefereeIntent, RefereeResult, RefereeState, RefereeSummary, SentryCommand,
)


def main():
    rclpy.init()
    node = Node('referee_executor_integration_test')
    commands, results, states = [], [], []
    node.create_subscription(SentryCommand, '/ref_tx', commands.append, 100)
    node.create_subscription(RefereeResult, '/referee/result', results.append, 100)
    node.create_subscription(RefereeState, '/referee/state', states.append, 10)
    summary_pub = node.create_publisher(RefereeSummary, '/referee/summary', 10)
    intent_pub = node.create_publisher(RefereeIntent, '/referee/intent', 10)
    proc = subprocess.Popen([sys.argv[1], "--ros-args", "-p", "own_team:=red"], stdout=subprocess.DEVNULL)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            assert proc.poll() is None, 'A exited unexpectedly'

    def wait_for(predicate, seconds=2.0):
        end = time.monotonic() + seconds
        while not predicate():
            assert time.monotonic() < end, 'topic condition timed out'
            spin(0.02)

    summary = RefereeSummary()
    # Exercise the complete generated message, including arrays and signed fields.
    for index, (name, kind) in enumerate(summary.get_fields_and_field_types().items()):
        if '[' in kind:
            value = [float(index + i) if kind.startswith('float') else index + i for i in range(4)]
        elif kind == 'boolean':
            value = bool(index % 2)
        elif kind == 'float':
            value = index + 0.25
        else:
            value = index + 1
        setattr(summary, name, value)
    summary.exchanged_bullet_num = 3000
    summary.exchanged_bullet_times = 15
    summary.exchanged_blood_times = 255
    summary.current_state = 3
    summary.game_progress = 4
    summary.posture_strengthened = False
    summary.referee_alive = True
    summary.self_17mm_barrel_heat = 0
    summary.self_shooter_barrel_heat_limit = 320
    summary.self_shooter_barrel_cooling_value = 50
    summary.self_cooling_buff = 120
    summary.map_target_x, summary.map_target_y = 6.5, 7.5
    summary.can_remote_heal = False
    summary.can_remote_ammo = False
    summary.enemy_hp = [65535, 400, 0, 700]
    summary.enemy_bullet_17_remain = [123, 65535, 0, 400]
    summary.enemy_major_status = [255, 0, 1, 3]
    summary.enemy_sentry_posture = 255
    summary.total_damage_ally = 4294967295
    summary.r_mechanism_time = -2147483648
    summary.outpost_r_mechanism_time = 1234
    summary.latest_event_id = 7
    summary.latest_event_param_1 = 2
    summary.latest_event_param_2 = 0

    def assert_projection(state):
        def own_name(name):
            if name.startswith('r_'): return 'own_' + name[2:]
            if name.startswith('b_'): return 'enemy_' + name[2:]
            return name.replace('_r_', '_own_').replace('_b_', '_enemy_')
        for name in set(summary.get_fields_and_field_types()) - {'map_target_x', 'map_target_y'}:
            actual, expected = getattr(state, own_name(name)), getattr(summary, name)
            if hasattr(expected, '__len__'):
                assert list(actual) == list(expected), name
            else:
                assert actual == expected, name
        assert state.has_operator_target
        assert (state.operator_target_x, state.operator_target_y) == (summary.map_target_x, summary.map_target_y)
        for name in dir(RefereeSummary):
            if name.startswith('EVENT_'):
                assert getattr(RefereeState, name) == getattr(RefereeSummary, name), name

    def observe():
        previous = len(states)
        summary_pub.publish(summary)
        wait_for(lambda: len(states) > previous)
        assert_projection(states[-1])

    def result_for(request_id):
        return next((r for r in reversed(results) if r.request_id == request_id), None)

    try:
        wait_for(lambda: summary_pub.get_subscription_count() and
                 intent_pub.get_subscription_count())
        spin(0.15)
        assert not commands, 'must wait for initial cumulative baseline'
        observe()
        wait_for(lambda: commands)
        assert not hasattr(states[-1], 'map_target_x')
        assert states[-1].exchanged_blood_times == 255

        # Eligibility is false: A still executes decision intents without adding a gate.
        # Ammo operations share a FIFO; HP and posture progress concurrently.
        remote = RefereeIntent(request_id=1, operation=RefereeIntent.REMOTE_AMMO)
        intent_pub.publish(remote)
        intent_pub.publish(remote)
        intent_pub.publish(RefereeIntent(request_id=2, operation=RefereeIntent.LOCAL_AMMO,
                                        ammo_amount=50))
        intent_pub.publish(RefereeIntent(request_id=3, operation=RefereeIntent.REMOTE_HP))
        intent_pub.publish(RefereeIntent(request_id=4, operation=RefereeIntent.POSTURE,
                                        posture=2, strengthened=True))
        wait_for(lambda: commands[-1].remote_buy_bullet_times == 16 and
                 commands[-1].remote_buy_hp_times == 256 and commands[-1].state == 5)
        assert commands[-1].buy_bullet_num == 3000, 'local ammo must remain queued'
        assert result_for(1) is None and result_for(3) is None
        summary.exchanged_bullet_times = 16
        summary.exchanged_blood_times = 256
        summary.current_state = 2
        summary.posture_strengthened = True
        observe()
        wait_for(lambda: all(result_for(i) is not None for i in (1, 3, 4)))
        for i in (1, 3, 4):
            assert result_for(i).status == RefereeResult.SUCCEEDED
        wait_for(lambda: commands[-1].buy_bullet_num == 3050)
        summary.exchanged_bullet_num = 3050
        observe()
        wait_for(lambda: result_for(2) is not None)
        assert result_for(2).target_value == 3050
        assert result_for(2).status == RefereeResult.SUCCEEDED

        # Completed ID replay never buys a second time.
        previous = len(results)
        intent_pub.publish(remote)
        wait_for(lambda: len(results) > previous)
        spin(0.1)
        assert commands[-1].remote_buy_bullet_times == 16
        assert result_for(1).target_value == 16

        # Full uint16 values propagate, and 65535+1 fails without wrapping.
        summary.exchanged_bullet_times = 65534
        observe()
        intent_pub.publish(RefereeIntent(request_id=5, operation=RefereeIntent.REMOTE_AMMO))
        wait_for(lambda: commands[-1].remote_buy_bullet_times == 65535)
        summary.exchanged_bullet_times = 65535
        observe()
        wait_for(lambda: result_for(5) is not None)
        assert result_for(5).status == RefereeResult.SUCCEEDED
        mark = len(commands)
        intent_pub.publish(RefereeIntent(request_id=6, operation=RefereeIntent.REMOTE_AMMO))
        wait_for(lambda: result_for(6) is not None)
        assert result_for(6).status == RefereeResult.FAILED
        spin(0.1)
        assert all(c.remote_buy_bullet_times == 65535 for c in commands[mark:])

        # A stale count cannot confirm an unacknowledged exchange; late feedback
        # does not rewrite its terminal result or create another request.
        intent_pub.publish(RefereeIntent(request_id=7, operation=RefereeIntent.REMOTE_HP))
        wait_for(lambda: commands[-1].remote_buy_hp_times == 257)
        wait_for(lambda: result_for(7) is not None)
        assert result_for(7).status == RefereeResult.FAILED
        summary.exchanged_blood_times = 257
        observe()
        assert result_for(7).status == RefereeResult.FAILED
        # Match end closes every slot and queued request, while telemetry continues.
        for request in (
            RefereeIntent(request_id=8, operation=RefereeIntent.REMOTE_HP),
            RefereeIntent(request_id=9, operation=RefereeIntent.LOCAL_AMMO, ammo_amount=10),
            RefereeIntent(request_id=10, operation=RefereeIntent.LOCAL_AMMO, ammo_amount=20),
            RefereeIntent(request_id=11, operation=RefereeIntent.POSTURE, posture=1),
        ):
            intent_pub.publish(request)
        wait_for(lambda: commands[-1].remote_buy_hp_times == 258 and commands[-1].state == 1)
        summary.game_progress = 5
        observe()
        wait_for(lambda: all(result_for(i) is not None for i in range(8, 12)))
        assert all(result_for(i).status == RefereeResult.FAILED for i in range(8, 12))
        spin(.1)  # Drain already published commands before checking silence.
        mark = len(commands)
        observe()
        intent_pub.publish(RefereeIntent(request_id=12, operation=RefereeIntent.REMOTE_HP))
        wait_for(lambda: result_for(12) is not None)
        spin(.2)
        assert len(commands) == mark, 'no commands after match end'
        summary.game_progress = 1
        summary.exchanged_bullet_num = 0
        summary.exchanged_bullet_times = 0
        summary.exchanged_blood_times = 0
        summary.current_state = 3
        summary.posture_strengthened = False
        observe()
        spin(.1)
        assert len(commands) == mark, 'prematch must not resume old tasks'
        summary.game_progress = 4
        observe()
        wait_for(lambda: len(commands) > mark)
        assert commands[-1].buy_bullet_num == commands[-1].remote_buy_bullet_times == commands[-1].remote_buy_hp_times == 0
        assert commands[-1].state == 3
        # current_state == 0 with posture_strengthened=True must encode state=0, never 3
        summary.current_state = 0
        summary.posture_strengthened = True
        mark_zero = len(commands)
        observe()
        wait_for(lambda: len(commands) > mark_zero)
        assert commands[-1].state == 0, f'expected state=0 for unknown current_state, got {commands[-1].state}'
        summary.current_state = 3
        summary.posture_strengthened = False
        observe()
        intent_pub.publish(RefereeIntent(request_id=13, operation=RefereeIntent.REMOTE_HP))
        wait_for(lambda: commands[-1].remote_buy_hp_times == 1)
        intent_pub.publish(RefereeIntent(request_id=8, operation=RefereeIntent.REMOTE_HP))
        spin(.1)
        assert commands[-1].remote_buy_hp_times == 1, 'old ID cannot reopen a task'
        print('PASS: A match reset, uint16 boundaries, ammo FIFO, concurrent slots, replay, '
              'posture/readback projection and late timeout feedback')
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=3)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
