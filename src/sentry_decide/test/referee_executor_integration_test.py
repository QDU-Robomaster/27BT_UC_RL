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
    proc = subprocess.Popen([sys.argv[1]], stdout=subprocess.DEVNULL)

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

    summary = RefereeSummary(
        exchanged_bullet_num=3000, exchanged_bullet_times=15,
        exchanged_blood_times=255, current_state=3, posture_strengthened=False,
        referee_alive=True, map_target_x=6.5, map_target_y=7.5,
    )

    def observe():
        previous = len(states)
        summary_pub.publish(summary)
        wait_for(lambda: len(states) > previous)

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
        print('PASS: A uint16 boundaries, ammo FIFO, concurrent slots, replay, '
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
