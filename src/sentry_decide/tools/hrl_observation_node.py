#!/usr/bin/env python3
"""10 Hz deployment adapter for raw-v10 five-frame model observations.

This node never emits A/B/C actions. Manager/Worker will consume the identical
policy_contract encoder directly; the JSON output is an inspectable input seam.
"""
import importlib.util
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

_spec = importlib.util.spec_from_file_location('sentry_policy_contract', Path(__file__).with_name('policy_contract.py'))
contract = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(contract)


class HrlObservationNode(Node):
    def __init__(self):
        super().__init__('sentry_hrl_observation')
        self.window = contract.ObservationWindow()
        self.pub = self.create_publisher(String, '/sentry/rl/model_input', 1)
        self.sub = self.create_subscription(String, '/sentry/rl/observation_packet', self.on_input, 1)
        self.timer = self.create_timer(.1, self.sample)
        self.get_logger().info(f'raw float64 model frame={contract.MODEL_DIM}, window={contract.WINDOW_DIM}')

    def on_input(self, msg):
        try:
            self.window.offer(json.loads(msg.data), time.monotonic())
        except (ValueError, TypeError):
            self.window.packet = None
            self.window.clear('malformed_packet')

    def sample(self):
        values = self.window.sample(time.monotonic())
        packet = dict(schema_hash=contract.SCHEMA_HASH, provenance=contract.preprocessing_provenance(),
                      ready=values is not None, reason=self.window.reason,
                      metadata=self.window.last_metadata,
                      jitter_ms=self.window.jitter_ms,
                      observation=values.tolist() if values is not None else None)
        self.pub.publish(String(data=json.dumps(packet, allow_nan=False)))


def main():
    rclpy.init()
    node = HrlObservationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
