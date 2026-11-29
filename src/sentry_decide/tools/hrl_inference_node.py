#!/usr/bin/env python3
"""Pure HRL 10Hz deployment entry point. No model or contract => no actions."""
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Int32MultiArray
from hrl_runtime import HrlRuntime, TorchScriptPair


class HrlInferenceNode(Node):
    def __init__(self):
        super().__init__('sentry_hrl')
        directory = self.declare_parameter('model_directory', '').value
        self.action_pub = self.create_publisher(Int32MultiArray, '/sentry/rl/decision', 10)
        self.trace_pub = self.create_publisher(String, '/sentry/rl/inference_trace', 10)
        # Explicit point vocabulary is transported by the exported manifest.
        points, model = [], None
        self.startup_error = None
        if directory:
            try:
                metadata = json.loads((Path(directory)/'manifest.json').read_text())
                points = metadata['points']
                import torch
                torch.set_num_threads(1)  # Single-frame CPU inference must not oversubscribe the 100ms loop.
                model = TorchScriptPair(directory, points)
            except (ValueError, KeyError, OSError, ImportError, RuntimeError) as exc:
                self.startup_error = str(exc)
                self.get_logger().error(f'HRL model pair rejected: {exc}')
        # No model: do not invent a vocabulary, policy, action or fallback.
        self.runtime = HrlRuntime(model, points) if model is not None else None
        self.sub = self.create_subscription(String, '/sentry/rl/observation_packet', self.on_input, 1)
        self.timer = self.create_timer(.1, self.sample)

    def on_input(self, message):
        if self.runtime is None:
            return
        try:
            self.runtime.offer(json.loads(message.data), time.monotonic())
        except (ValueError, TypeError, AttributeError):
            self.runtime.window.packet = None
            self.runtime.window.clear('malformed_packet')
            self.runtime.scheduler.reset()

    def sample(self):
        result = self.runtime.step(time.monotonic()) if self.runtime else None
        trace = dict(reason=self.runtime.reason if self.runtime else 'no_model',
                     fault=self.runtime.fault if self.runtime else self.startup_error,
                     decision=result)
        self.trace_pub.publish(String(data=json.dumps(trace, allow_nan=False)))
        if result is not None:
            self.action_pub.publish(Int32MultiArray(data=result['wire']))


def main():
    rclpy.init()
    node = HrlInferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
