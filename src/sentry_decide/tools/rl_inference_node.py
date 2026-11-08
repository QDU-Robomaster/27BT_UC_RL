#!/usr/bin/env python3
"""Atomic v6 policy input -> six fixed-vocabulary action heads -> 13 wire integers.

Model bundle: schema_hash, preprocessing, model_torchscript, mean, std, vocabulary.
model(normalized_obs, masks) -> six logit tensors [nav,tunnel,target,fire,ammo,hp].
Load only a trusted, locally supplied TorchScript model bundle.
No model / schema mismatch / stale input / invalid output produces no decisions.
"""
import io
import json
import math
import time
from pathlib import Path

import numpy as np
import importlib.util
_contract_spec = importlib.util.spec_from_file_location("sentry_policy_contract", Path(__file__).with_name("policy_contract.py"))
_contract = importlib.util.module_from_spec(_contract_spec)
_contract_spec.loader.exec_module(_contract)
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Int32MultiArray
from rm2027_interfaces.msg import DecisionInput

_SPEC = json.loads((Path(__file__).resolve().parent.parent / 'config' / 'observation_schema.json').read_text())
SCHEMA_HASH = _SPEC['schema_hash']
OBS_DIM = _SPEC['dimension']
FEATURE = {name: i for i, name in enumerate(_SPEC['features'])}


def parse_mask(data):
    d = list(data)
    if len(d) < 7 or any(x not in (0, 1) for x in d[:4]):
        raise ValueError('invalid mask flags')
    lists, offset = [], 4
    for _ in range(3):
        if offset >= len(d):
            raise ValueError('missing count')
        n = d[offset]
        offset += 1
        if n < 0 or offset + n > len(d):
            raise ValueError('invalid count')
        values = d[offset:offset+n]
        if len(set(values)) != n or any(x < 0 for x in values):
            raise ValueError('invalid IDs')
        lists.append(values)
        offset += n
    if offset != len(d):
        raise ValueError('trailing mask data')
    return d[:4], lists


class RlInferenceNode(Node):
    def __init__(self):
        super().__init__('sentry_rl')
        self.dry_run = self.declare_parameter('dry_run', True).value
        self.device = self.declare_parameter('device', 'cpu').value
        model_path = self.declare_parameter('model', '').value
        self.model = None
        self.packet = None
        self.received_s = 0.0
        self.last_sent = None
        self.pub = self.create_publisher(Int32MultiArray, '/sentry/rl/decision', 10)
        self.create_subscription(DecisionInput, '/sentry/rl/input', self.on_input, 1)
        self.timer = self.create_timer(0.2, self.step)
        if not model_path:
            self.get_logger().warning('No model: fallback remains in control')
            return
        try:
            import torch
            bundle = torch.load(model_path, map_location=self.device, weights_only=True)
            if bundle['schema_hash'] != SCHEMA_HASH:
                raise ValueError('model schema mismatch')
            if bundle.get('preprocessing') != _contract.PREPROCESSING:
                raise ValueError('model preprocessing mismatch')
            _contract.validate_bundle_provenance(bundle)
            self.clip = float(bundle['normalization_clip'])
            if not np.isfinite(self.clip) or self.clip <= 0: raise ValueError('invalid normalization clip')
            self.mean = np.asarray(bundle['mean'], dtype=np.float32)
            self.std = np.asarray(bundle['std'], dtype=np.float32)
            if (self.mean.shape != (OBS_DIM,) or self.std.shape != (OBS_DIM,) or
                    not np.isfinite(self.mean).all() or not np.isfinite(self.std).all() or
                    (self.std <= 0).any()):
                raise ValueError('invalid normalization')
            self.vocab = [list(bundle['vocabulary'][k]) for k in ('points', 'tunnels', 'targets')]
            for ids in self.vocab:
                if len(set(ids)) != len(ids) or any(type(x) is not int or x < 0 for x in ids):
                    raise ValueError('invalid vocabulary')
            if any(t not in _contract.ENEMY_ROLES for t in self.vocab[2]):
                raise ValueError('target vocabulary must use enemy roles, not red/blue IDs')
            self.model = torch.jit.load(io.BytesIO(bundle['model_torchscript']), map_location=self.device).eval()
        except Exception as exc:
            self.get_logger().error(f'Model rejected: {exc}')
            self.model = None

    def on_input(self, msg):
        self.packet = None  # A malformed packet must invalidate the previous cached input.
        if (msg.schema_hash != SCHEMA_HASH or len(msg.observation) != OBS_DIM or
                not all(math.isfinite(v) for v in msg.observation) or
                msg.observation[0] != msg.sequence or msg.sequence > 0x7fffffff):
            return
        try:
            parsed = parse_mask(msg.mask)
        except ValueError:
            return
        self.packet = (msg.sequence, np.asarray(msg.observation, dtype=np.float32), parsed)
        self.received_s = time.monotonic()

    def step(self):
        if self.model is None or self.packet is None or time.monotonic() - self.received_s > 0.25:
            return
        seq, obs, (flags, lists) = self.packet
        if seq == self.last_sent:
            return
        try:
            import torch
            points, tunnels, targets = self.vocab
            allowed_points, allowed_targets, allowed_tunnels = lists
            faction = int(obs[FEATURE["faction"]])
            allowed_targets = _contract.canonical_targets(allowed_targets, faction)
            for allowed, vocab in ((allowed_points, points), (allowed_targets, targets), (allowed_tunnels, tunnels)):
                if not set(allowed) <= set(vocab):
                    raise ValueError('ID missing from fixed model vocabulary')
            posts = []
            for side in ('own', 'enemy'):
                control = obs[FEATURE[f'{side}_outpost_control']]
                # control is relative to our faction: only 2 proves it is not ours.
                posts.append(bool(obs[FEATURE[f'{side}_outpost_known']] == 1 and
                                  obs[FEATURE[f'{side}_outpost_hp']] > 0 and control == 2))
            masks = [[p in allowed_points for p in points]+[True],
                     [t in allowed_tunnels for t in tunnels]+[True],
                     [True]+[t in allowed_targets for t in targets]+[bool(flags[0])]+posts,
                     [True, bool(flags[1])], [True, bool(flags[2])], [True, bool(flags[3])]]
            x = np.clip((_contract.canonical_observation(obs)-self.mean)/self.std, -self.clip, self.clip)
            x[:2] = 0.0
            tensors = tuple(torch.tensor([m], dtype=torch.bool, device=self.device) for m in masks)
            with torch.no_grad():
                logits = self.model(torch.from_numpy(x).unsqueeze(0).to(self.device), tensors)
            if len(logits) != 6:
                raise ValueError('expected six action heads')
            actions = []
            for head, mask in zip(logits, masks):
                scores = head[0].detach().cpu().numpy()
                if scores.shape != (len(mask),) or not np.isfinite(scores).all():
                    raise ValueError('invalid logits')
                actions.append(int(np.argmax(np.where(mask, scores, -np.inf))))
            nav, tunnel, target, fire, ammo, hp = actions
            point = points[nav] if nav < len(points) else -1
            hole = tunnels[tunnel] if tunnel < len(tunnels) else -1
            free = target == len(targets)+1
            post = target-len(targets)-2
            kind = 2 if post >= 0 else 1 if 1 <= target <= len(targets) else 0
            target_id = post if kind == 2 else _contract.official_target(targets[target-1], faction) if kind == 1 else 0
            fire = int(bool(fire and flags[1] and (kind or free)))
            wire = [point, hole, kind, target_id, fire, int(free), 0, 0, 0, 0, seq, ammo, hp]
            self.last_sent = seq
            if self.dry_run:
                self.get_logger().info(f'[shadow] {wire}')
            else:
                self.pub.publish(Int32MultiArray(data=wire))
        except Exception as exc:
            self.get_logger().error(f'Inference rejected: {exc}')


def main():
    rclpy.init()
    node = RlInferenceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
