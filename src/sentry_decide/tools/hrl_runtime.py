"""Paired Manager/Worker deployment inference, independent of ROS and training."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import numpy as np
import policy_contract as observation
import hrl_goals as goals
from hrl_actions import ActionDecoder, categorical, manifest_hash, parse_mask


class TorchScriptPair:
    """Load one atomically exported, hashed pair; never manufacture a policy."""
    def __init__(self, directory, points):
        import torch
        self.torch = torch
        root = Path(directory)
        metadata = json.loads((root/'manifest.json').read_text())
        if points != goals.POINT_IDS or metadata.get('points') != points:
            raise ValueError('model must use the complete ordered current point vocabulary')
        decoder = ActionDecoder(points)
        observation.validate_bundle_provenance(metadata)
        expected = dict(format='sentry-hrl-torchscript-v1', goal_sha256=goals.GOAL_HASH,
                        action_sha256=manifest_hash(decoder.manifest),
                        point_table_sha256=goals.CATALOG['point_table_sha256'],
                        input_dim=goals.INPUT_DIM, hidden=[256, 256], activation='SiLU',
                        conditional_embedding_dim=16)
        if any(metadata.get(k) != v for k,v in expected.items()):
            raise ValueError('HRL pair manifest/architecture mismatch')
        if not isinstance(metadata.get('pair_id'), str) or not metadata['pair_id']:
            raise ValueError('missing atomic policy pair ID')
        self.identity = metadata['pair_id']
        modules = []
        for name in ('manager', 'worker'):
            path = root/(name+'.pt')
            if hashlib.sha256(path.read_bytes()).hexdigest() != metadata.get(name+'_sha256'):
                raise ValueError('model pair file checksum mismatch')
            module = torch.jit.load(str(path), map_location='cpu').eval()
            params = list(module.parameters())+list(module.buffers())
            if not params or any(p.is_floating_point() and p.dtype != torch.float64 for p in params):
                raise ValueError('both exported policies must already be float64')
            modules.append(module)
        self.manager_module, self.worker_module = modules

    def _input(self, values):
        if values.dtype != np.float64 or values.shape != (goals.INPUT_DIM,):
            raise ValueError('model input dtype/shape mismatch')
        return self.torch.from_numpy(values.copy()).unsqueeze(0)

    def _array(self, tensor, shape):
        if not isinstance(tensor, self.torch.Tensor) or tensor.dtype != self.torch.float64 or tuple(tensor.shape) != shape or not self.torch.isfinite(tensor).all():
            raise ValueError('model returned invalid dtype, shape or nonfinite outputs')
        return tensor.detach().cpu().numpy()

    def manager(self, values):
        with self.torch.no_grad():
            logits, value = self.manager_module(self._input(values))
        return self._array(logits, (1, 12))[0], float(self._array(value, (1,))[0])

    def worker(self, values):
        with self.torch.no_grad():
            hidden, value = self.worker_module.encode(self._input(values))
        self._array(hidden, (1, 256))
        value = float(self._array(value, (1,))[0])
        def scores(head, prefix):
            from hrl_actions import HEADS
            prefix_tensor = self.torch.tensor([prefix], dtype=self.torch.int64)
            with self.torch.no_grad():
                logits = self.worker_module.head(hidden, HEADS.index(head), prefix_tensor)
            if logits.ndim != 2 or logits.shape[0] != 1:
                raise ValueError('Worker logits shape mismatch')
            return self._array(logits, tuple(logits.shape))[0]
        return scores, value


class HrlRuntime:
    def __init__(self, model, points):
        self.model = model
        self.decoder = ActionDecoder(points)
        self.scheduler = goals.GoalScheduler()
        self.window = observation.ObservationWindow()
        self.identity = None
        self.reason = 'startup'
        self.fault = None

    def offer(self, packet, received_s):
        # Goal cannot survive even a brief observed interruption between samples.
        reset = (not packet.get('frame_valid') or packet.get('navigation_phase') == 3)
        identity = tuple(packet.get(k) for k in ('producer_instance', 'decision_epoch', 'match_generation'))
        if self.identity is not None and identity != self.identity:
            reset = True
        try:
            self.window.offer(packet, received_s)
        except ValueError:
            self.scheduler.reset()
            raise
        if reset:
            self.scheduler.reset()
        self.identity = identity

    def step(self, now_s):
        values = self.window.sample(now_s)
        if values is None:
            # A discontinuity that leaves a first new frame still invalidates Goal.
            self.scheduler.reset()
            self.reason = self.window.reason
            return None
        if self.fault:
            self.reason = 'model_fault_latched'
            return None
        if self.model is None:
            self.reason = 'no_model'
            return None
        packet = self.window.packet
        if goals.value(self.window.last_raw, 'alive') != 1:
            self.scheduler.reset()
            self.reason = 'robot_inactive'
            return None
        legality = packet.get('legality')
        if not isinstance(legality, dict) or legality.get('a_ready') is not True:
            self.scheduler.reset()
            self.reason = 'legality_unavailable'
            return None
        opening = packet.get('opening')
        if not isinstance(opening, dict) or opening.get('free_decision') is not True:
            # The approved fixed opening cannot be replaced by a generic greedy
            # route. No unverified route or fabricated first-destruction evidence.
            self.scheduler.reset()
            self.reason = 'fixed_opening_not_verified'
            return None
        raw = observation.canonical_observation(self.window.last_raw)
        # canonical raw IDs have become roles; action decoder uses official raw IDs
        # only from the effective atomic mask synced with fresh aim/track state.
        effective_mask = self.window.last_metadata['mask']
        _, (points, _, _) = parse_mask(effective_mask)
        manager_record = None
        state_before = deepcopy(self.scheduler.__dict__)
        def select(input_goal, legal_goals):
            nonlocal manager_record
            model_values = goals.model_input(values, input_goal)
            logits, value = self.model.manager(model_values)
            if not np.isfinite(value):
                raise ValueError('nonfinite Manager value')
            chosen, logp = categorical(logits, sorted(goals.GOALS), legal_goals)
            manager_record = dict(input_goal=input_goal, goal=chosen, legal_goals=legal_goals,
                                  logp=logp, value=value)
            return chosen
        try:
            scheduled = self.scheduler.advance(raw, points, select)
            if not scheduled['goal']:
                self.reason = scheduled['reason']
                return None
            logits, worker_value = self.model.worker(goals.model_input(values, scheduled['goal']))
            if not np.isfinite(worker_value):
                raise ValueError('nonfinite Worker value')
            decoded = self.decoder.decode(raw, effective_mask, legality, scheduled['goal'], logits)
        except (ValueError, RuntimeError, TypeError, KeyError, IndexError, AttributeError, OverflowError, FloatingPointError) as exc:
            self.scheduler.__dict__ = state_before
            self.fault = str(exc)
            self.reason = 'model_or_contract_fault'
            return None
        if manager_record:
            manager_record['trigger'] = scheduled['manager']['trigger']
        self.reason = 'ready'
        return dict(sequence=packet['sequence'], policy_pair=self.model.identity,
                    manager=manager_record, worker=dict(goal=scheduled['goal'], value=worker_value,
                    logp=decoded['logp'], factors=decoded['factors']), wire=decoded['wire'],
                    metadata=deepcopy(self.window.last_metadata))
