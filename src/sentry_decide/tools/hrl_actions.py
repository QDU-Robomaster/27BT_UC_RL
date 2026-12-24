"""Conditional full-action decoder. Returns the exact sampled factors and wire.

The caller provides logits; this module never substitutes a preferred action.
"""
import hashlib
import json
import math
import numpy as np
import policy_contract as obs
import hrl_goals as goals

ACTION_VERSION = 'hrl-action-v1'
HEADS = ('ammo_mode', 'local_ammo_units', 'heal_mode', 'posture', 'nav_mode', 'target_point',
         'route_0', 'route_1', 'route_2', 'route_3', 'target_type', 'target_id', 'fire', 'free_fire')


def parse_mask(mask):
    if len(mask) < 7 or any(type(x) is not int for x in mask) or any(x not in (0, 1) for x in mask[:4]):
        raise ValueError('malformed action mask')
    offset, lists = 4, []
    for _ in range(3):
        if offset >= len(mask) or mask[offset] < 0:
            raise ValueError('malformed ID list')
        n = mask[offset]; ids = mask[offset+1:offset+1+n]
        if len(ids) != n or len(set(ids)) != n or any(x < 0 for x in ids):
            raise ValueError('invalid mask IDs')
        lists.append(sorted(ids)); offset += n+1
    if offset != len(mask):
        raise ValueError('trailing mask')
    return mask[:4], lists


def action_manifest(points):
    points = sorted(points)
    if not points or len(points) != len(set(points)) or any(type(p) is not int or p < 0 for p in points):
        raise ValueError('invalid point vocabulary')
    return dict(version=ACTION_VERSION, points=points, head_order=list(HEADS),
                vocabulary=dict(ammo_mode=[0, 1, 2], local_ammo_units=list(range(1, 6554)),
                                heal_mode=[0, 1], posture=list(range(7)), nav_mode=[0, 1],
                                target_point=points, route=[-1]+points, target_type=[0, 1, 2],
                                target_id=[0, 1, 3, 4, 7], fire=[0, 1], free_fire=[0, 1]),
                inactive=0, route_stop=-1, dtype='float64', conditional_embedding_dim=16)


def manifest_hash(manifest):
    return hashlib.sha256(json.dumps(manifest, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def categorical(scores, vocabulary, allowed, deterministic=True, rng=None):
    if not deterministic and rng is None:
        raise ValueError('sampling requires an explicit caller-owned RNG')
    scores = np.asarray(scores)
    if scores.dtype != np.float64 or scores.shape != (len(vocabulary),) or not np.isfinite(scores).all():
        raise ValueError('nonfinite, wrong dtype or wrong-size logits')
    legal = np.asarray([v in allowed for v in vocabulary], dtype=bool)
    if not legal.any():
        raise ValueError('empty conditional distribution')
    logits = np.where(legal, scores, -np.inf)
    maximum = logits.max()
    weights = np.exp(logits-maximum); probabilities = weights/weights.sum()
    index = int(np.argmax(logits)) if deterministic else int(rng.choice(len(vocabulary), p=probabilities))
    return vocabulary[index], float(logits[index]-maximum-math.log(weights.sum()))


class ActionDecoder:
    def __init__(self, points):
        self.manifest = action_manifest(points)
        self.vocab = self.manifest['vocabulary']

    def decode(self, raw, mask, legality, goal_id, logits, *, deterministic=True, rng=None, saved=None):
        """logits(head, prefix_indices) sees only this A/B/C branch's prefix.

        A saved prefix can be rescored exactly; STOP and conditionally inactive
        fields have no extra probability factor. Embedding indices are fixed by
        the manifest, not raw IDs or whichever IDs happened to be observed.
        """
        sequence = goals.value(raw, 'seq')
        if sequence != int(sequence) or not 1 <= sequence <= 2147483647 or goal_id not in goals.GOALS:
            raise ValueError('action sequence/Goal cannot be expressed on int32 wire')
        flags, (points, targets, _) = parse_mask(mask)
        if not set(points).issubset(self.manifest['points']):
            raise ValueError('new point ID absent from model vocabulary')
        if not isinstance(legality, dict) or legality.get('version') != 1 or legality.get('a_ready') is not True or legality.get('local_ammo_eligibility_known') is not True:
            raise ValueError('A legality contract unavailable')
        required = ('purchase_busy', 'can_remote_ammo', 'can_remote_heal', 'local_ammo_available',
                    'remote_ammo_count', 'remote_hp_count', 'local_ammo_total', 'posture_allowed')
        if any(key not in legality for key in required):
            raise ValueError('incomplete A legality')
        for key in ('purchase_busy', 'can_remote_ammo', 'can_remote_heal', 'local_ammo_available'):
            if type(legality[key]) is not bool:
                raise ValueError('unknown A eligibility')
        coins = goals.value(raw, 'coins'); allowance = goals.value(raw, 'team_allowance_exchangeable')
        match_time = goals.value(raw, 't_match_s')
        counts = [legality[key] for key in ('remote_ammo_count', 'remote_hp_count', 'local_ammo_total')]
        if coins < 0 or allowance < 0 or match_time < 0 or any(type(v) is not int or not 0 <= v <= 65535 for v in counts):
            raise ValueError('unknown shared resource/counter')
        available = not legality['purchase_busy'] and goals.value(raw, 'alive') == 1
        factors, prefix, choices = [], [], {}
        saved_factors = list(saved) if saved is not None else None
        def pick(head, vocab_name, allowed):
            vocabulary = self.vocab[vocab_name]
            scores = logits(head, list(prefix))
            if saved_factors is None:
                value, logp = categorical(scores, vocabulary, allowed, deterministic, rng)
            else:
                if len(factors) >= len(saved_factors):
                    raise ValueError('saved action missing factor')
                record = saved_factors[len(factors)]
                value = record['value']
                if record['head'] != head or value not in allowed:
                    raise ValueError('saved factor does not match conditional path')
                scores = np.asarray(scores)
                # Evaluate the old value under the current masked distribution.
                _, _ = categorical(scores, vocabulary, allowed)
                legal_scores = np.array([scores[i] for i,v in enumerate(vocabulary) if v in allowed])
                maximum = legal_scores.max()
                logp = float(scores[vocabulary.index(value)]-maximum-np.log(np.exp(legal_scores-maximum).sum()))
            factors.append(dict(head=head, value=value, logp=logp,
                                prefix_indices=list(prefix), vocab_name=vocab_name,
                                allowed_indices=[i for i,v in enumerate(vocabulary) if v in allowed]))
            prefix.append(vocabulary.index(value))
            choices[head] = value
            return value
        ammo_allowed = [0]
        if available and flags[2] and legality['can_remote_ammo'] and counts[0] < 65535 and coins >= 150 and allowance >= 100:
            ammo_allowed.append(1)
        max_units = int(min(coins//10, allowance//10, (65535-counts[2])//10, 6553))
        if available and legality['local_ammo_available'] and max_units >= 1:
            ammo_allowed.append(2)
        ammo = pick('ammo_mode', 'ammo_mode', ammo_allowed)
        units = pick('local_ammo_units', 'local_ammo_units', range(1, max_units+1)) if ammo == 2 else 0
        remaining = coins - (150 if ammo == 1 else 10*units if ammo == 2 else 0)
        hp_cost = 50+math.ceil(min(match_time, 420)/60*20)
        heal = pick('heal_mode', 'heal_mode', [0, 1] if available and flags[3] and legality['can_remote_heal'] and counts[1] < 65535 and remaining >= hp_cost else [0])
        postures = legality['posture_allowed']
        if not isinstance(postures, list) or any(type(p) is not int or p not in range(1, 7) for p in postures):
            raise ValueError('invalid posture mask')
        posture = pick('posture', 'posture', [0]+(postures if available else []))
        prefix.clear()  # A/B/C branches are parallel, not mutually conditioned.
        finals = goals.endpoints(goal_id, points, raw)
        nav = pick('nav_mode', 'nav_mode', [0, 1] if finals else [1])
        target = pick('target_point', 'target_point', finals) if nav == 0 else -1
        route = []
        if nav == 0:
            # route_0 is locked to STOP: the training executor never ran
            # route_point_ids, so emitting waypoints would desync training from
            # the production B executor. Wire slots stay for protocol compat.
            pick('route_0', 'route', [-1])
        prefix.clear()
        faction = obs._faction(goals.value(raw, 'faction'))
        roles = obs.canonical_targets(targets, faction)
        posts = [i for i, side in enumerate(('own', 'enemy')) if goals.value(raw, side+'_outpost_known') == 1 and
                 goals.value(raw, side+'_outpost_hp') > 0 and goals.value(raw, side+'_outpost_control') == 2]
        kind = pick('target_type', 'target_type', [0]+([1] if roles else [])+([2] if posts else []))
        entity = pick('target_id', 'target_id', roles if kind == 1 else posts) if kind else 0
        # Fire can be sampled for NONE only if a legal free_fire=1 completion exists.
        fire = pick('fire', 'fire', [0, 1] if flags[1] and (kind or flags[0]) else [0])
        free = pick('free_fire', 'free_fire', [1] if fire and not kind else [0, 1] if (not kind and flags[0]) else [0])
        wire_entity = obs.official_target(entity, faction) if kind == 1 else entity
        wire = [1, int(goals.value(raw, 'seq')), goal_id, ammo, units, heal, posture,
                nav, target, len(route), *route, *([0]*(4-len(route))), kind, wire_entity, fire, free]
        if saved_factors is not None and len(factors) != len(saved_factors):
            raise ValueError('saved action contains inactive factors')
        joint_logp = sum(f['logp'] for f in factors)
        if not np.isfinite(joint_logp) or any(not np.isfinite(f['logp']) for f in factors):
            raise ValueError('nonfinite conditional action probability')
        return dict(wire=wire, factors=factors, logp=joint_logp,
                    action_sha256=manifest_hash(self.manifest))
