"""Shared train/deploy preprocessing. ROS wire remains referee-field v8-103.

Model input is own-side canonical: rotate blue positions/displacements by pi,
normalize robot IDs to roles, zero metadata and faction. Unknown values stay unknown.
"""
import hashlib
import json
from pathlib import Path
import numpy as np

SPEC = json.loads((Path(__file__).resolve().parent.parent/'config/observation_schema.json').read_text())
SCHEMA_HASH = SPEC['schema_hash']
OBS_DIM = SPEC['dimension']
FEATURE = {name: i for i,name in enumerate(SPEC['features'])}
PREPROCESSING = 'referee-to-own-v3'
ENEMY_ROLES = (1, 3, 4, 7)


# Pin preprocessing semantics and feature order, not merely a manually assigned label.
PREPROCESSING_FINGERPRINT = hashlib.sha256(
    Path(__file__).read_bytes() +
    (Path(__file__).resolve().parent.parent/'config/observation_schema.json').read_bytes()
).hexdigest()


def _integer(value, label):
    if isinstance(value, (bool, np.bool_)) or not np.isfinite(value) or int(value) != value:
        raise ValueError(f'invalid {label}')
    return int(value)


def _faction(value):
    faction = _integer(value, 'faction')
    if faction not in (1, 2):
        raise ValueError('unknown faction: cannot resolve own-side coordinates')
    return faction


def _enemy_role(robot_id, faction):
    robot = _integer(robot_id, 'robot ID')
    role = robot-(100 if faction == 1 else 0)
    if role not in (*ENEMY_ROLES, 6):
        raise ValueError('ID is not an enemy robot')
    return role


def sanitize_observation(raw):
    """Discard only known enemy aerial tracks; compact surviving ground tracks.

    Unknown/own IDs still reject the packet: they indicate a broken identity
    contract. Filtering one valid aerial track must not discard all ground data.
    """
    x = np.asarray(raw, dtype=np.float64).copy()
    if x.shape != (OBS_DIM,) or not np.isfinite(x).all():
        raise ValueError('invalid observation')
    faction = _faction(x[FEATURE['faction']])
    count = _integer(x[FEATURE['aim_count']], 'aim count')
    if not 0 <= count <= 5:
        raise ValueError('invalid aim count')
    tracks = []
    for i in range(count):
        offset = FEATURE[f'aim_{i}_tracking']
        tracking = _integer(x[offset], 'tracking flag')
        if tracking not in (0, 1):
            raise ValueError('invalid tracking flag')
        if not tracking:
            continue
        role = _enemy_role(x[offset+1], faction)
        if role == 6:
            continue
        if x[offset+2] < 0:
            raise ValueError('invalid target distance')
        tracks.append(x[offset:offset+4].copy())
    for i in range(5):
        offset = FEATURE[f'aim_{i}_tracking']
        x[offset:offset+4] = tracks[i] if i < len(tracks) else (0, -1, -1, -1)
    x[FEATURE['aim_count']] = len(tracks)
    return x


def canonical_observation(raw):
    x = sanitize_observation(raw)
    faction = _faction(x[FEATURE['faction']])
    if faction == 2:
        if x[FEATURE['pose_known']] == 1:
            x[FEATURE['pos_x']] = 28-x[FEATURE['pos_x']]
            x[FEATURE['pos_y']] = 15-x[FEATURE['pos_y']]
        for prefix in ['mate_1','mate_3','mate_4','enemy_1','enemy_3','enemy_4','enemy_7']:
            known = prefix+('_position_known' if prefix.startswith('mate') else '_known')
            if x[FEATURE[known]] == 1:
                for axis in ('dx_map','dy_map'): x[FEATURE[prefix+'_'+axis]] *= -1
    for i in range(5):
        if x[FEATURE[f'aim_{i}_tracking']] == 1:
            robot = int(x[FEATURE[f'aim_{i}_robot_id']])
            role = robot-(100 if faction == 1 else 0)
            if role not in ENEMY_ROLES: raise ValueError('aim ID is not an enemy ground robot')
            x[FEATURE[f'aim_{i}_robot_id']] = role
    x[:2] = 0
    x[FEATURE['faction']] = 0
    return x.astype(np.float32)


def canonical_targets(ids, faction):
    faction = _faction(faction)
    roles = [_enemy_role(robot, faction) for robot in ids]
    if len(set(roles)) != len(roles):
        raise ValueError('duplicate targets')
    return [role for role in roles if role != 6]


def official_target(role, faction):
    if role not in ENEMY_ROLES or faction not in (1,2): raise ValueError('invalid role/faction')
    return role+(100 if faction == 1 else 0)


def preprocessing_provenance():
    """Expected production input metadata; tensor provenance is checked in training."""
    return dict(origin='ros-decision-input', schema_hash=SCHEMA_HASH,
                preprocessing=PREPROCESSING,
                contract_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                preprocessing_fingerprint=PREPROCESSING_FINGERPRINT)


def normalization_digest(mean, std, clip):
    """Hash the actual transported statistics before float32 inference conversion."""
    mean = np.asarray(mean, dtype=np.float64)
    std = np.asarray(std, dtype=np.float64)
    if (mean.shape != (OBS_DIM,) or std.shape != (OBS_DIM,) or
            not np.isfinite(mean).all() or not np.isfinite(std).all() or
            (std <= 0).any() or not np.isfinite(clip) or clip <= 0):
        raise ValueError('invalid normalization')
    payload = dict(mean=mean.tolist(), std=std.tolist(), normalization_clip=float(clip))
    return hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def validate_bundle_provenance(bundle):
    if bundle.get('input_provenance') != preprocessing_provenance():
        raise ValueError('model input provenance mismatch; revalidate and export')
    updates = bundle.get('ppo_updates')
    if isinstance(updates, bool) or not isinstance(updates, int) or updates <= 0:
        raise ValueError('model has no completed production PPO update')
    count = bundle.get('normalization_count')
    if isinstance(count, bool) or not isinstance(count, (int, float)) or not np.isfinite(count) or count <= 0:
        raise ValueError('model has no validated normalization samples')
    expected = normalization_digest(bundle['mean'], bundle['std'], bundle['normalization_clip'])
    if bundle.get('normalization_sha256') != expected:
        raise ValueError('model normalization provenance mismatch')
