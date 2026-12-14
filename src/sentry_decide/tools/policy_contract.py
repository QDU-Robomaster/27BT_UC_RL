"""Shared v11 (RL I/O v2) train/deploy input encoding. Raw float64; no normalization.

Only deployment-visible fields in the pinned manifest enter the model. Transport
identity, clocks, source ages and control ownership stay outside model features.
"""
import ast
from collections import deque
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import numpy as np

_SCHEMA_PATH = Path(__file__).resolve().parent.parent/'config/observation_schema.json'
SPEC = json.loads(_SCHEMA_PATH.read_text())
SCHEMA_HASH = SPEC['schema_hash']
OBS_DIM = SPEC['dimension']
FEATURE = {name: i for i, name in enumerate(SPEC['features'])}
PREPROCESSING = SPEC['preprocessing']
MANIFEST_HASH = hashlib.sha256(_SCHEMA_PATH.read_bytes()).hexdigest()
PREPROCESSING_FINGERPRINT = hashlib.sha256(Path(__file__).read_bytes()+_SCHEMA_PATH.read_bytes()).hexdigest()
ENEMY_ROLES = (1, 3, 4, 7)
FIELDS = SPEC['field_manifest']

_ENCODER_SYMBOLS = (
    '_validate_manifest', '_integer', '_faction', '_enemy_role',
    'canonical_targets', 'official_target', '_valid_number',
    'canonical_observation', '_output_names', 'encode_observation',
    'ObservationWindow',
)
_COMPATIBLE_PREPROCESSING_FINGERPRINTS = {
    'dbafcacefd810c7ea914d13bb731f9f72490b06cfb01664d6af5bd6efc9136d6': frozenset({
        '630f8640115f64418c874f5062c64599aad4aa02d3c189e5b9693d01c18a7c4a',
    }),
}


def _compute_encoder_logic_hash():
    """Hash core encoder definitions and schema bytes without comments/paths."""
    text = Path(__file__).read_text(encoding='utf-8').replace('\r\n', '\n')
    lines = text.splitlines()
    tree = ast.parse(text)
    by_name = {
        node.name: '\n'.join(lines[node.lineno - 1:node.end_lineno])
        for node in tree.body
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in _ENCODER_SYMBOLS
    }
    if set(by_name) != set(_ENCODER_SYMBOLS):
        raise ValueError('missing encoder symbol for logic hash')
    parts = [MANIFEST_HASH, repr(ENEMY_ROLES)] + [by_name[name] for name in _ENCODER_SYMBOLS]
    return hashlib.sha256('\n'.join(parts).encode('utf-8')).hexdigest()


ENCODER_LOGIC_HASH = _compute_encoder_logic_hash()


def _accepted_preprocessing_fingerprints():
    return {PREPROCESSING_FINGERPRINT} | set(_COMPATIBLE_PREPROCESSING_FINGERPRINTS.get(ENCODER_LOGIC_HASH, ()))


def _validate_manifest():
    if len(FIELDS) != OBS_DIM or len(FEATURE) != OBS_DIM:
        raise ValueError('manifest dimension/duplicate field mismatch')
    for i, field in enumerate(FIELDS):
        required = ('index', 'name', 'kind', 'unit', 'reference_frame', 'source',
                    'missing', 'valid_if', 'production_availability')
        if any(key not in field for key in required) or field['index'] != i or field['name'] != SPEC['features'][i]:
            raise ValueError('incomplete or unordered feature manifest')
        if field['kind'] not in ('metadata', 'continuous', 'binary', 'categorical'):
            raise ValueError('unknown field kind')
        if any(gate not in FEATURE or FIELDS[FEATURE[gate]]['kind'] != 'binary' for gate in field['valid_if']):
            raise ValueError('invalid validity dependency')
        if field['kind'] == 'categorical':
            vocabulary = field.get('vocabulary', [])
            if not vocabulary or vocabulary[0] != 'UNKNOWN' or len(set(vocabulary)) != len(vocabulary):
                raise ValueError('categorical vocabulary must explicitly include UNKNOWN')
        if not field['missing'] or not field['source']:
            raise ValueError('field has no reliable missing/source contract')


_validate_manifest()


def _integer(value, label):
    if isinstance(value, (bool, np.bool_)) or not np.isfinite(value) or int(value) != value:
        raise ValueError(f'invalid {label}')
    return int(value)


def _faction(value):
    faction = _integer(value, 'faction')
    if faction not in (1, 2):
        raise ValueError('unknown faction')
    return faction


def _enemy_role(robot, faction):
    role = _integer(robot, 'robot ID') - (100 if _faction(faction) == 1 else 0)
    if role not in (*ENEMY_ROLES, 6):
        raise ValueError('not an enemy robot ID')
    return role


def canonical_targets(ids, faction):
    roles = [_enemy_role(robot, faction) for robot in ids]
    if len(set(roles)) != len(roles):
        raise ValueError('duplicate target')
    return [role for role in roles if role != 6]


def official_target(role, faction):
    if role not in ENEMY_ROLES:
        raise ValueError('invalid enemy role')
    return role + (100 if _faction(faction) == 1 else 0)


def _valid_number(value, field):
    return math.isfinite(value) and value not in field['missing']['sentinels']


def canonical_observation(raw):
    """Canonical wire snapshot, retaining raw units and float64 resolution.

    No spatial rotation: A/B already publish decision coordinates. Per-source
    freshness is applied by ObservationWindow before invoking this encoder.
    """
    x = np.asarray(raw, dtype=np.float64).copy()
    if x.shape != (OBS_DIM,):
        raise ValueError('wire dimension mismatch')
    faction = _faction(x[FEATURE['faction']])
    for field in FIELDS:
        if field['production_availability'] == 'UNAVAILABLE':
            x[field['index']] = 0 if field['name'].endswith(('_known', '_position_known')) else -1
    # 负距离（如缺少 home 点或未知）统一归一为缺失哨兵 -1，避免泄露成距离值。
    if not math.isfinite(x[FEATURE['dist_home']]) or x[FEATURE['dist_home']] < 0 or x[FEATURE['pose_known']] != 1:
        x[FEATURE['dist_home']] = -1.0
    # Track lists are filtered before conditional dependencies are expanded.
    count = x[FEATURE['aim_count']]
    count_known = np.isfinite(count) and count != -1
    count = _integer(count, 'aim count') if count_known else 0
    if not 0 <= count <= 5:
        raise ValueError('aim count out of range')
    tracks = []
    for i in range(count):
        start = FEATURE[f'aim_{i}_tracking']
        tracking, robot, distance, bearing = x[start:start+4]
        if tracking != 1:
            continue
        if not all(np.isfinite(v) for v in (robot, distance, bearing)) or distance < 0:
            continue  # Local bad measurement is unknown, not an invalid whole frame.
        try:
            role = _enemy_role(robot, faction)
        except ValueError:
            continue  # One unrelated/malformed target must not erase other valid tracks.
        if role != 6:
            tracks.append((1, role, distance, bearing))
    for i in range(5):
        start = FEATURE[f'aim_{i}_tracking']
        x[start:start+4] = tracks[i] if i < len(tracks) else (0, -1, -1, -1)
    x[FEATURE['aim_count']] = len(tracks) if count_known else -1
    # Existing validity bits govern signed values: -1m/-1rad can be real data.
    # If a dependent numeric measurement is nonfinite, clear its whole validity
    # group instead of leaving known=1 next to a fabricated neutral value.
    for field in FIELDS:
        value = x[field['index']]
        if field['valid_if'] and not _valid_number(value, field):
            for gate in field['valid_if']:
                x[FEATURE[gate]] = 0
    return x


sanitize_observation = canonical_observation


def _output_names():
    names = []
    for field in FIELDS:
        name, kind = field['name'], field['kind']
        if kind == 'metadata':
            continue
        if kind == 'categorical':
            names.extend(f'{name}={item}' for item in field['vocabulary'])
        else:
            names.append(name)
            if not field['valid_if']:
                names.append(name+'__valid')
    return tuple(names)


MODEL_FEATURES = _output_names()
MODEL_DIM = len(MODEL_FEATURES)
WINDOW_DIM = MODEL_DIM * SPEC['window']['frames']


def encode_observation(raw):
    x = canonical_observation(raw)
    result = []
    for field in FIELDS:
        kind, value = field['kind'], x[field['index']]
        if kind == 'metadata':
            continue
        valid = _valid_number(value, field) and all(x[FEATURE[gate]] == 1 for gate in field['valid_if'])
        if kind == 'categorical':
            vocabulary = field['vocabulary']
            token = value if valid and value in vocabulary else 'UNKNOWN'
            result.extend(float(item == token) for item in vocabulary)
        else:
            valid = valid and (kind != 'binary' or value in (0, 1))
            result.append(float(value) if valid else 0.)
            if not field['valid_if']:
                result.append(float(valid))
    encoded = np.asarray(result, dtype=np.float64)
    if encoded.shape != (MODEL_DIM,) or not np.isfinite(encoded).all():
        raise ValueError('invalid encoded model input')
    return encoded


def preprocessing_provenance():
    return dict(origin='ros-decision-input', schema_hash=SCHEMA_HASH,
                preprocessing=PREPROCESSING, manifest_sha256=MANIFEST_HASH,
                preprocessing_fingerprint=PREPROCESSING_FINGERPRINT,
                dtype='float64', model_dim=MODEL_DIM, window_frames=5)


def validate_bundle_provenance(bundle):
    if any(key in bundle for key in ('mean', 'std', 'normalization_clip', 'normalization_count')):
        raise ValueError('normalized legacy model is incompatible with raw v11')
    expected = preprocessing_provenance()
    actual = bundle.get('input_provenance')
    if not isinstance(actual, dict) or actual.keys() != expected.keys():
        raise ValueError('model input provenance mismatch')
    for key, value in expected.items():
        if key == 'preprocessing_fingerprint':
            if actual[key] not in _accepted_preprocessing_fingerprints():
                raise ValueError('model input provenance mismatch')
        elif actual[key] != value:
            raise ValueError('model input provenance mismatch')
    if bundle.get('dtype') != 'float64':
        raise ValueError('model dtype mismatch')


class ObservationWindow:
    """Sample the latest atomic packet at explicit 100ms clock boundaries.

    Call offer on message arrival and sample once per scheduler tick. Clock is
    caller-supplied: monotonic on deployment, simulator clock during training.
    Never interpolate or catch up; discontinuities invalidate the window.
    """
    def __init__(self, clock_kind='monotonic'):
        if clock_kind not in ('monotonic', 'simulation'):
            raise ValueError('clock must be deployment monotonic or simulator time')
        self.clock_kind = clock_kind
        self.frames = deque(maxlen=5)
        self.frame_sequences = deque(maxlen=5)
        self.sample_times_s = deque(maxlen=5)
        self.packet = None
        self.received_s = None
        self.last_tick_s = None
        self.last_sequence = None
        self.identity = None
        self.reason = 'startup'
        self.jitter_ms = None
        self.last_raw = None
        self.last_metadata = None
        self.offered_identity = None
        self.offered_sequence = None
        self.retired_instances = set()

    def clear(self, reason):
        self.frames.clear()
        self.frame_sequences.clear()
        self.sample_times_s.clear()
        self.reason = reason
        self.last_raw = None
        self.last_metadata = None

    def offer(self, packet, received_s):
        if not math.isfinite(received_s):
            raise ValueError('nonfinite receive clock')
        self.packet = None  # Malformed input invalidates the cached packet.
        try:
            if packet['schema_hash'] != SCHEMA_HASH or packet['source_profile'] != SPEC['source_profile']:
                raise ValueError('schema/source profile mismatch')
            seq = _integer(packet['sequence'], 'sequence')
            if seq <= 0:
                raise ValueError('nonpositive sequence')
            raw = packet['observation']
            if any(not isinstance(value, (int, float)) or isinstance(value, bool) for value in raw):
                raise ValueError('non-numeric observation field')
            if np.asarray(raw, dtype=np.float64).shape != (OBS_DIM,):
                raise ValueError('wire shape mismatch')
            if len(raw) != OBS_DIM or raw[FEATURE['seq']] != seq:
                raise ValueError('observation sequence mismatch')
            for key in ('decision_epoch', 'match_generation'):
                if _integer(packet[key], key) < 0:
                    raise ValueError('negative generation')
            if type(packet['frame_valid']) is not bool:
                raise ValueError('frame_valid must be explicit boolean')
            if _integer(packet['navigation_phase'], 'navigation phase') not in (0, 1, 2, 3):
                raise ValueError('unknown ownership')
            for source in ('referee', 'pose', 'radar', 'aim'):
                ages = packet['sources'][source]
                for key in ('local_age_ms', 'source_age_ms'):
                    age = ages[key]
                    if age is not None and (isinstance(age, bool) or not math.isfinite(age) or age < 0):
                        raise ValueError('invalid source age')
            mask = packet['mask']
            if not isinstance(mask, list) or len(mask) < 7 or any(type(v) is not int for v in mask):
                raise ValueError('invalid atomic mask')
            if any(v not in (0, 1) for v in mask[:4]):
                raise ValueError('invalid mask flags')
            offset = 4
            for _ in range(3):
                if offset >= len(mask) or mask[offset] < 0:
                    raise ValueError('invalid mask list')
                count = mask[offset]
                values = mask[offset+1:offset+1+count]
                if len(values) != count or len(set(values)) != count or any(v < 0 for v in values):
                    raise ValueError('invalid mask IDs')
                offset += count+1
            if offset != len(mask):
                raise ValueError('trailing mask data')
            instance = packet['producer_instance']
            if not isinstance(instance, str) or not instance or instance in self.retired_instances:
                raise ValueError('invalid/retired producer instance')
            identity = (instance, packet['decision_epoch'], packet['match_generation'])
            if self.offered_identity is not None and instance == self.offered_identity[0]:
                if any(new < old for new, old in zip(identity[1:], self.offered_identity[1:])):
                    raise ValueError('old generation replay')
                if identity == self.offered_identity and seq < self.offered_sequence:
                    raise ValueError('old sequence replay')
            if self.received_s is not None and received_s < self.received_s:
                self.clear('receive_clock_reversed')
            if identity != self.offered_identity:
                if self.offered_identity is not None and instance != self.offered_identity[0]:
                    self.retired_instances.add(self.offered_identity[0])
                self.clear('generation_changed')
            if not packet['frame_valid'] or packet['navigation_phase'] == 3:
                self.clear('operator_control' if packet['navigation_phase'] == 3 else 'invalid_frame')
            self.offered_identity, self.offered_sequence = identity, seq
            self.packet = deepcopy(packet)
            self.received_s = received_s
        except (KeyError, TypeError, ValueError, OverflowError):
            self.clear('malformed_packet')
            raise ValueError('invalid observation packet') from None

    def sample(self, now_s):
        if not math.isfinite(now_s):
            self.clear('invalid_clock')
            raise ValueError('nonfinite sample clock')
        previous_tick = self.last_tick_s
        self.last_tick_s = now_s
        if previous_tick is not None:
            delta = now_s - previous_tick
            self.jitter_ms = 1000*delta-100
            if not .075-1e-9 <= delta <= .125+1e-9:
                self.clear('sample_discontinuity')
                # The current point may start a fresh window, never fill missed points.
        packet = self.packet
        if packet is None or self.received_s is None:
            self.clear('missing_packet')
            return None
        age = (now_s-self.received_s)*1000
        if age < -1e-6 or age > 125:
            self.clear('stale_packet' if age >= 0 else 'clock_reversed')
            return None
        identity = (packet['producer_instance'], packet['decision_epoch'], packet['match_generation'])
        if self.identity != identity:
            self.clear('generation_changed')
            self.last_sequence = None
            self.identity = identity
        seq = packet['sequence']
        if self.last_sequence is not None and seq <= self.last_sequence:
            self.clear('repeated_or_reversed_sequence')
            return None
        self.last_sequence = seq
        if not packet['frame_valid'] or packet['navigation_phase'] == 3:
            self.clear('operator_control' if packet['navigation_phase'] == 3 else 'invalid_frame')
            return None
        def source_age(source):
            ages = packet['sources'][source]
            local = ages['local_age_ms']
            origin = ages['source_age_ms']
            if local is None:
                return math.inf
            return max(local, origin if origin is not None else 0)+max(0, age)
        if source_age('referee') > 2000 or source_age('pose') > 500:
            self.clear('critical_source_stale')
            return None
        raw = np.asarray(packet['observation'], dtype=np.float64).copy()
        if raw[FEATURE['pose_known']] != 1 or not all(np.isfinite(raw[FEATURE[n]]) for n in ('pos_x', 'pos_y')):
            self.clear('invalid_pose')
            return None
        raw[FEATURE['ref_age_ms']] = source_age('referee')
        radar_age = source_age('radar')
        raw[FEATURE['radar_age_ms']] = radar_age if math.isfinite(radar_age) else -1
        raw[FEATURE['radar_state']] = 2 if radar_age > 1000 else 1 if radar_age > 300 else 0
        aim_age = source_age('aim')
        raw[FEATURE['aim_age_ms']] = aim_age if math.isfinite(aim_age) else -1
        effective_mask = deepcopy(packet['mask'])
        try:
            if aim_age > 300:
                raw[FEATURE['aim_count']] = 0
                for i in range(5):
                    start = FEATURE[f'aim_{i}_tracking']
                    raw[start:start+4] = (0, -1, -1, -1)
                # 合并 FRESH/COASTING 估计轨迹重算最近敌人距离，不再无条件置 -1。
                dmin = -1.0
                for role in ENEMY_ROLES:
                    if raw[FEATURE[f'enemy_{role}_known']] == 1 and raw[FEATURE[f'enemy_{role}_track_state']] in (0, 1):
                        dx = raw[FEATURE[f'enemy_{role}_dx_map']]
                        dy = raw[FEATURE[f'enemy_{role}_dy_map']]
                        if math.isfinite(dx) and math.isfinite(dy):
                            d = math.hypot(dx, dy)
                            if dmin < 0 or d < dmin:
                                dmin = d
                raw[FEATURE['dist_nearest_enemy']] = dmin
                # 同步剔除仅靠过期视觉维持的目标，并重算 allow_free_fire，与 C++ build_mask 对齐。
                faction = _faction(raw[FEATURE['faction']])
                np_count = effective_mask[4]
                nt_idx = 5 + np_count
                nt_count = effective_mask[nt_idx]
                old_targets = effective_mask[nt_idx+1:nt_idx+1+nt_count]
                kept_targets = []
                for tid in old_targets:
                    role = _enemy_role(tid, faction)
                    if (raw[FEATURE[f'enemy_{role}_known']] == 1 and
                            raw[FEATURE[f'enemy_{role}_track_state']] in (0, 1) and
                            raw[FEATURE[f'enemy_{role}_major_status']] not in (1, 2, 3)):
                        kept_targets.append(tid)
                effective_mask = (effective_mask[:nt_idx] + [len(kept_targets)] + kept_targets +
                                  effective_mask[nt_idx+1+nt_count:])
                can_fire_base = (effective_mask[1] == 1)
                effective_mask[0] = 1 if (can_fire_base and not kept_targets) else 0
            frame = encode_observation(raw)
        except ValueError:
            self.clear('invalid_encoding')
            return None
        self.last_raw = raw.copy()
        self.frames.append(frame)
        self.frame_sequences.append(seq)
        self.sample_times_s.append(now_s)
        self.last_metadata = dict(sequence=seq, producer_instance=identity[0], decision_epoch=identity[1], match_generation=identity[2],
                                  sources=deepcopy(packet['sources']), mask=effective_mask, jitter_ms=self.jitter_ms,
                                  source_elapsed_ms=max(0, age), clock_kind=self.clock_kind,
                                  frame_sequences=list(self.frame_sequences), sample_times_s=list(self.sample_times_s))
        self.reason = 'ready' if len(self.frames) == 5 else 'warming_up'
        return np.concatenate(self.frames) if len(self.frames) == 5 else None
