"""Deployment Goal catalogue and scheduler; no tactical fallback or side effects."""
import hashlib
import json
import re
from pathlib import Path
import numpy as np
import policy_contract as obs_contract

ROOT = Path(__file__).resolve().parent.parent
CATALOG_PATH = ROOT/'config/hrl_goal_catalog.json'
CATALOG = json.loads(CATALOG_PATH.read_text())
GOAL_HASH = hashlib.sha256(CATALOG_PATH.read_bytes()).hexdigest()
GOALS = {goal['id']: goal for goal in CATALOG['goals']}
POINT_IDS = sorted(int(n) for n in re.findall(r'\bid:\s*(\d+)', (ROOT/'config/geometry/points.yaml').read_text()))
INTENTS = ('NONE', 'CONTEST_OUTPOST', 'HOLD_OUTPOST', 'ALLY_SUPPORT', 'RECOVER', 'DEFEND', 'HARASS', 'PATROL_MOBILITY')
GROUPS = ('NONE', 'OWN_OUTPOST', 'ENEMY_OUTPOST', 'HOME', 'OWN_OUTPOST_BUFF', 'OWN_DEFENSE', 'ENEMY_HARASS', 'PATROL_POINTS', 'ALLY_SUPPORT')
ENTITIES = (None, 1, 3, 4)
GOAL_DIM = len(INTENTS)+len(GROUPS)+len(ENTITIES)
INPUT_DIM = obs_contract.WINDOW_DIM+GOAL_DIM


def validate_catalog():
    points = ROOT/'config/geometry/points.yaml'
    if hashlib.sha256(points.read_bytes()).hexdigest() != CATALOG['point_table_sha256']:
        raise ValueError('Goal point table hash changed; revalidate catalogue')
    if sorted(GOALS) != list(range(1, 14)):
        raise ValueError('expected 13 canonical Goals')
    if len(POINT_IDS) != len(set(POINT_IDS)) or any(group is not None and not set(group).issubset(POINT_IDS) for group in CATALOG['groups'].values()):
        raise ValueError('Goal references nonexistent or duplicate points')
    seen = set()
    for goal in GOALS.values():
        key = (goal['intent'], goal['target_group'], goal['entity'])
        if key in seen or key[0] not in INTENTS[1:] or key[1] not in GROUPS or key[2] not in ENTITIES:
            raise ValueError('invalid Goal vocabulary')
        seen.add(key)


validate_catalog()


def goal_vector(goal_id):
    if goal_id == 0:
        tokens = ('NONE', 'NONE', None)
    else:
        goal = GOALS[goal_id]
        tokens = (goal['intent'], goal['target_group'], goal['entity'])
    return np.asarray([float(value == token) for vocabulary, token in zip((INTENTS, GROUPS, ENTITIES), tokens)
                       for value in vocabulary], dtype=np.float64)


def model_input(window, goal_id):
    values = np.asarray(window)
    if values.dtype != np.float64 or values.shape != (obs_contract.WINDOW_DIM,) or not np.isfinite(values).all():
        raise ValueError('expected raw float64 five-frame input')
    return np.concatenate((values, goal_vector(goal_id)))


def value(raw, name):
    v = raw[obs_contract.FEATURE[name]]
    return float(v) if np.isfinite(v) else -1.


def endpoints(goal_id, legal_points):
    group = CATALOG['groups'][GOALS[goal_id]['target_group']]
    allowed = set(legal_points)
    return sorted(allowed if group is None else allowed.intersection(group))


def eligibility(goal_id, raw):
    goal = GOALS[goal_id]
    intent, group = goal['intent'], goal['target_group']
    if intent in ('CONTEST_OUTPOST', 'HOLD_OUTPOST'):
        side = 'own' if group == 'OWN_OUTPOST' else 'enemy'
        code = value(raw, side+'_outpost_control')
        known = value(raw, side+'_outpost_known') == 1
        return known and code in ((1, 2) if intent == 'CONTEST_OUTPOST' else (0, 1))
    if intent == 'RECOVER':
        hp, max_hp, ammo = (value(raw, n) for n in ('hp', 'hp_max', 'shots'))
        hp_known = hp >= 0 and max_hp > 0
        if group == 'HOME':
            return hp_known and ammo >= 0 and (hp < .6*max_hp or ammo < 150)
        return hp_known and hp < .6*max_hp and value(raw, 'own_outpost_known') == 1 and value(raw, 'own_outpost_control') == 0
    if intent == 'ALLY_SUPPORT':
        role = goal['entity']
        return value(raw, f'mate_{role}_position_known') == 1 and value(raw, f'mate_{role}_hp') > 0
    return True


def completed(goal_id, raw):
    goal = GOALS[goal_id]
    intent, group = goal['intent'], goal['target_group']
    if intent in ('CONTEST_OUTPOST', 'HOLD_OUTPOST'):
        side = 'own' if group == 'OWN_OUTPOST' else 'enemy'
        return value(raw, side+'_outpost_known') == 1 and value(raw, side+'_outpost_control') == (0 if intent == 'CONTEST_OUTPOST' else 2)
    if intent == 'RECOVER':
        hp, max_hp = value(raw, 'hp'), value(raw, 'hp_max')
        if group == 'HOME':
            return hp >= .6*max_hp and max_hp > 0 and value(raw, 'shots') >= 150
        return (hp >= .6*max_hp and max_hp > 0) or (value(raw, 'own_outpost_known') == 1 and value(raw, 'own_outpost_control') in (1, 2))
    if intent == 'ALLY_SUPPORT':
        role = goal['entity']
        return value(raw, f'mate_{role}_position_known') != 1 or value(raw, f'mate_{role}_hp') == 0
    return False


class GoalScheduler:
    def __init__(self):
        self.reset()

    def reset(self):
        self.goal = 0
        self.step_index = 0
        self.next_manager_step = 0
        self.force_reason = 'resume'

    def advance(self, raw, legal_points, select):
        """One valid 100ms boundary; select(old_goal, legal_ids) returns Goal ID.

        Record actual selections only. Completion waits for the existing regular
        boundary; losing all final points forces a real immediate selection.
        """
        tick = self.step_index
        self.step_index += 1
        candidates = [gid for gid in sorted(GOALS) if eligibility(gid, raw) and endpoints(gid, legal_points)]
        if not candidates:
            self.goal = 0
            self.force_reason = 'empty_recovery'
            return dict(goal=0, manager=None, reason='empty_candidates', step=tick)
        old_goal = self.goal
        if self.goal and not endpoints(self.goal, legal_points):
            self.force_reason = 'lost_endpoints'
        elif self.goal and completed(self.goal, raw):
            self.goal = 0
        reason = self.force_reason or ('periodic' if tick >= self.next_manager_step else None)
        manager = None
        if reason:
            # Completion changes current input Goal to NONE; lost endpoints preserves
            # the previous Goal in Manager's input until it actually samples again.
            input_goal = self.goal
            chosen = select(input_goal, candidates)
            if type(chosen) is not int or chosen not in candidates:
                raise ValueError('Manager chose an illegal Goal')
            self.goal = chosen
            self.next_manager_step = tick+20
            self.force_reason = None
            manager = dict(input_goal=input_goal, goal=chosen, legal_goals=candidates, trigger=reason)
        return dict(goal=self.goal, manager=manager, previous_goal=old_goal,
                    reason='ready' if self.goal else 'goal_completed_wait', step=tick)
