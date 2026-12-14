#!/usr/bin/env python3
"""Audit completed fixed-opening physical diagnostics, never run learning.

Scope is the pristine seed101 opening: 136 -> own_near -> 153. The navigation
substitute is not real Nav2. Real damage/destruction and free-stage release are
reported separately, so successful movement cannot stand in for full acceptance.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


def audit(root):
    status = json.loads((root/'status.json').read_text())
    rows = [json.loads(line) for line in (root/'events.jsonl').read_text().splitlines()]
    traces = [json.loads(line) for line in (root/'decision_trace.jsonl').read_text().splitlines()]
    config = next(row['data'] for row in rows if row['kind'] == 'configuration')
    team = config['team']
    physics = [row['data'] for row in rows if row['kind'] == 'physics']
    goals = [row['data'] for row in rows if row['kind'] == 'nav_goal']
    def own(frame):
        return (frame['x'],15-frame['y']) if team == 'red' else (28-frame['x'],frame['y'])
    def closest(point, predicate=lambda row: True):
        return min((math.dist(own(row),point) for row in physics if predicate(row)),default=math.inf)
    def goal_matches(goal, points, through):
        return goal['through'] == through and len(goal['points']) == len(points) and all(
            math.dist(actual,expected)<1e-6 for actual,expected in zip(goal['points'],points))
    expected = [([(10.70,12.86)],False), ([(11.50,13.46)],False),
                ([(12.63,13.46),(15.50,13.46)],True), ([(17.80,14.25)],False)]
    terminals = [row['data']['status'] for row in rows if row['kind']=='nav_terminal']
    sources = json.loads((root/'source_manifest.json').read_text())
    mismatch = [name for name,digest in sources.items() if not Path(name).is_file() or
                hashlib.sha256(Path(name).read_bytes()).hexdigest()!=digest]
    distance = dict(point136=closest((10.70,12.86)),
        folded_center=closest((12.63,13.46),lambda row: row['folded'] and row['phase']==2),
        exit=closest((15.50,13.46)),point153=closest((17.80,14.25),lambda row:not row['folded']))
    physics_continuous = bool(physics) and all(abs(b['time']-a['time']-.05)<1e-7
                                              for a,b in zip(physics,physics[1:]))
    route_passed = (status['error'] is None and not mismatch and physics_continuous and
        any(row['kind']=='run_stopped' for row in rows) and
        not any(row['kind']=='failure' for row in rows) and len(goals)==4 and
        all(goal_matches(goal,*wanted) for goal,wanted in zip(goals,expected)) and
        terminals==['succeeded']*4 and all(value<=.1 for value in distance.values()))
    commands = [row['data'] for row in rows if row['kind']=='aim_command']
    commanded_fire = any(cmd['type']==2 and cmd['target']==1 and cmd['fire'] and
                         not cmd['free_fire'] for cmd in commands)
    events = [row['data'] for row in rows if row['kind']=='engine_event']
    enemy = 'blue' if team=='red' else 'red'
    destroyed = [event for event in events if event.get('type')=='outpost_destroyed' and event.get('team')==enemy]
    schema = json.loads((Path(__file__).resolve().parents[1]/'src/sentry_decide/config/observation_schema.json').read_text())
    obs_dim = schema['dimension']
    feat = {name: i for i, name in enumerate(schema['features'])}
    schema_ok = any(len(row['obs'])==obs_dim for row in traces) and all(
        len(row['obs'])==obs_dim or (row['seq']==0 and row['obs']==[]) for row in traces)
    hp = [row['obs'][feat['enemy_outpost_hp']] for row in traces
          if len(row['obs'])==obs_dim and row['obs'][feat['enemy_outpost_known']]==1]
    damage = bool(hp) and min(hp)<hp[0]
    released = bool(destroyed) and any(row.get('rl_reason') in ('missing_or_stale','accepted') and
        row['obs'][feat['t_match_s']]>=math.ceil(destroyed[0]['time']) for row in traces if len(row['obs'])==obs_dim)
    mapped = [row['data'] for row in rows if row['kind']=='referee_event_mapped' and
              row['data']['wire']==[2,111 if enemy=='blue' else 11,0]]
    report = dict(scope='physical fixed opening only, SDK Nav2/auto-aim substitutes; not training',
        team=team,run=str(root),error=status['error'],source_mismatch=mismatch,
        physics_frames=len(physics),physics_continuous=physics_continuous,
        physical_distances_m=distance,navigation_passed=route_passed,
        schema_hash=schema['schema_hash'],schema_shape_ok=schema_ok,designated_fire_commanded=commanded_fire,
        enemy_outpost_initial_hp=hp[0] if hp else None,enemy_outpost_min_hp=min(hp) if hp else None,
        enemy_outpost_damage_observed=damage,engine_destruction_events=destroyed,
        mapped_destruction_events=mapped,post_opening_reason_observed=released)
    # Release reason alone is insufficient: require authoritative destruction,
    # its wire mapping, observed HP damage and the physical route together.
    report['full_opening_passed'] = bool(route_passed and schema_ok and commanded_fire and
        damage and destroyed and mapped and released)
    return report


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args=parser.parse_args()
    result=audit(args.run.resolve())
    print(json.dumps(result,indent=2,allow_nan=False))
    raise SystemExit(0 if result['full_opening_passed'] else 1)
