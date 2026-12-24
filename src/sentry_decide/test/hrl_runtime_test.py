"""Goal lifecycle, exact conditional paths and deployment-only orchestration."""
import importlib.util
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import hrl_goals as g
import hrl_actions as a
import hrl_runtime as rt
from inference_contract_test import raw, packet

POINTS = [30, 34, 100, 114, 201]


def legal(**changes):
    result = dict(version=1, a_ready=True, purchase_busy=False, can_remote_ammo=True,
                  can_remote_heal=True, local_ammo_available=True, local_ammo_eligibility_known=True,
                  remote_ammo_count=0, remote_hp_count=0, local_ammo_total=0,
                  posture_allowed=[1, 2, 3, 4, 5, 6])
    result.update(changes)
    return result


def mask(points=POINTS, targets=(101, 103), flags=(1, 1, 1, 1)):
    return [*flags, len(points), *points, len(targets), *targets, 0]


def state(sequence=1):
    x = raw(sequence)
    for n,v in dict(coins=500, team_allowance_exchangeable=1000, t_match_s=200,
                    shots=300, own_outpost_control=0, enemy_outpost_control=2).items():
        x[g.obs_contract.FEATURE[n]] = v
    return x


def scores(preferences=None):
    vocabulary = a.action_manifest(POINTS)['vocabulary']
    preferences = preferences or {}
    def logits(head, prefix):
        key = 'route' if head.startswith('route_') else head
        out = np.zeros(len(vocabulary[key]), dtype=np.float64)
        if head in preferences:
            out[vocabulary[key].index(preferences[head])] = 10
        return out
    return logits


class GoalTests(unittest.TestCase):
    def test_all_vocabulary_combinations_and_no_goal_encoding(self):
        self.assertEqual(len(g.GOALS), 12)
        for goal in range(13):
            vector = g.goal_vector(goal)
            self.assertEqual(vector.dtype, np.float64)
            self.assertEqual(vector.sum(), 3)
        self.assertEqual(g.INPUT_DIM, g.obs_contract.WINDOW_DIM+g.GOAL_DIM)
        self.assertEqual(g.endpoints(2, [34, 114]), [114])
        self.assertEqual(g.endpoints(10, [34, 109]), [34])
        self.assertNotIn(13, g.GOALS)

    def test_scheduler_only_emits_canonical_goals(self):
        s = g.GoalScheduler(); x = state()
        seen = []
        def select(old, ids):
            seen.extend(ids)
            return ids[0]
        for _ in range(30):
            s.advance(x, POINTS, select)
        self.assertTrue(seen)
        self.assertTrue(all(1 <= gid <= 12 for gid in seen))
        self.assertNotIn(13, seen)

    def test_ally_support_endpoints_follow_ally_region_with_nearest_fallback(self):
        x = state()
        x[g.obs_contract.FEATURE['mate_1_position_known']] = 1
        x[g.obs_contract.FEATURE['mate_1_hp']] = 100
        # Ally in mid at (12.0, 7.5): only mid legal points remain.
        x[g.obs_contract.FEATURE['mate_1_dx_map']] = 12.0 - 2.61
        x[g.obs_contract.FEATURE['mate_1_dy_map']] = 7.5 - 1.52
        self.assertEqual(g.endpoints(5, POINTS, x), [30, 114, 201])
        # Ally in own_low at (5.0, 5.0).
        x[g.obs_contract.FEATURE['mate_1_dx_map']] = 5.0 - 2.61
        x[g.obs_contract.FEATURE['mate_1_dy_map']] = 5.0 - 1.52
        self.assertEqual(g.endpoints(5, POINTS, x), [34, 100])
        # Ally in enemy_low at (22.0, 2.5): no legal point there, fall back to
        # the three nearest legal points instead of an empty candidate set.
        x[g.obs_contract.FEATURE['mate_1_dx_map']] = 22.0 - 2.61
        x[g.obs_contract.FEATURE['mate_1_dy_map']] = 2.5 - 1.52
        self.assertEqual(g.endpoints(5, POINTS, x), [30, 114, 201])
        # Without raw or with unknown ally position the legacy set is unchanged.
        self.assertEqual(g.endpoints(5, POINTS), POINTS)
        x[g.obs_contract.FEATURE['mate_1_position_known']] = 0
        self.assertEqual(g.endpoints(5, POINTS, x), POINTS)

    def test_eligibility_resources_and_unknowns(self):
        x = state()
        self.assertTrue(g.eligibility(2, x)); self.assertFalse(g.eligibility(4, x))
        x[g.obs_contract.FEATURE['enemy_outpost_control']] = 1
        self.assertTrue(g.eligibility(2, x)); self.assertTrue(g.eligibility(4, x))
        x[g.obs_contract.FEATURE['enemy_outpost_control']] = -1
        self.assertFalse(g.eligibility(2, x)); self.assertFalse(g.eligibility(4, x))
        x[g.obs_contract.FEATURE['hp']] = 239
        self.assertTrue(g.eligibility(8, x)); self.assertTrue(g.eligibility(9, x))
        x[g.obs_contract.FEATURE['hp']] = 240
        self.assertFalse(g.eligibility(8, x)); self.assertFalse(g.eligibility(9, x))
        x[g.obs_contract.FEATURE['shots']] = 149
        self.assertTrue(g.eligibility(8, x))
        x[g.obs_contract.FEATURE['shots']] = -1
        self.assertFalse(g.eligibility(8, x))
        x[g.obs_contract.FEATURE['mate_1_position_known']] = 1
        x[g.obs_contract.FEATURE['mate_1_hp']] = -1
        self.assertFalse(g.eligibility(5, x))
        x[g.obs_contract.FEATURE['mate_1_hp']] = 1
        self.assertTrue(g.eligibility(5, x))

    def test_goal9_outpost_buff_recovery_control_filter_and_ammo(self):
        F = g.obs_contract.FEATURE
        x = state()  # hp 400 / shots 300, own full(0), enemy contested(2)
        self.assertFalse(g.eligibility(9, x))
        x[F['hp']] = 100
        self.assertTrue(g.eligibility(9, x))
        self.assertEqual(g.endpoints(9, [201, 203], x), [201])
        x[F['own_outpost_control']] = 2; x[F['enemy_outpost_control']] = 0
        self.assertEqual(g.endpoints(9, [201, 203], x), [203])
        x[F['own_outpost_control']] = 0
        self.assertEqual(g.endpoints(9, [201, 203], x), [201, 203])
        x[F['hp']] = 400; x[F['shots']] = 10
        self.assertTrue(g.eligibility(9, x))
        x[F['own_outpost_control']] = 1; x[F['enemy_outpost_control']] = 1
        self.assertFalse(g.eligibility(9, x))
        self.assertEqual(g.endpoints(9, [201, 203], x), [])
        self.assertEqual(g.endpoints(9, [201, 203]), [201, 203])
        x[F['hp']] = 400; x[F['shots']] = 200
        x[F['own_outpost_control']] = 0; x[F['enemy_outpost_control']] = 0
        self.assertTrue(g.completed(9, x))
        x[F['hp']] = 100; x[F['shots']] = 10
        self.assertFalse(g.completed(9, x))
        x[F['own_outpost_control']] = 1; x[F['enemy_outpost_control']] = 2
        self.assertTrue(g.completed(9, x))

    def test_method_a_outpost_phase_gate(self):
        F = g.obs_contract.FEATURE
        x = state()
        x[F['t_match_s']] = 100
        x[F['enemy_outpost_known']] = 1; x[F['enemy_outpost_hp']] = 1000; x[F['enemy_outpost_control']] = 2
        x[F['own_outpost_known']] = 1; x[F['own_outpost_hp']] = 1000; x[F['own_outpost_control']] = 0
        self.assertTrue(g.outpost_phase(x))
        s = g.GoalScheduler(); seen = []
        def select(old, ids): seen.extend(ids); return ids[0]
        s.advance(x, POINTS, select)
        self.assertTrue(seen)
        self.assertTrue(all(gid in (1, 2, 3, 4, 8, 9) for gid in seen))
        x[F['t_match_s']] = 200
        self.assertFalse(g.outpost_phase(x))
        # A held normal-phase Goal is force-reselected when the phase begins.
        s2 = g.GoalScheduler()
        def sel10(old, ids): return 10 if 10 in ids else ids[0]
        s2.advance(state(), POINTS, sel10)
        self.assertEqual(s2.goal, 10)
        xp = state(); xp[F['t_match_s']] = 100
        xp[F['enemy_outpost_known']] = 1; xp[F['enemy_outpost_hp']] = 1000; xp[F['enemy_outpost_control']] = 2
        r1 = s2.advance(xp, POINTS, sel10)
        self.assertEqual(r1['manager']['trigger'], 'gate_excluded')
        self.assertIn(r1['goal'], (1, 2, 3, 4, 8, 9))

    def test_completion_triggers_immediate_manager_reselect_and_resets_period(self):
        s = g.GoalScheduler(); x = state(); calls=[]
        def select(old, ids): calls.append(old); return 2 if 2 in ids else 10
        result = s.advance(x, POINTS, select)
        self.assertEqual(result['manager']['input_goal'], 0)
        for _ in range(4): s.advance(x, POINTS, select)
        x[g.obs_contract.FEATURE['enemy_outpost_control']] = 0
        result = s.advance(x, POINTS, select)
        self.assertEqual(result['step'], 5)
        self.assertEqual(result['manager']['trigger'], 'goal_completed')
        self.assertEqual(result['manager']['input_goal'], 0)
        self.assertEqual(result['goal'], 10)
        self.assertEqual(s.next_manager_step, 25)
        for _ in range(19):
            self.assertIsNone(s.advance(x, POINTS, select)['manager'])
        result = s.advance(x, POINTS, select)
        self.assertEqual(result['step'], 25)
        self.assertEqual(result['manager']['trigger'], 'periodic')
        self.assertEqual(calls, [0, 0, 10])

    def test_lost_endpoints_resamples_once_and_restarts_period(self):
        s = g.GoalScheduler(); x = state(); calls=[]
        def choose(old, ids): calls.append(old); return 2 if 2 in ids else 10
        s.advance(x, POINTS, choose)
        for _ in range(2): s.advance(x, POINTS, choose)
        result = s.advance(x, [34], choose)
        self.assertEqual(result['manager']['trigger'], 'lost_endpoints')
        self.assertEqual(result['manager']['input_goal'], 2)
        self.assertEqual(s.next_manager_step, 23)
        self.assertEqual(calls, [0, 2])
        for _ in range(19): self.assertIsNone(s.advance(x, [34], choose)['manager'])
        self.assertIsNotNone(s.advance(x, [34], choose)['manager'])

    def test_global_empty_and_pause_resume_reselect(self):
        s = g.GoalScheduler(); x = state(); calls=[]
        def choose(old, ids):calls.append(old);return 10
        s.advance(x, POINTS, choose)
        self.assertEqual(s.advance(x, [], choose)['reason'], 'empty_candidates')
        self.assertEqual(len(calls), 1)
        result = s.advance(x, POINTS, choose)
        self.assertEqual(result['manager']['trigger'], 'empty_recovery')
        self.assertEqual(result['manager']['input_goal'], 0)
        s.reset()
        self.assertIsNotNone(s.advance(x, POINTS, choose)['manager'])


class ActionTests(unittest.TestCase):
    def setUp(self): self.decoder=a.ActionDecoder(POINTS)

    def test_inactive_fields_and_stop_are_exact_factors(self):
        result=self.decoder.decode(state(),mask(),legal(),2,scores())
        wire=result['wire']; heads=[f['head'] for f in result['factors']]
        self.assertEqual(len(wire),18)
        self.assertEqual(wire[8:14],[114,0,0,0,0,0])
        self.assertNotIn('local_ammo_units',heads)
        self.assertIn('route_0',heads);self.assertNotIn('route_1',heads)
        self.assertNotIn('target_id',heads)
        self.assertNotIn('target_point', [f['head'] for f in self.decoder.decode(state(),mask(),legal(),2,scores({'nav_mode':1}))['factors']])

    def test_joint_budget_posture_and_route_locked_to_stop(self):
        x=state();x[g.obs_contract.FEATURE['coins']]=100
        pref=dict(ammo_mode=2,local_ammo_units=2,heal_mode=1,posture=4,
                  target_point=114,route_0=30,
                  target_type=1,target_id=3,fire=1,free_fire=0)
        result=self.decoder.decode(x,mask(),legal(),2,scores(pref))
        self.assertEqual(result['wire'][3:7],[2,2,0,4])
        # route_0 is locked to STOP even when logits prefer a waypoint.
        self.assertEqual(result['wire'][8:14],[114,0,0,0,0,0])
        self.assertEqual(result['wire'][14:],[1,103,1,0])
        self.assertEqual([f['head'] for f in result['factors'] if f['head'].startswith('route_')],['route_0'])
        self.assertEqual(next(f['value'] for f in result['factors'] if f['head']=='route_0'),-1)
        self.assertAlmostEqual(result['logp'],sum(f['logp'] for f in result['factors']))

    def test_saved_prefix_recalculation_and_branch_isolation(self):
        pref=dict(ammo_mode=2,local_ammo_units=1,nav_mode=1,target_type=0,fire=1,free_fire=1)
        prefixes={}
        base=scores(pref)
        def record(head,prefix):prefixes[head]=prefix;return base(head,prefix)
        result=self.decoder.decode(state(),mask(),legal(),12,record)
        self.assertEqual(prefixes['nav_mode'],[])
        self.assertEqual(prefixes['target_type'],[])
        self.assertEqual(result['wire'][16:],[1,1])
        rescored=self.decoder.decode(state(),mask(),legal(),12,scores(pref),saved=result['factors'])
        self.assertAlmostEqual(rescored['logp'],result['logp'],places=12)
        invalid=result['factors']+[dict(head='route_3',value=30)]
        with self.assertRaises(ValueError):self.decoder.decode(state(),mask(),legal(),12,scores(pref),saved=invalid)

    def test_only_legal_completions_and_unavailable_a_fails(self):
        for flags in ((0,0,0,0),(0,1,1,1),(1,1,1,1)):
            for kind in (0,1,2):
                result=self.decoder.decode(state(),mask(flags=flags),legal(),12,scores({'target_type':kind,'fire':1}))
                w=result['wire']
                self.assertFalse(w[16] and not(w[14] or w[17]))
                self.assertFalse(w[17] and not flags[0])
        with self.assertRaises(ValueError):self.decoder.decode(state(),mask(),legal(a_ready=False),12,scores())
        with self.assertRaises(ValueError):self.decoder.decode(state(),mask(),legal(),12,lambda h,p:np.array([float('nan')]))

    def test_masked_sampling_and_scores_exact_on_every_saved_path(self):
        rng=np.random.default_rng(42)
        for _ in range(24):
            sample=self.decoder.decode(state(),mask(),legal(),12,scores(),deterministic=False,rng=rng)
            replay=self.decoder.decode(state(),mask(),legal(),12,scores(),saved=sample['factors'])
            self.assertAlmostEqual(sample['logp'],replay['logp'],places=10)


class FakePair:
    identity='diagnostic-not-trained'
    def __init__(self):self.manager_inputs=[];self.worker_inputs=[]
    def manager(self,values):
        self.manager_inputs.append(values.copy()); logits=np.zeros(12,np.float64);logits[9]=1
        return logits,0.
    def worker(self,values):self.worker_inputs.append(values.copy());return scores(),0.


class RuntimeTests(unittest.TestCase):
    def p(self,seq,**changes):
        p=packet(seq,observation=state(seq).tolist(),mask=mask(),legality=legal(),opening={'free_decision':True})
        p.update(changes);return p
    def tick(self,r,i,**changes):r.offer(self.p(i+1,**changes),i*.1);return r.step(i*.1)
    def test_pair_input_goals_regular_cadence_and_reset(self):
        pair=FakePair();r=rt.HrlRuntime(pair,POINTS)
        results=[self.tick(r,i) for i in range(25)]
        self.assertEqual(sum(x is not None and x['manager'] is not None for x in results),2)
        np.testing.assert_array_equal(pair.manager_inputs[0][-g.GOAL_DIM:],g.goal_vector(0))
        np.testing.assert_array_equal(pair.worker_inputs[0][-g.GOAL_DIM:],g.goal_vector(10))
        self.assertIsNone(self.tick(r,25,navigation_phase=3))
        for i in range(26,30):self.assertIsNone(self.tick(r,i))
        result=self.tick(r,30)
        self.assertIsNotNone(result['manager'])
        self.assertEqual(result['manager']['input_goal'],0)
    def test_no_model_missing_legality_and_opening_produce_no_action(self):
        for model,changes,reason in ((None,{},'no_model'),(FakePair(),{'legality':legal(a_ready=False)},'legality_unavailable'),
                                     (FakePair(),{'opening':{'free_decision':False}},'fixed_opening_not_verified')):
            r=rt.HrlRuntime(model,POINTS)
            for i in range(5):self.assertIsNone(self.tick(r,i,**changes))
            self.assertEqual(r.reason,reason)
    def test_dead_robot_does_not_sample_navigation_that_guard_would_reject(self):
        pair=FakePair();r=rt.HrlRuntime(pair,POINTS)
        dead=state(1);dead[g.obs_contract.FEATURE['alive']]=0
        for i in range(5):
            dead[g.obs_contract.FEATURE['seq']]=i+1
            self.assertIsNone(self.tick(r,i,observation=dead.tolist()))
        self.assertEqual(r.reason,'robot_inactive')
        self.assertFalse(pair.manager_inputs)
        result=self.tick(r,5)
        self.assertIsNotNone(result['manager'])

    def test_empty_candidates_keep_five_frames_and_restore_immediately(self):
        pair=FakePair();r=rt.HrlRuntime(pair,POINTS)
        for i in range(5):self.tick(r,i)
        managers=len(pair.manager_inputs);workers=len(pair.worker_inputs)
        self.assertIsNone(self.tick(r,5,mask=mask(points=[])))
        self.assertEqual(r.reason,'empty_candidates')
        self.assertEqual(len(r.window.frames),5)
        self.assertEqual(len(pair.manager_inputs),managers)
        self.assertEqual(len(pair.worker_inputs),workers)
        result=self.tick(r,6)
        self.assertEqual(result['manager']['trigger'],'empty_recovery')
        self.assertEqual(result['manager']['input_goal'],0)

    def test_model_fault_latches_without_changing_goal_or_sending_action(self):
        pair=FakePair();pair.manager=lambda values:(np.full(13,np.nan),0.)
        r=rt.HrlRuntime(pair,POINTS)
        for i in range(5):self.assertIsNone(self.tick(r,i))
        self.assertEqual(r.reason,'model_or_contract_fault')
        self.assertEqual(r.scheduler.goal,0)
        self.assertIsNone(self.tick(r,5));self.assertEqual(r.reason,'model_fault_latched')


if __name__=='__main__':unittest.main()
