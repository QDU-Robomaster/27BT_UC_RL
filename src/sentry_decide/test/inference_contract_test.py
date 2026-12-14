"""Raw v11 (RL I/O v2) encoding and sampling invariants; no ROS or learned model needed."""
import importlib.util
import math
from pathlib import Path
import unittest
import numpy as np

path = Path(__file__).resolve().parents[1]/'tools/policy_contract.py'
spec = importlib.util.spec_from_file_location('contract', path)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def raw(sequence=1, faction=1):
    x = np.full(m.OBS_DIM, -1., dtype=np.float64)
    for name, value in dict(seq=sequence, stamp_ms=sequence*50, faction=faction,
                            pose_known=1, pos_x=2.61, pos_y=1.52,
                            hp=400, hp_max=400, shots=0, coins=0, alive=1,
                            ref_age_ms=0, radar_age_ms=0, aim_age_ms=0, aim_count=0,
                            own_outpost_known=1, own_outpost_hp=0, own_outpost_alive=0,
                            enemy_outpost_known=1, enemy_outpost_hp=1000, enemy_outpost_alive=1,
                            self_weapon_heat_known=0, self_17mm_heat_ratio=0).items():
        x[m.FEATURE[name]] = value
    return x


def packet(sequence=1, **changes):
    p = dict(schema_hash=m.SCHEMA_HASH, source_profile=m.SPEC['source_profile'],
             sequence=sequence, producer_instance="fixture", decision_epoch=0, match_generation=1,
             frame_valid=True, navigation_phase=0, observation=raw(sequence).tolist(), mask=[0]*7,
             sources={source: dict(local_age_ms=0., source_age_ms=None)
                      for source in ('referee', 'pose', 'radar', 'aim')})
    p.update(changes)
    return p


def feature(encoded, name):
    return encoded[m.MODEL_FEATURES.index(name)]


class ContractTest(unittest.TestCase):
    def test_manifest_and_field_order(self):
        self.assertEqual(m.OBS_DIM, 149)
        self.assertEqual(m.SCHEMA_HASH, 'sentry-obs-v11-149')
        self.assertEqual(m.FEATURE['total_damage_ally'], 22)
        self.assertEqual(m.FEATURE['total_damage_enemy'], 23)
        self.assertNotIn('damage_difference', m.FEATURE)
        self.assertNotIn('in_combat', m.FEATURE)
        for removed in ('phase', 'fortress_allowance', 'supply_rfid', 'own_outpost_rfid',
                        'enemy_outpost_rfid', 'base_rfid', 'fortress_rfid',
                        'own_base_hp', 'enemy_base_hp'):
            self.assertNotIn(removed, m.FEATURE)
        self.assertEqual(m.FEATURE['aim_count'], 124)
        self.assertEqual(m.FEATURE['self_weapon_heat_known'], 147)
        self.assertEqual(m.WINDOW_DIM, 5*m.MODEL_DIM)
        self.assertEqual(len(m.MODEL_FEATURES), len(set(m.MODEL_FEATURES)))
        for name in ('seq', 'stamp_ms'):
            self.assertNotIn(name, m.MODEL_FEATURES)
        for field in m.FIELDS:
            for key in ('unit', 'source', 'reference_frame', 'missing', 'valid_if'):
                self.assertIn(key, field)
            self.assertEqual(field['production_availability'], 'AVAILABLE')

    def test_raw_resolution_unknown_and_valid_zero(self):
        x = raw()
        x[m.FEATURE['total_damage_ally']] = 4294967295
        x[m.FEATURE['total_damage_enemy']] = 4294967294
        x[m.FEATURE['radar_age_ms']] = 90000  # No legacy 60000ms clip.
        encoded = m.encode_observation(x)
        self.assertEqual(encoded.dtype, np.float64)
        self.assertEqual(feature(encoded, 'total_damage_ally'), 4294967295)
        self.assertEqual(feature(encoded, 'total_damage_enemy'), 4294967294)
        self.assertEqual(feature(encoded, 'radar_age_ms'), 90000)
        self.assertEqual(feature(encoded, 'coins'), 0)
        self.assertEqual(feature(encoded, 'coins__valid'), 1)
        x[m.FEATURE['coins']] = -1
        self.assertEqual(feature(m.encode_observation(x), 'coins__valid'), 0)
        x[m.FEATURE['coins']] = math.nan
        self.assertTrue(np.isfinite(m.encode_observation(x)).all())
        self.assertEqual(feature(m.encode_observation(x), 'coins__valid'), 0)
        x[m.FEATURE['aim_count']] = math.nan
        self.assertEqual(feature(m.encode_observation(x), 'aim_count__valid'), 0)

    def test_position_does_not_prove_hp_and_unblocked_heat_mates_dist_home(self):
        x = raw()
        x[m.FEATURE['mate_1_position_known']] = 1
        x[m.FEATURE['mate_1_dx_map']] = 2.5
        x[m.FEATURE['mate_1_dy_map']] = -1.5
        x[m.FEATURE['mate_1_hp']] = -1
        x[m.FEATURE['mate_3_position_known']] = 0
        x[m.FEATURE['mate_3_hp']] = 123
        x[m.FEATURE['self_weapon_heat_known']] = 1
        x[m.FEATURE['self_17mm_heat_ratio']] = 1.5
        x[m.FEATURE['dist_home']] = -1.0
        encoded = m.encode_observation(x)
        self.assertEqual(feature(encoded, 'mate_1_hp__valid'), 0)
        self.assertEqual(feature(encoded, 'mate_3_hp'), 123)
        self.assertEqual(feature(encoded, 'mate_3_hp__valid'), 1)
        self.assertEqual(feature(encoded, 'mate_1_position_known'), 1)
        self.assertEqual(feature(encoded, 'mate_1_dx_map'), 2.5)
        self.assertEqual(feature(encoded, 'self_weapon_heat_known'), 1)
        self.assertEqual(feature(encoded, 'self_17mm_heat_ratio'), 1.5)
        self.assertEqual(feature(encoded, 'dist_home'), 0)
        self.assertEqual(feature(encoded, 'dist_home__valid'), 0)
        x[m.FEATURE['dist_home']] = 4.2
        self.assertEqual(feature(m.encode_observation(x), 'dist_home__valid'), 1)

    def test_enum_unknown_binary_validity(self):
        x = raw()
        x[m.FEATURE['posture']] = 2
        x[m.FEATURE['out_of_combat']] = -1
        encoded = m.encode_observation(x)
        self.assertEqual(feature(encoded, 'posture=2'), 1)
        self.assertEqual(feature(encoded, 'posture=UNKNOWN'), 0)
        self.assertEqual(feature(encoded, 'out_of_combat'), 0)
        self.assertEqual(feature(encoded, 'out_of_combat__valid'), 0)
        x[m.FEATURE['posture']] = 255
        x[m.FEATURE['out_of_combat']] = 0
        encoded = m.encode_observation(x)
        self.assertEqual(feature(encoded, 'posture=UNKNOWN'), 1)
        self.assertEqual(feature(encoded, 'out_of_combat__valid'), 1)

    def test_team_mapping_no_double_rotation_and_signed_bearing(self):
        outputs = []
        aim_cnt_idx = m.FEATURE['aim_count']
        for faction in (1, 2):
            x = raw(faction=faction)
            x[aim_cnt_idx] = 3
            base = 100 if faction == 1 else 0
            for i, role in enumerate((6, 3, 7)):
                start = aim_cnt_idx + 1 + 4*i
                x[start:start+4] = [1, base+role, 2+i, -1]
            original = x.copy()
            encoded = m.encode_observation(x)
            np.testing.assert_equal(x, original)
            self.assertEqual(feature(encoded, 'pos_x'), 2.61)
            self.assertEqual(feature(encoded, 'pos_y'), 1.52)
            self.assertEqual(feature(encoded, 'aim_count'), 2)
            self.assertEqual(feature(encoded, 'aim_0_robot_id=3'), 1)
            self.assertEqual(feature(encoded, 'aim_0_bearing_gimbal'), -1)
            outputs.append(encoded)
        # Faction is an explicit category; all other fields have identical semantics.
        indices = [i for i, name in enumerate(m.MODEL_FEATURES) if not name.startswith('faction=')]
        np.testing.assert_array_equal(outputs[0][indices], outputs[1][indices])
        for invalid in (3, 99, 103.5):
            with self.assertRaises(ValueError):
                m.canonical_targets([invalid], 1)

    def test_bad_aim_track_is_local_not_whole_frame_failure(self):
        x = raw()
        aim_cnt_idx = m.FEATURE['aim_count']
        x[aim_cnt_idx] = 2
        x[aim_cnt_idx+1:aim_cnt_idx+5] = [1, 3, 2, .1]  # Friendly ID in a red-side packet.
        x[aim_cnt_idx+5:aim_cnt_idx+9] = [1, 103, 4, -.2]
        encoded = m.encode_observation(x)
        self.assertEqual(feature(encoded, 'aim_count'), 1)
        self.assertEqual(feature(encoded, 'aim_0_robot_id=3'), 1)
        self.assertEqual(feature(encoded, 'aim_0_distance_m'), 4)

    def test_existing_pose_bit_reused_and_bad_numeric_clears_group(self):
        x = raw()
        self.assertNotIn('pos_x__valid', m.MODEL_FEATURES)
        x[m.FEATURE['pos_x']] = -1  # A valid signed coordinate is not an unknown sentinel.
        self.assertEqual(feature(m.encode_observation(x), 'pos_x'), -1)
        x[m.FEATURE['pos_y']] = math.nan
        encoded = m.encode_observation(x)
        self.assertEqual(feature(encoded, 'pose_known'), 0)
        self.assertEqual(feature(encoded, 'pos_x'), 0)

    def test_five_frames_oldest_first_not_by_values(self):
        w = m.ObservationWindow()
        for i in range(5):
            p = packet(i+1)
            p['observation'][m.FEATURE['coins']] = i
            w.offer(p, i*.1)
            result = w.sample(i*.1)
            self.assertEqual(result is not None, i == 4)
        self.assertEqual(result.shape, (m.WINDOW_DIM,))
        self.assertEqual(w.last_metadata["frame_sequences"], [1, 2, 3, 4, 5])
        self.assertEqual([feature(frame, 'coins') for frame in result.reshape(5, -1)], [0, 1, 2, 3, 4])
        w.offer(packet(6), .5)
        self.assertIsNotNone(w.sample(.5))  # Same values with a new sequence remain new frames.
        self.assertIsNone(w.sample(.6))
        self.assertEqual(w.reason, 'repeated_or_reversed_sequence')

    def warm(self):
        w = m.ObservationWindow()
        for i in range(5):
            w.offer(packet(i+1), i*.1)
            w.sample(i*.1)
        return w

    def test_jitter_gap_reversal_and_no_catchup(self):
        w = self.warm()
        w.offer(packet(6), .65)
        self.assertIsNone(w.sample(.65))
        self.assertEqual(len(w.frames), 1)  # Missed interval does not create 2-3 fake frames.
        w.offer(packet(7), .64)
        self.assertIsNone(w.sample(.64))
        self.assertLessEqual(len(w.frames), 1)
        w = self.warm()
        w.offer(packet(6), .525)
        self.assertIsNotNone(w.sample(.525))  # +25ms inclusive.
        self.assertAlmostEqual(w.jitter_ms, 25)

    def test_operator_generation_and_invalid_between_ticks_clear(self):
        for changes in ({'navigation_phase': 3}, {'frame_valid': False},
                        {'decision_epoch': 1}, {'match_generation': 2}):
            w = self.warm()
            w.offer(packet(6, **changes), .45)
            self.assertEqual(len(w.frames), 0)
            identity = {key: value for key, value in changes.items() if key in ('decision_epoch', 'match_generation')}
            w.offer(packet(7, **identity), .5)
            self.assertIsNone(w.sample(.5))
            self.assertEqual(len(w.frames), 1)

    def test_source_ages_advance_without_updates_and_optional_dropout(self):
        for source, age in (('referee', 2001), ('pose', 501)):
            w = self.warm()
            p = packet(6); p['sources'][source]['local_age_ms'] = age
            w.offer(p, .5)
            self.assertIsNone(w.sample(.5))
            self.assertEqual(w.reason, 'critical_source_stale')
        w = self.warm()
        p = packet(6)
        aim_cnt_idx = m.FEATURE['aim_count']
        p['observation'][aim_cnt_idx] = 2
        p['observation'][aim_cnt_idx+1:aim_cnt_idx+5] = [1, 101, 2, .1]
        p['observation'][aim_cnt_idx+5:aim_cnt_idx+9] = [1, 103, 4, .2]
        # enemy_3 处于 COASTING(1) 状态，101 仅靠过期视觉支撑
        p['observation'][m.FEATURE['enemy_3_known']] = 1
        p['observation'][m.FEATURE['enemy_3_track_state']] = 1
        p['observation'][m.FEATURE['enemy_3_age_s']] = 0.4
        p['observation'][m.FEATURE['enemy_3_dx_map']] = 3.0
        p['observation'][m.FEATURE['enemy_3_dy_map']] = 4.0
        p['observation'][m.FEATURE['enemy_3_vx_map']] = -0.5
        p['observation'][m.FEATURE['enemy_3_vy_map']] = 0.0
        p['mask'] = [0, 1, 0, 0, 0, 2, 101, 103, 0]
        p['sources']['aim']['local_age_ms'] = 301
        p['sources']['radar']['local_age_ms'] = 301
        w.offer(p, .5); result = w.sample(.5)
        self.assertIsNotNone(result)
        frame = result.reshape(5, -1)[-1]
        self.assertEqual(feature(frame, 'aim_count'), 0)
        self.assertEqual(feature(frame, 'radar_state=1'), 1)
        self.assertAlmostEqual(feature(frame, 'dist_nearest_enemy'), 5.0)
        self.assertEqual(w.last_metadata['mask'], [0, 1, 0, 0, 0, 1, 103, 0])

        # 当仅靠过期视觉维持的目标被剔除至空时，allow_free_fire (mask[0]) 必须同步翻为 1
        w2 = self.warm()
        p2 = packet(6)
        p2['observation'][aim_cnt_idx] = 1
        p2['observation'][aim_cnt_idx+1:aim_cnt_idx+5] = [1, 101, 2, .1]
        p2['mask'] = [0, 1, 0, 0, 0, 1, 101, 0]
        p2['sources']['aim']['local_age_ms'] = 301
        w2.offer(p2, .5)
        self.assertIsNotNone(w2.sample(.5))
        self.assertEqual(w2.last_metadata['mask'], [1, 1, 0, 0, 0, 0, 0])

        # aim_age > 300 且观测里 faction 非法时应清窗并返回 None，不得抛出未捕获异常
        p_bad = packet(7)
        p_bad['observation'][m.FEATURE['faction']] = 99
        p_bad['mask'] = [0, 1, 0, 0, 0, 1, 101, 0]
        p_bad['sources']['aim']['local_age_ms'] = 301
        w2.offer(p_bad, .6)
        self.assertIsNone(w2.sample(.6))
        self.assertEqual(w2.reason, 'invalid_encoding')
        # A new combination sequence cannot refresh a stale sub-source.
        p = packet(7); p['sources']['pose']['local_age_ms'] = 495
        w.offer(p, .58)
        self.assertIsNone(w.sample(.6))
        self.assertEqual(w.reason, 'critical_source_stale')

    def test_malformed_legacy_and_replay_do_not_pass(self):
        for change in ({'schema_hash': 'sentry-obs-v10-105'}, {'sequence': 2},
                       {'frame_valid': 1}, {'observation': [0.]*105}, {'observation': ['bad']*149}, {'navigation_phase': True}, {'mask': [0]*6}, {'mask': [0]*8}, {'sources': {}}):
            w = self.warm()
            with self.assertRaises(ValueError):
                p = packet(6); p.update(change)
                w.offer(p, .5)
            self.assertFalse(w.frames)
            self.assertIsNone(w.packet)
        w = self.warm()
        with self.assertRaises(ValueError):
            w.offer(packet(3), .5)
        self.assertIsNone(w.sample(.5))

    def test_simulation_and_deployment_share_exact_encoder(self):
        live = m.ObservationWindow(clock_kind='monotonic')
        sim = m.ObservationWindow(clock_kind='simulation')
        for i in range(5):
            p = packet(i+1)
            live.offer(p, 10000+i*.1); sim.offer(p, i*.1)
            a, b = live.sample(10000+i*.1), sim.sample(i*.1)
        np.testing.assert_array_equal(a, b)
        self.assertEqual(sim.last_metadata['clock_kind'], 'simulation')

    def test_process_restart_and_retired_producer_replay(self):
        w = self.warm()
        w.offer(packet(1, producer_instance='new-process'), .5)
        self.assertIsNone(w.sample(.5))
        self.assertEqual(len(w.frames), 1)
        with self.assertRaises(ValueError):
            w.offer(packet(6), .55)
        self.assertFalse(w.frames)

    def test_malformed_future_packet_does_not_poison_valid_producer(self):
        w = self.warm()
        bad = packet(2147483647, producer_instance='bad-producer', mask=[])
        with self.assertRaises(ValueError):
            w.offer(bad, .45)
        w.offer(packet(6), .5)
        self.assertIsNone(w.sample(.5))
        self.assertEqual(len(w.frames), 1)

    def test_bundle_contract_rejects_old_normalization_and_dtype(self):
        valid = dict(input_provenance=m.preprocessing_provenance(), dtype='float64')
        m.validate_bundle_provenance(valid)
        for changes in ({'dtype': 'float32'}, {'mean': [0.]*149}, {'input_provenance': {}}):
            with self.assertRaises(ValueError):
                m.validate_bundle_provenance(dict(valid, **changes))

    def test_bundle_contract_accepts_audited_trainer_fingerprint_and_rejects_tampering(self):
        trainer_fp = '630f8640115f64418c874f5062c64599aad4aa02d3c189e5b9693d01c18a7c4a'
        self.assertEqual(m.ENCODER_LOGIC_HASH, 'dbafcacefd810c7ea914d13bb731f9f72490b06cfb01664d6af5bd6efc9136d6')
        prov = m.preprocessing_provenance()
        trainer_prov = dict(prov, preprocessing_fingerprint=trainer_fp)
        m.validate_bundle_provenance(dict(input_provenance=trainer_prov, dtype='float64'))

        bad_cases = (
            dict(prov, preprocessing_fingerprint='0'*64),
            dict(prov, manifest_sha256='0'*64),
            dict(prov, model_dim=321),
            {k: v for k, v in prov.items() if k != 'window_frames'},
            dict(prov, extra_key=1),
        )
        for bad_prov in bad_cases:
            with self.assertRaises(ValueError):
                m.validate_bundle_provenance(dict(input_provenance=bad_prov, dtype='float64'))

        original_hash = m.ENCODER_LOGIC_HASH
        try:
            m.ENCODER_LOGIC_HASH = '1'*64
            with self.assertRaises(ValueError):
                m.validate_bundle_provenance(dict(input_provenance=trainer_prov, dtype='float64'))
            m.validate_bundle_provenance(dict(input_provenance=prov, dtype='float64'))
        finally:
            m.ENCODER_LOGIC_HASH = original_hash


if __name__ == '__main__':
    unittest.main()
