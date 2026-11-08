import importlib.util
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np

path=Path(__file__).resolve().parents[1]/'tools/rl_inference_node.py'
spec=importlib.util.spec_from_file_location('inference',path)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

class ContractTest(unittest.TestCase):
    def test_schema(self):
        self.assertEqual(m.OBS_DIM,103)
        self.assertEqual(len(set(m._SPEC['features'])),103)
        self.assertEqual(m.FEATURE['own_outpost_known'],46)
        self.assertEqual(m.FEATURE['enemy_outpost_control'],51)
        self.assertEqual(m.FEATURE['aim_count'],80)
    def test_masks(self):
        self.assertEqual(m.parse_mask([0,1,0,0,1,7,1,101,0])[1],[[7],[101],[]])
        for data in [[],[0]*6,[0,0,0,0,-1,0,0],[0,0,0,0,0,0,0,9]]:
            with self.assertRaises(ValueError):m.parse_mask(data)
    def test_invalid_packet_clears_cache(self):
        node=object.__new__(m.RlInferenceNode)
        node.packet=('old',)
        packet=SimpleNamespace(schema_hash='v4',observation=[0.0]*103,sequence=0,mask=[0]*7)
        node.on_input(packet)
        self.assertIsNone(node.packet)
        packet.schema_hash='sentry-obs-v7-103'
        node.on_input(packet)
        self.assertIsNone(node.packet)
        packet.schema_hash=m.SCHEMA_HASH
        node.on_input(packet)
        self.assertIsNotNone(node.packet)
        packet.observation[5]=float('nan')
        node.on_input(packet)
        self.assertIsNone(node.packet)

    def packet(self, faction=1):
        x=np.full(103,-1.,dtype=float)
        x[0:2]=[10,200]
        x[m.FEATURE['faction']]=faction
        x[m.FEATURE['pose_known']]=0
        x[m.FEATURE['aim_count']]=3
        base=100 if faction==1 else 0
        for i,role in enumerate((6,3,7)):
            x[81+4*i:85+4*i]=[1,base+role,2+i,.1*i]
        return x

    def test_aerial_track_does_not_discard_ground_targets(self):
        for faction in (1,2):
            raw=self.packet(faction)
            x=m._contract.canonical_observation(raw)
            self.assertEqual(x[80],2)
            np.testing.assert_allclose(x[81:89],[1,3,3,.1,1,7,4,.2],rtol=1e-7)
            np.testing.assert_array_equal(x[89:93],[0,-1,-1,-1])
            self.assertEqual(raw[80],3,'cleaning must not mutate ROS data')
            base=100 if faction==1 else 0
            self.assertEqual(m._contract.canonical_targets([base+6,base+3,base+7],faction),[3,7])

    def test_all_aerial_tracks_leave_empty_tracking_list(self):
        raw=self.packet();raw[80]=1
        x=m._contract.canonical_observation(raw)
        self.assertEqual(x[80],0)
        self.assertTrue(all(x[i]==0 for i in range(81,101,4)))
        self.assertEqual(m._contract.canonical_targets([106],1),[])

    def test_global_blue_coordinates_rotate_once_for_model_and_preserve_unknowns(self):
        outputs=[]
        for faction in (1,2):
            raw=self.packet(faction)
            values=[('pose_known',1),('pos_x',2.61 if faction==1 else 25.39),
                    ('pos_y',1.52 if faction==1 else 13.48)]
            for prefix in ('mate_1','mate_3','mate_4','enemy_1','enemy_3','enemy_4','enemy_7'):
                known=prefix+('_position_known' if prefix.startswith('mate') else '_known')
                values.extend([(known,1),(prefix+'_dx_map',4 if faction==1 else -4),
                               (prefix+'_dy_map',-1 if faction==1 else 1)])
            for name,value in values:raw[m.FEATURE[name]]=value
            original=raw.copy()
            transformed=m._contract.canonical_observation(raw)
            np.testing.assert_array_equal(raw,original)
            outputs.append(transformed)
        np.testing.assert_allclose(outputs[0],outputs[1],atol=1e-6)
        raw=self.packet(2)
        raw[m.FEATURE['enemy_1_known']]=0
        raw[m.FEATURE['enemy_1_dx_map']]=-1
        raw[m.FEATURE['enemy_1_dy_map']]=-1
        transformed=m._contract.canonical_observation(raw)
        self.assertEqual(transformed[m.FEATURE['pos_x']],-1)
        self.assertEqual(transformed[m.FEATURE['enemy_1_dx_map']],-1)
        self.assertEqual(m._contract.PREPROCESSING,'referee-to-own-v3')

    def test_identity_and_malformed_tracks_still_reject(self):
        for invalid in (3,99,103.5):
            raw=self.packet();raw[82]=invalid
            with self.assertRaises(ValueError):m._contract.canonical_observation(raw)
            with self.assertRaises(ValueError):m._contract.canonical_targets([invalid],1)
        raw=self.packet();raw[80]=6
        with self.assertRaises(ValueError):m._contract.canonical_observation(raw)

    def test_deploy_bundle_checks_actual_stats_and_preprocessing(self):
        bundle=dict(input_provenance=m._contract.preprocessing_provenance(),
                    ppo_updates=1,normalization_count=2,mean=[0.]*103,std=[1.]*103,normalization_clip=10.)
        bundle['normalization_sha256']=m._contract.normalization_digest(bundle['mean'],bundle['std'],10.)
        m._contract.validate_bundle_provenance(bundle)
        for key,value in [('input_provenance',{'preprocessing':'own-side-v1'}),
                          ('ppo_updates',0),('ppo_updates',True),('ppo_updates',1.5),
                          ('normalization_count',0),('normalization_sha256','old')]:
            changed=dict(bundle);changed[key]=value
            with self.assertRaises(ValueError):m._contract.validate_bundle_provenance(changed)
        changed=dict(bundle);changed['std']=[2.]*103
        with self.assertRaises(ValueError):m._contract.validate_bundle_provenance(changed)

if __name__=='__main__':unittest.main()
