"""Diagnostic TorchScript pair fixtures; never trained, deployed or exported as real models."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
from typing import List
import unittest
import numpy as np
import torch
from torch import nn

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import hrl_runtime as rt
import hrl_goals as g
import policy_contract as obs
import hrl_actions as a
from hrl_runtime_test import state, mask, legal
POINTS = g.POINT_IDS


class ManagerFixture(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder=nn.Sequential(nn.Linear(g.INPUT_DIM,256),nn.SiLU(),nn.Linear(256,256),nn.SiLU())
        self.actor=nn.Linear(256,12);self.critic=nn.Linear(256,1)
        self.double()
        for layer in self.encoder:
            if isinstance(layer,nn.Linear):nn.init.xavier_uniform_(layer.weight);nn.init.zeros_(layer.bias)
        for layer in (self.actor,self.critic):nn.init.zeros_(layer.weight);nn.init.zeros_(layer.bias)
    def forward(self,x):
        hidden=self.encoder(x)
        return self.actor(hidden),self.critic(hidden).squeeze(-1)


class WorkerFixture(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder=nn.Sequential(nn.Linear(g.INPUT_DIM,256),nn.SiLU(),nn.Linear(256,256),nn.SiLU())
        self.critic=nn.Linear(256,1)
        self.prefix=nn.Embedding(6554,16)
        vocabulary=a.action_manifest(POINTS)['vocabulary']
        self.heads=nn.ModuleList(nn.Linear(256+5*16,len(vocabulary['route' if name.startswith('route_') else name])) for name in a.HEADS)
        self.double()
        for layer in self.encoder:
            if isinstance(layer,nn.Linear):nn.init.xavier_uniform_(layer.weight);nn.init.zeros_(layer.bias)
        for layer in list(self.heads)+[self.critic]:nn.init.zeros_(layer.weight);nn.init.zeros_(layer.bias)
    @torch.jit.export
    def encode(self,x):
        h=self.encoder(x)
        return h,self.critic(h).squeeze(-1)
    @torch.jit.export
    def head(self,h,head_id:int,prefix:torch.Tensor):
        encoded=torch.zeros((h.size(0),5,16),dtype=h.dtype,device=h.device)
        if prefix.size(1)>0:encoded[:,:prefix.size(1),:]=self.prefix(prefix)
        x=torch.cat((h,encoded.flatten(1)),dim=1)
        # TorchScript indexes heterogeneous ModuleLists by literal unrolling.
        result=torch.empty((0,0),dtype=h.dtype,device=h.device)
        for i,module in enumerate(self.heads):
            if i==head_id:result=module(x)
        return result
    def forward(self,x):return self.encode(x)


def write_pair(root):
    manager=torch.jit.script(ManagerFixture());worker=torch.jit.script(WorkerFixture())
    manager.save(str(root/'manager.pt'));worker.save(str(root/'worker.pt'))
    decoder=a.ActionDecoder(POINTS)
    metadata=dict(format='sentry-hrl-torchscript-v1',dtype='float64',pair_id='test-untrained',
                  input_provenance=obs.preprocessing_provenance(),goal_sha256=g.GOAL_HASH,
                  action_sha256=a.manifest_hash(decoder.manifest),point_table_sha256=g.CATALOG['point_table_sha256'],
                  points=POINTS,input_dim=g.INPUT_DIM,hidden=[256,256],activation='SiLU',conditional_embedding_dim=16)
    for name in ('manager','worker'):metadata[name+'_sha256']=hashlib.sha256((root/(name+'.pt')).read_bytes()).hexdigest()
    (root/'manifest.json').write_text(json.dumps(metadata))
    return metadata


class TorchPairTests(unittest.TestCase):
    def test_real_float64_forward_and_active_prefix_scores(self):
        torch.set_num_threads(1)
        with tempfile.TemporaryDirectory(prefix='hrl-diagnostic-') as tmp:
            root=Path(tmp);write_pair(root)
            pair=rt.TorchScriptPair(root,POINTS)
            x=g.model_input(np.zeros(obs.WINDOW_DIM,np.float64),0)
            logits,value=pair.manager(x)
            self.assertEqual(logits.dtype,np.float64);self.assertEqual(value,0.)
            np.testing.assert_array_equal(logits,np.zeros(12))
            worker,worker_value=pair.worker(g.model_input(np.zeros(obs.WINDOW_DIM,np.float64),2))
            first=a.ActionDecoder(POINTS).decode(state(),mask(),legal(),2,worker)
            again=a.ActionDecoder(POINTS).decode(state(),mask(),legal(),2,worker,saved=first['factors'])
            self.assertAlmostEqual(first['logp'],again['logp'],places=12)
            self.assertEqual(worker_value,0.)
            self.assertEqual(first['wire'][8],114)
            self.assertEqual(first['wire'][9],0)
            # Independent pair loads preserve same-input logits/value exactly.
            other=rt.TorchScriptPair(root,POINTS)
            np.testing.assert_array_equal(other.manager(x)[0],logits)
            # Audited training-side preprocessing_fingerprint loads identically, while unknown fingerprints fail.
            metadata=json.loads((root/'manifest.json').read_text())
            metadata['input_provenance']['preprocessing_fingerprint']='630f8640115f64418c874f5062c64599aad4aa02d3c189e5b9693d01c18a7c4a'
            (root/'manifest.json').write_text(json.dumps(metadata))
            trainer_pair=rt.TorchScriptPair(root,POINTS)
            np.testing.assert_array_equal(trainer_pair.manager(x)[0],logits)
            metadata['input_provenance']['preprocessing_fingerprint']='0'*64
            (root/'manifest.json').write_text(json.dumps(metadata))
            with self.assertRaises(ValueError):rt.TorchScriptPair(root,POINTS)
            # Guard against mismatched pair metadata and bytes.
            metadata=write_pair(root)
            metadata['dtype']='float32'
            (root/'manifest.json').write_text(json.dumps(metadata))
            with self.assertRaises(ValueError):rt.TorchScriptPair(root,POINTS)
            metadata['dtype']='float64';(root/'manifest.json').write_text(json.dumps(metadata))
            with (root/'worker.pt').open('ab') as stream:stream.write(b'bad')
            with self.assertRaises(ValueError):rt.TorchScriptPair(root,POINTS)


if __name__=='__main__':unittest.main()
