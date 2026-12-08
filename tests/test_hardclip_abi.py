"""Hardclip model/board compatibility and checked provisioning without radios."""
import json
from pathlib import Path
import shutil
import sys

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'host'),str(ROOT/'sim/golden')]
from kbd_image import DEFAULT_MODELS, LEGACY_MODELS, HARDCLIP_ABI, hw_compat, read_kbd
from load_neural_llr import check_program_activation
from provision_neural import checked_bundle, provision
from bnn_dec_golden import Network, hardclip_rom, tanh_rom


def test_explicit_activation_major_and_signature():
    clip,_,_=read_kbd(DEFAULT_MODELS/'joint_plane.kbd')
    legacy,_,_=read_kbd(LEGACY_MODELS/'joint_plane.kbd')
    assert hw_compat(0x8ffff,clip,plane_activation=HARDCLIP_ABI) is None
    assert hw_compat(0x7ffff,legacy) is None
    assert hw_compat(0x8ffff,clip,plane_activation=0)
    assert hw_compat(0x8ffff,clip)
    assert hw_compat(0x7ffff,clip)
    assert hw_compat(0x8ffff,legacy,plane_activation=HARDCLIP_ABI)


def test_bundle_marker_and_hash(tmp_path):
    checked_bundle(DEFAULT_MODELS,0x8ffff,HARDCLIP_ABI)
    checked_bundle(LEGACY_MODELS,0x7ffff,0)
    with pytest.raises(ValueError):
        checked_bundle(DEFAULT_MODELS,0x7ffff,0)
    with pytest.raises(ValueError):
        checked_bundle(LEGACY_MODELS,0x8ffff,HARDCLIP_ABI)
    target=tmp_path/'copy'
    shutil.copytree(DEFAULT_MODELS,target)
    with (target/'mod0.json').open('a') as f:f.write(' ')
    with pytest.raises(ValueError,match='SHA256'):
        checked_bundle(target,0x8ffff,HARDCLIP_ABI)
    legacy=json.loads((LEGACY_MODELS/'mod0.json').read_text())
    clip=json.loads((DEFAULT_MODELS/'mod0.json').read_text())
    with pytest.raises(ValueError):
        check_program_activation(legacy,0x8ffff,HARDCLIP_ABI)
    with pytest.raises(ValueError):
        check_program_activation(clip,0x7ffff,0)


def test_model_header_selects_exact_integer_activation():
    for folder,activation in [(DEFAULT_MODELS,'hardclip'),(LEGACY_MODELS,'tanh')]:
        h,r,a=read_kbd(folder/'joint_plane.kbd')
        net=Network.from_header(h,r,a)
        assert net.activation==activation
        for mod,s in enumerate([1,2,0]):
            rom=np.array(net.rom_for(mod))
            if activation=='hardclip':
                want=np.clip(np.arange(-512,512)<<s,-128,127)<<4
            else:
                want=tanh_rom()
            np.testing.assert_array_equal(rom,want)
            dots=np.arange(-128,128,2)
            idx=np.clip((dots*np.array(net.A[mod])+64*np.array(net.B[mod]))>>12,-512,511)+512
            np.testing.assert_array_equal(net.finalise(dots.tolist(),mod),rom[idx])


def test_provision_preserves_independent_disabled_defaults(monkeypatch):
    class Fake:
        def __init__(self):
            self.regs={0:0x4B424E4E,1:0x8ffff,2:0,61:HARDCLIP_ABI,39:0x6000,
                       'BNN_CTRL':0x5,'BNN_STATUS':0xf000}
            self.writes=[]
        def reg_get(self,k):return self.regs[k]
        def reg_get_many(self,keys):return [self.reg_get(k) for k in keys]
        def reg_set(self,k,v):self.writes.append((k,v));self.regs[k]=v
        def bus_read(self,addr,count):
            assert count==1
            return [read_kbd(DEFAULT_MODELS/'joint_plane.kbd')[2][addr-0x1000]&0xffff]
        def ensure_image(self,path):self.writes.append(('plane',Path(path).name));return 3
        def swap(self,slot,**opts):
            assert slot==3 and opts==dict(verify=True,rows=0,load_only=True)
            return dict(mismatches=0)
    a=Fake()
    monkeypatch.setattr('provision_neural.load_many',
                        lambda client,programs: client.writes.append(('decoders',[p['mod'] for p in programs])))
    result=provision(a)
    assert a.regs['BNN_CTRL']==0xf00 and result['decoder_rows_verified']==3072 and result['session_counters']
    assert a.writes==[('plane','joint_plane.kbd'),('decoders',[0,1,2]),('BNN_CTRL',0xf00)]
    active=Fake();provision(active,enable_plane=True,enable_decoder=True)
    assert active.regs['BNN_CTRL']==0xf05
    bad=Fake();bad.regs[61]=0
    with pytest.raises(ValueError):provision(bad)
    assert bad.writes==[]


def test_counter_deltas_reject_reset_without_rejecting_wrap():
    from counter_delta import counter_delta
    assert counter_delta(70,90)==20
    assert counter_delta(0xfffffff0,5)==21
    with pytest.raises(ValueError,match='session reset'):
        counter_delta(90000,5)
