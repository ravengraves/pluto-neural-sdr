"""Exercise the RBD1 upload/readback contract without a radio."""
import json
from pathlib import Path
import shutil
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'host'))
from load_rich_demod import ABI, MODELS, checked_images, provision_rich


class IdleModem:
    def __init__(self):
        self.regs={0:0x4b424e4e,1:0x9ffff,2:0,40:0,44:0x8000,61:ABI}
        self.mem={0xac01:ABI,0xac00:0}
        for mod,entry in enumerate(json.loads((MODELS/'manifest.json').read_text())['models']):
            self.mem[0xa002+(mod<<10)]=entry['schema']
        self.addr=0
        self.writes=0

    def reg_get_many(self,keys):
        return [self.regs[k] for k in keys]

    def reg_set(self,addr,data):
        self.regs[addr]=data

    def bus_read(self,addr,count):
        return [self.mem[addr+i] for i in range(count)]

    def op_write(self,addr,value):
        return (addr,value)

    def batch(self,operations):
        for addr,value in operations:
            if addr==41:
                self.addr=value
            else:
                assert addr==42
                if self.addr==0xac00:
                    self.mem[self.addr] |= 1<<value
                    self.regs[44] |= 1<<(12+value)
                else:
                    self.mem[self.addr]=value
                self.addr+=1
                self.writes+=1


def test_verify_and_upload():
    modem=IdleModem()
    result=provision_rich(modem,decoder=True)
    assert result['decoder_words_verified']==912
    assert modem.regs[40]==4 and modem.mem[0xac00]==7
    modem.regs[40]=0
    before=modem.writes
    provision_rich(modem,verify_only=True)
    assert modem.writes==before
    modem.mem[0xa012]^=1
    with pytest.raises(RuntimeError,match='readback'):
        provision_rich(modem,verify_only=True)


def test_schema_mismatch_before_upload():
    modem=IdleModem()
    modem.mem[0xa802]^=1
    with pytest.raises(ValueError,match='schema'):
        provision_rich(modem)
    assert modem.writes==0


def test_corrupt_bytecode(tmp_path):
    folder=tmp_path/'models'
    shutil.copytree(MODELS,folder)
    with (folder/'mod0.rbd').open('ab') as f:
        f.write(b'x')
    with pytest.raises(ValueError,match='checksum'):
        checked_images(folder)
