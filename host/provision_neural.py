"""Verify and provision matching resident RX models on idle major7/8/9 hardware."""
import argparse
import hashlib
import json
import zlib
from pathlib import Path

from kbd_image import DEFAULT_MODELS, HARDCLIP_ABI, HARDCLIP_MAJOR, hw_compat, read_kbd
from load_neural_llr import check_program_activation, load_many
from pluto_ctl import bootstrap, CtlClient
from load_rich_demod import provision_rich, MODELS as RICH_MODELS

REQUIRED = ['joint_plane.kbd', *(f'mod{m}.json' for m in range(3))]


def checked_bundle(models: Path, version: int, capability: int):
    """Check all bytes and both activation ABIs before any model write."""
    models = Path(models)
    hashes = {name: hashlib.sha256((models/name).read_bytes()).hexdigest() for name in REQUIRED}
    manifest = models/'SHA256SUMS'
    if manifest.exists():
        expected = {}
        for line in manifest.read_text().splitlines():
            sha, name = line.split()
            if name in expected or Path(name).name != name:
                raise ValueError('invalid model checksum manifest')
            expected[name] = sha
        for name,sha in expected.items():
            if hashlib.sha256((models/name).read_bytes()).hexdigest()!=sha:
                raise ValueError(f'model bundle SHA256 mismatch: {name}')
        if any(expected.get(name) != sha for name, sha in hashes.items()):
            raise ValueError('model bundle SHA256 mismatch')
    elif version >> 16 == HARDCLIP_MAJOR:
        raise ValueError('hardclip model bundle requires SHA256SUMS')
    hdr,_,_ = read_kbd(models/'joint_plane.kbd')
    error = hw_compat(version, hdr, plane_activation=capability)
    if error:
        raise ValueError(error)
    if hdr['mod'] != 255 or hdr['n_outputs'] != 128:
        raise ValueError('expected the joint multi-modulation plane')
    programs = [json.loads((models/f'mod{m}.json').read_text()) for m in range(3)]
    if [p['mod'] for p in programs] != [0,1,2]:
        raise ValueError('decoder program modulation mismatch')
    for program in programs:
        check_program_activation(program, version, capability)
    return hdr, programs, hashes


def check_canonical_selector_words(client, models):
    # The legacy daemon's image verifier tolerates a runtime-rewritten A_BASE
    # word; provisioning must instead confirm exact canonical program selectors.
    _,_,aux=read_kbd(Path(models)/'joint_plane.kbd')
    for addr in (4,0x1b):
        actual=client.bus_read(0x1000+addr,1)[0]&0xffff
        if actual!=(aux[addr]&0xffff):
            raise RuntimeError(f'noncanonical plane program selector AUX[{addr:#x}]')


def provision(client, models=None, *, enable_plane=False, enable_decoder=False, enable_history=False):
    ident, version, mode = client.reg_get_many([0,1,2])
    if ident != 0x4B424E4E or mode:
        raise ValueError('provision requires an idle kbnn modem')
    if version >> 16 == 9:
        return provision_rich(client, models or RICH_MODELS, history=enable_history or enable_plane,
                              decoder=enable_decoder)
    if enable_history:
        raise ValueError('pilot-history correction requires a major9 receiver')
    models = models or DEFAULT_MODELS
    capability = client.reg_get(61) if version >> 16 == HARDCLIP_MAJOR else 0
    hdr,programs,hashes = checked_bundle(Path(models),version,capability)
    # Verify full plane readback, not only a row sample.
    slot=client.ensure_image(str(Path(models)/'joint_plane.kbd'))
    if slot!=3:
        raise RuntimeError('unexpected joint plane slot')
    result=client.swap(slot,verify=True,rows=0,load_only=True)
    if result['mismatches']:
        raise RuntimeError('full plane readback mismatch')
    check_canonical_selector_words(client,models)
    load_many(client,programs) # verifies all 1024 packed rows per modulation
    requested=0xf00 | (1 if enable_plane else 0) | (4 if enable_decoder else 0)
    client.reg_set('BNN_CTRL',requested)
    ctrl,status = client.reg_get_many(['BNN_CTRL','BNN_STATUS'])
    if ctrl!=requested or status & 0xf000 != 0xf000:
        raise RuntimeError(f'provision readback mismatch ctrl={ctrl:#x} status={status:#x}')
    return dict(version=f'0x{version:08x}', plane_activation=f'0x{capability:08x}',
                model_sha256=hashes, session_counters=bool(client.reg_get(39)&(1<<14)), plane_readback=result,
                canonical_selector_words_verified=True,decoder_rows_verified=3072,ctrl=f'0x{ctrl:08x}',status=f'0x{status:08x}')


def verify_resident(client, models=None):
    """Read only, with the receiver idle and both stages disabled."""
    ident,version,mode,ctrl,status=client.reg_get_many([0,1,2,40,44])
    if version >> 16 == 9:
        return provision_rich(client, models or RICH_MODELS, verify_only=True)
    models = models or DEFAULT_MODELS
    if ident!=0x4B424E4E or mode or ctrl!=0xf00 or status&0xf000!=0xf000:
        raise ValueError('verify requires idle, fully resident models with both enables off')
    capability=client.reg_get(61) if version>>16==HARDCLIP_MAJOR else 0
    _,programs,hashes=checked_bundle(Path(models),version,capability)
    data=(Path(models)/'joint_plane.kbd').read_bytes()
    slot=client.info(3)
    if not slot['valid'] or slot['size']!=len(data) or slot['crc']!=(zlib.crc32(data)&0xffffffff):
        raise ValueError('daemon slot 3 is not the exact requested plane image')
    verification=client.verify(3,rows=0)
    if verification['mismatches']:
        raise RuntimeError('resident plane readback mismatch')
    check_canonical_selector_words(client,models)
    from neural_llr import pack_rows
    for mod,p in enumerate(programs):
        want=pack_rows(p).tolist()
        if client.bus_read(0x7000+1024*mod,1024)!=want:
            raise RuntimeError(f'resident decoder {mod} readback mismatch')
    return dict(version=f'0x{version:08x}',plane_activation=f'0x{capability:08x}',
                model_sha256=hashes,session_counters=bool(client.reg_get(39)&(1<<14)),plane_readback=verification,canonical_selector_words_verified=True,decoder_rows_verified=3072,
                ctrl=f'0x{ctrl:08x}',status=f'0x{status:08x}')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ip',required=True)
    p.add_argument('--models',type=Path,help='override the firmware-specific bundle')
    p.add_argument('--verify-only',action='store_true',help='read back complete idle disabled model bundle without writes')
    p.add_argument('--plane',choices=('off','on'),default='off')
    p.add_argument('--history',choices=('off','on'),default='off',help='enable major9 pilot history')
    p.add_argument('--decoder',choices=('off','on'),default='off')
    a=p.parse_args()
    if a.verify_only and (a.plane=='on' or a.history=='on' or a.decoder=='on'):
        p.error('--verify-only requires both enables off')
    client=CtlClient(a.ip) if a.verify_only else bootstrap(a.ip,images=[])
    try:
        result=verify_resident(client,a.models) if a.verify_only else provision(
            client,a.models,enable_plane=a.plane=='on',enable_decoder=a.decoder=='on',enable_history=a.history=='on')
        print(json.dumps(result,indent=2))
    finally:
        client.close()
