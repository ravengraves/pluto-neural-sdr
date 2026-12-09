"""Read, provision and verify RBD1 soft-demapper programs on a major9 modem."""
import hashlib
import json
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'nn'))
from rich_bytecode import ABI, MODELS, compile_model, engine_bus_words


def checked_images(directory):
    directory = Path(directory)
    manifest = json.loads((directory/'manifest.json').read_bytes())
    if manifest['abi'] != ABI or [m['mod'] for m in manifest['models']] != [0,1,2]:
        raise ValueError('expected three resident RBD1 programs')
    images = []
    for mod, entry in enumerate(manifest['models']):
        image = directory/f'mod{mod}.rbd'
        source = directory/f'mod{mod}_history_compact.json'
        kbd = directory/f'mod{mod}.kbd'
        data = image.read_bytes()
        source_bytes = source.read_bytes()
        if (entry['engine_image'] != kbd.name or hashlib.sha256(kbd.read_bytes()).hexdigest() != entry['engine_sha256'] or
                entry['source'] != source.name or entry['image'] != image.name or
                hashlib.sha256(source_bytes).hexdigest() != entry['source_sha256'] or
                hashlib.sha256(data).hexdigest() != entry['image_sha256']):
            raise ValueError(f'RBD1 mod{mod} checksum mismatch')
        program = json.loads(source_bytes)
        words = engine_bus_words(kbd)
        if (program['mod'] != mod or words != compile_model(program) or entry['schema'] != words[2] or entry['words'] != len(words)
                or data != struct.pack(f'<{len(words)}I', *words)):
            raise ValueError(f'RBD1 mod{mod} bytecode differs from source')
        images.append((words,entry['image_sha256']))
    return images


def provision_rich(client, directory=MODELS, *, history=False, decoder=False, verify_only=False):
    ident,version,mode,ctrl,capability = client.reg_get_many([0,1,2,40,61])
    if ident != 0x4b424e4e or version >> 16 != 9 or mode or capability != ABI:
        raise ValueError('RBD1 provisioning requires an idle major9 modem with RBD1 capability')
    images = checked_images(directory)
    if verify_only and (ctrl & 5 or history or decoder):
        raise ValueError('readback requires disabled history and rich decoder')
    disabled = ctrl & ~5
    if not verify_only:
        client.reg_set(40, disabled)
    if client.bus_read(0xac01,1) != [ABI]:
        raise ValueError('engine bus does not report RBD1')
    # Validate all quantizer schemas against the bitstream before invalidating any slot.
    for mod,(words,_) in enumerate(images):
        if client.bus_read(0xa002+(mod<<10),1) != [words[2]]:
            raise ValueError(f'RBD1 mod{mod} input feature schema differs from bitstream')
    for mod,(words,_) in enumerate(images):
        base = 0xa000+(mod<<10)
        if not verify_only:
            client.batch([client.op_write(41,base), *(client.op_write(42,w) for w in words)])
        if client.bus_read(base,len(words)) != words:
            raise RuntimeError(f'RBD1 mod{mod} readback mismatch')
        if not verify_only:
            client.batch([client.op_write(41,0xac00), client.op_write(42,mod)])
    if client.bus_read(0xac00,1) != [7]:
        raise RuntimeError('incomplete rich demapper residency')
    requested = disabled | int(history) | (int(decoder)<<2)
    if not verify_only:
        client.reg_set(40,requested)
    actual,status = client.reg_get_many([40,44])
    if actual != requested or status & 0xf000 != 0xf000:
        raise RuntimeError('rich demapper status mismatch')
    return dict(version=f'0x{version:08x}', decoder_abi=f'0x{ABI:08x}',
                model_sha256={f'mod{m}.rbd':sha for m,(_,sha) in enumerate(images)},
                decoder_words_verified=sum(len(words) for words,_ in images),
                ctrl=f'0x{actual:08x}', status=f'0x{status:08x}')
