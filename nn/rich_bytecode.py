"""Compile frozen rich demappers for the RBD1 four-lane folded BNN engine."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'host'))
from kbd_image import read_kbd, write_kbd

MODELS = ROOT / 'nn/models/compact_history'
ABI = 0x52424431
FROZEN_HASH = '2f80a71d5913472dc7f09ba6fee20dc05f828df3d24e07684b84e6e88ad31162'


def pack(bits):
    return sum((int(b) & 1) << i for i, b in enumerate(bits))


def schema(p):
    spec = [p['axis_thresholds'], p['context_features'], p['weight_thresholds']]
    digest = hashlib.sha256(json.dumps(spec, separators=(',', ':')).encode()).digest()
    return int.from_bytes(digest[:4], 'little')


def row(words, auxiliary):
    return [part for w in words for part in (w & 0xffffffff, w >> 32)] + [auxiliary & 0xffffffff] + [0]*7


def compile_model(p):
    m = p['mod']
    n = p['context_input_bits']
    if (m not in range(3) or p['active_width'] != 56 or p['context_width'] != 8 or
            p['base_width'] != 48 or p['active_pairs'] != m+1 or p['head']['shift'] != 3 or
            p['head']['sign_restore_pairs'] != [0] or
            n != sum(len(f['thresholds']) for f in p['context_features'])):
        raise ValueError('unsupported RBD1 architecture')
    names = ['abs_axis','abs_companion','weight','same_sign','axis','delta_re','delta_im','age','valid','drift']
    names += ['neighbor_delta_re','neighbor_delta_im','spatial_re','spatial_im','left_weight_delta']
    groups = p['context_features']
    if ([g['name'] for g in groups] != names or
            [len(g['thresholds']) for g in groups[:5]] != [5,5,3,1,1] or
            n != 45 or groups[0]['thresholds'] != groups[1]['thresholds'] or
            groups[4]['thresholds'] != [1] or
            len(p['axis_thresholds']) != 48 or len(p['weight_thresholds']) != 3 or
            any(not 0 <= threshold <= 128 for threshold in p['axis_thresholds'])):
        raise ValueError('feature schema cannot be represented by RBD1')
    # Two four-word instructions, each encoded as eight little-endian u16s.
    # Flags, input width, output count, weight base, aux base, source, dest, reserved.
    ctx = [0, n, 8, 0, 0, 0, 48, 0]
    head = [14, 56, m+1, 2, 2, 0, 0, 3]  # OUT | LAST | SIGNED8
    descriptors = list(struct.unpack('<8I', struct.pack('<16H', *ctx, *head)))
    result = [ABI, m, schema(p), 2+8*(m+1), *descriptors, 0, 0, 0, 0]
    for j in range(0, 8, 4):
        weights, limits = [], []
        for i in range(j, j+4):
            w = p['binary_weights'][i]
            if len(w) != n or any(v not in (-1, 1) for v in w):
                raise ValueError('invalid bipolar context row')
            weights.append(pack(v > 0 for v in w))
            limit = (n-p['dot_thresholds'][i])//2
            if not 0 <= limit <= 64:
                raise ValueError('context mismatch limit exceeds instruction width')
            limits.append(limit)
        result += row(weights, sum(t << (8*i) for i,t in enumerate(limits)))
    for pair in range(m+1):
        for b in range(4):
            weights = p['head']['weights_s8'][pair][b]
            if len(weights) != 56 or any(not -128 <= v < 128 for v in weights):
                raise ValueError('invalid signed head row')
            planes = [pack((v >> k) & 1 for v in weights) for k in range(8)]
            bias = p['head']['bias_s32'][pair][b] - sum(weights)
            if not -32768 <= bias < 32768:
                raise ValueError('adjusted head bias exceeds signed16')
            result += row(planes[:4], bias)
            result += row(planes[4:], 0)
    return result


def write_engine_image(path, program, words, source_bytes):
    """Use the existing KBNNDENS format and WRAM/AUX record writer."""
    mod = program['mod']
    header = dict(feature_spec_version=5, hw_version_min=0x90000, vw=256, levels=0,
                  wdepth=32, xdepth=128, n_features=program['context_input_bits'],
                  n_outputs=2*(mod+1), model_kind=2, mod=mod,
                  sha1=hashlib.sha1(source_bytes).hexdigest())
    descriptors = struct.unpack('<16H', struct.pack('<8I', *words[4:12]))
    aux = dict(enumerate(descriptors))
    aux[16], aux[17] = words[2] & 65535, words[2] >> 16
    rows = {}
    for i in range(words[3]):
        offset = 16*(i+1)
        rows[i] = sum(words[offset+k] << (32*k) for k in range(8))
        value = words[offset+8]
        aux[32+2*i], aux[33+2*i] = value & 65535, value >> 16
    write_kbd(path, header, rows, aux)


def engine_bus_words(path):
    """Translate a major9 KBD into its sequential bank upload words."""
    header, rows, aux = read_kbd(path)
    mod = header['mod']
    count = 2+8*(1+mod)
    if (header['model_kind'] != 2 or header['feature_spec_version'] != 5 or
            header['hw_version_min'] != 0x90000 or mod not in range(3) or
            header['vw'] != 256 or header['wdepth'] != 32 or header['xdepth'] != 128 or
            header['n_outputs'] != 2*(mod+1) or header['n_features'] != 45 or
            set(rows) != set(range(count)) or set(aux) != set(range(18)) | set(range(32,32+count*2))):
        raise ValueError('incompatible RBD1 KBD header, program, or memory geometry')
    def pair(i):
        return (aux[i] & 65535) | ((aux[i+1] & 65535) << 16)
    words = [ABI, mod, pair(16), count, *[pair(i) for i in range(0,16,2)], 0, 0, 0, 0]
    for i in range(count):
        weights = [(rows[i] >> (32*k)) & 0xffffffff for k in range(8)]
        words += [*weights, pair(32+2*i), *([0]*7)]
    return words


def write_features(programs, path):
    # A schema ID in the bytecode binds the trained quantizer to its FPGA circuit.
    lines = ['// Generated by nn/rich_bytecode.py. Included inside kbnn_rich_features.',
             'always @* begin', '  context_i = 0; context_q = 0; skip_i = 0; skip_q = 0; bin_idx = 0;',
             '  case (mod_code)']
    for p in programs:
        lines.append(f"    2'd{p['mod']}: begin")
        for axis, other, tag in [('i','q',0),('q','i',1)]:
            for idx,t in enumerate(p['axis_thresholds']):
                lines.append(f"      skip_{axis}[{idx}] = abs_{axis} >= 8'd{t};")
            bit = 0
            for feat in p['context_features']:
                name = feat['name']
                expr = {'abs_axis':'abs_'+axis,'abs_companion':'abs_'+other,
                        'axis':str(tag), 'same_sign':'same_sign',
                        'valid':'history_valid'}.get(name,name)
                for t in feat['thresholds']:
                    lines.append(f'      context_{axis}[{bit}] = {expr} >= {t};')
                    bit += 1
        a,b,c = p['weight_thresholds']
        lines.append(f"      bin_idx = weight >= {c} ? 2'd3 : weight >= {b} ? 2'd2 : weight >= {a} ? 2'd1 : 0;")
        lines.append('    end')
    lines += ['    default: ;', '  endcase', 'end']
    path.write_text('\n'.join(lines)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=MODELS)
    parser.add_argument('--output', type=Path, default=MODELS)
    parser.add_argument('--rtl', type=Path, default=ROOT/'rtl/xnor')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    programs, entries = [], []
    for m in range(3):
        src = args.source/f'mod{m}_history_compact.json'
        p = json.loads(src.read_bytes())
        if p['mod'] != m:
            raise ValueError('model slot mismatch')
        programs.append(p)
        words = compile_model(p)
        kbd = args.output/f'mod{m}.kbd'
        write_engine_image(kbd, p, words, src.read_bytes())
        if engine_bus_words(kbd) != words:
            raise ValueError('KBD roundtrip failed')
        image = args.output/f'mod{m}.rbd'
        image.write_bytes(struct.pack(f'<{len(words)}I', *words))
        entries.append(dict(mod=m, source=src.name, source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),
                            engine_image=kbd.name, engine_sha256=hashlib.sha256(kbd.read_bytes()).hexdigest(),
                            image=image.name, image_sha256=hashlib.sha256(image.read_bytes()).hexdigest(),
                            words=len(words), schema=schema(p)))
    write_features(programs, args.rtl/'kbnn_rich_features.vh')
    headers = ['// Generated by nn/rich_bytecode.py. Included inside kbnn_rich_demod.',
               'function [31:0] header_word(input [1:0] slot, input [3:0] idx);',
               'begin', '  case ({slot, idx})']
    for p in programs:
        for i,w in enumerate(compile_model(p)[:16]):
            if w:
                headers.append(f"    6'd{16*p['mod']+i}: header_word = 32'h{w:08x};")
    headers += ['    default: header_word = 0;', '  endcase', 'end', 'endfunction']
    (args.rtl/'kbnn_rich_header.vh').write_text('\n'.join(headers)+'\n')
    manifest = dict(abi=ABI, models=entries)
    frozen = [
        '34d73f53aa2573fc9ccbfc32e22825738c8499c599582a55e15ad7cdd4f5b310',
        '90b657ec0d132daeb6340b6d0102a654f12c676c8024978d9d26b254753406f8',
        'edd05d2a23a6d525c4aa9909e3031b40d89f598b50ef10c5cea5fac2936c2fe3',
    ]
    if [entry['source_sha256'] for entry in entries] == frozen:
        manifest['frozen_sha256'] = FROZEN_HASH
    (args.output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__ == '__main__':
    main()
