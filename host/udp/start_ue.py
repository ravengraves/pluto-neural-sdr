"""Provision the local UE and follow the NR's over-the-air coding profile."""
import argparse
import json
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from load_neural_llr import load_many
from pluto_ctl import bootstrap


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--ip', required=True)
    parser.add_argument('--band', type=lambda value: int(value, 0), default=0x18)
    parser.add_argument('--tx-mask', type=lambda value: int(value, 0), default=0xfffffffe)
    parser.add_argument('--rx-mask', type=lambda value: int(value, 0), default=1)
    parser.add_argument('--plane', choices=['on', 'off'], default='off')
    parser.add_argument('--decoder', choices=['on', 'off'], default='off')
    parser.add_argument('--models', type=Path, default=HERE.parents[1]/'nn/models/bidirectional_waterfall')
    parser.add_argument('--listen', default='127.0.0.1:6000')
    parser.add_argument('--forward', default='127.0.0.1:6001')
    parser.add_argument('--freq', type=float, default=906e6)
    parser.add_argument('--tx-gain', type=float, default=0)
    byte_value = lambda value: int(value, 0)
    parser.add_argument('--node-address', type=byte_value)
    parser.add_argument('--tx-group', type=byte_value, default=0)
    parser.add_argument('--join-group', type=byte_value, action='append', default=[])
    parser.add_argument('--rx-format', choices=['raw', 'tagged'], default='raw')
    args = parser.parse_args()
    if args.node_address is not None and not 1 <= args.node_address <= 255:
        parser.error('node address must be 1..255')
    if any(not 0 <= group <= 255 for group in [args.tx_group, *args.join_group]):
        parser.error('group must be 0..255')
    if args.tx_group and not args.node_address:
        parser.error('--tx-group requires --node-address')
    address_args = ['--rx-format', args.rx_format]
    if args.node_address:
        address_args += ['--node-address', str(args.node_address), '--tx-group', str(args.tx_group)]
    for group in args.join_group:
        address_args += ['--join-group', str(group)]
    if (not 0 <= args.tx_mask <= 0xffffffff or not 0 < args.rx_mask <= 0xffffffff
            or args.tx_mask & args.rx_mask or not args.rx_mask & 1):
        parser.error('UE needs disjoint slot masks and must receive slot 0')
    if not 1 <= args.band <= 255:
        parser.error('local UE band must be a nonempty eight-bit mask')
    bridge = HERE/'build/kbnn_udp'
    if not os.access(bridge, os.X_OK):
        parser.error('build the UDP bridge with host/udp/build.sh first')
    client = bootstrap(args.ip, images=[])
    try:
        if client.reg_get('MODE') or not client.reg_get('VERSION') & 64:
            raise RuntimeError('UE must be idle and support automatic frame profiles')
        if args.node_address and (client.reg_get('NODE_ADDRESS') >> 16 != 0x4d43
                                  or not client.reg_get('LINK_CTRL_STATUS') & (1 << 13)):
            raise RuntimeError('--node-address requires multicast firmware')
        # Preload once so either stage can be enabled later on the running radio.
        if args.plane == 'on' or client.reg_get('VERSION') & 0x80:
            slot = client.ensure_image(str(args.models/'joint_plane.kbd'))
            if slot != 3:
                raise ValueError('UE requires a multi-modulation correction plane')
            result = client.swap(slot, verify=True, rows=0)
            if result['mismatches']:
                raise RuntimeError('correction plane verification failed')
            client.reg_set('BNN_CTRL', (result['ctrl'] & ~0xf00) | 0xf00)
        if args.decoder == 'on' or client.reg_get('VERSION') & 0x80:
            load_many(client, [json.loads((args.models/f'mod{m}.json').read_text()) for m in range(3)])
    finally:
        client.close()
    os.execv(str(bridge), [str(bridge), '--role','rover','--frame-profile','auto','--ip',args.ip,
                          '--listen',args.listen,'--forward',args.forward,'--plane',args.plane,
                          '--decoder',args.decoder,'--tx-mask',hex(args.tx_mask),'--rx-mask',hex(args.rx_mask),
                          '--band',hex(args.band),'--freq',str(args.freq),'--tx-gain',str(args.tx_gain),*address_args])


if __name__ == '__main__':
    main()
