"""Live link control for a running Pluto bridge. The payload socket remains open."""
import argparse
from dataclasses import asdict, dataclass
import json
import struct
import time

from pluto_ctl import CtlClient


def contiguous(band):
    shifted = band // (band & -band)
    return not (shifted & (shifted + 1))


@dataclass(frozen=True)
class FrameProfile:
    """Complete NR profile. Modulation is 0/1/2, repetition is a count, band is an eight-group mask."""
    modulation: int
    e_blocks: int
    iterations: int
    repetitions: int
    band: int
    pilot_pattern: int
    guard_symbols: int
    slots: int

    def __post_init__(self):
        fields = asdict(self)
        if any(type(v) is not int for v in fields.values()):
            raise ValueError('profile fields must be integers')
        if not (0 <= self.modulation <= 2 and 5 <= self.e_blocks <= 50 and 1 <= self.iterations <= 31
                and self.repetitions in (1, 2, 4) and self.pilot_pattern in (0, 1)
                and 1 <= self.guard_symbols <= 7 and 2 <= self.slots <= 32):
            raise ValueError('unsupported coding, pilot or slot profile')
        if not 1 <= self.band <= 255:
            raise ValueError('band must be an eight-bit nonempty group mask')
        if not contiguous(self.band):
            raise ValueError('band must comprise contiguous groups')
        if self.repetitions > 1 and (self.modulation + 1) * self.band.bit_count() > 4:
            raise ValueError('repeated frame exceeds receiver combining RAM')

    def pack(self):
        return (self.modulation | self.e_blocks << 2 | self.iterations << 8 |
                (self.repetitions.bit_length()-1) << 13 | self.pilot_pattern << 15 |
                self.band << 16 | self.guard_symbols << 24 | (self.slots-1) << 27)

    @classmethod
    def unpack(cls, value):
        return cls(value & 3, (value >> 2) & 63, (value >> 8) & 31, 1 << ((value >> 13) & 3),
                   (value >> 16) & 255, (value >> 15) & 1, (value >> 24) & 7, 1 + (value >> 27))


def wait_until(read, timeout, description):
    deadline = time.monotonic()+timeout
    while True:
        result = read()
        if result is not None:
            return result
        if time.monotonic() >= deadline:
            raise TimeoutError(f'timed out waiting for {description}')
        time.sleep(.005)


@dataclass(frozen=True)
class SlotOwnership:
    """Local bitmasks. A set bit selects a numbered slot."""
    tx: int
    rx: int

    def validate(self, role):
        if any(type(x) is not int or not 0 <= x <= 0xffffffff for x in (self.tx,self.rx)):
            raise ValueError('slot masks must be unsigned 32-bit integers')
        if not self.rx or self.tx & self.rx:
            raise ValueError('RX must be nonempty and disjoint from TX')
        if role == 'nr' and not self.tx & 1:
            raise ValueError('NR must own reference slot zero')
        if role == 'ue' and not self.rx & 1:
            raise ValueError('UE must receive reference slot zero')
        if role not in ('nr', 'ue'):
            raise ValueError('select nr or ue')


class LinkControl:
    """Synchronous control of one radio. Keep application UDP sockets open across calls."""

    rich_demod = False

    def __init__(self, ip):
        self.client = CtlClient(ip)
        try:
            version = self.client.reg_get('VERSION')
            self.rich_demod = version >> 16 == 9
            if self.rich_demod and self.client.reg_get(61) != 0x52424431:
                raise RuntimeError('unexpected rich demapper ABI')
            if version >> 16 not in (7, 8, 9) or not version & 0x80:
                raise RuntimeError(f'firmware {version:#010x} lacks live profile control')
        except BaseException:
            self.client.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.client.close()

    def status(self):
        status, active, peer_status, peer, ctrl, band, schedule, tx, rx, address = self.client.reg_get_many(
            ['LINK_CTRL_STATUS','ACTIVE_PROFILE','BOOT_STATUS','BOOT_PROFILE','BNN_CTRL','BAND_CFG','SLOT_CONTROL','ACTIVE_TX_MASK','ACTIVE_RX_MASK','NODE_ADDRESS'])
        addressed = address >> 16 == 0x4d43 and bool(status & (1 << 13))
        role = ('fixed', 'nr', 'ue', 'standby')[(status >> 5) & 3]
        result = dict(role=role, multicast_capable=addressed, session_counters=bool(status & (1 << 14)),
                    node_address=address & 255 if addressed else None,
                    last_frame_source=((address >> 8) & 255 or None) if addressed else None,
                    ue_required_band=(band & 255 or 255) if role == 'ue' else None,
                    scheduler_control=bool(schedule & 16), standby_ack=bool(schedule & 32), slots_pending=bool(schedule & 1),
                    active_tx_mask=tx, active_rx_mask=rx, active_profile=active, peer_profile=peer if peer_status & 1 else None,
                    profile_pending=bool(status & 1), submit_result=(status >> 1) & 7,
                    neural_pending=bool(status & 1024), requested_plane=bool(ctrl & 1),
                    requested_decoder=bool(ctrl & 4), applied_plane=bool(status & 256),
                    applied_decoder=bool(status & 512), matching_plane=bool(status & 2048),
                    matching_decoder=bool(status & 4096))
        if self.rich_demod:
            result.update(requested_history=bool(ctrl & 1),applied_history=bool(status & 256),
                          history_active=bool(status & 2048))
        return result

    def apply_profile(self, profile, timeout=5.0):
        """Submit one complete NR stream profile and wait for local commit."""
        return self._submit_profile(profile, timeout, require_active=True)

    def _submit_profile(self, profile, timeout, require_active):
        word = profile.pack()
        c = self.client
        _, status_reply, request_reply = c.batch([c.op_write('NR_PROFILE_REQUEST', word),
            c.op_read('LINK_CTRL_STATUS'), c.op_read('NR_PROFILE_REQUEST')])
        status = struct.unpack('<I', status_reply[2])[0]
        code = (status >> 1) & 7
        if code:
            reason = {1:'invalid profile', 2:'another profile is pending', 3:'wrong role or mode',
                      4:'partial register write'}.get(code, f'unknown status {code}')
            raise RuntimeError(f'profile rejected: {reason}')
        if not status & 16 or struct.unpack('<I', request_reply[2])[0] != word:
            raise RuntimeError('radio did not acknowledge submitted profile')

        def committed():
            request, status, active = c.reg_get_many(['NR_PROFILE_REQUEST', 'LINK_CTRL_STATUS', 'ACTIVE_PROFILE'])
            if request != word:
                raise RuntimeError('another controller superseded profile')
            if not status & 1 and (not require_active or active == word):
                return profile
        return wait_until(committed, timeout, 'NR profile commit')

    def wait_peer(self, profile, timeout=5.0):
        """Wait for a currently valid peer header carrying the specified profile."""
        def matched():
            status, peer, after = self.client.reg_get_many(['BOOT_STATUS', 'BOOT_PROFILE', 'BOOT_STATUS'])
            if status == after and status & 1 and peer == profile.pack():
                return profile
        return wait_until(matched, timeout, 'matching on-air peer profile')

    def ownership(self):
        tx, rx = self.client.reg_get_many(['ACTIVE_TX_MASK', 'ACTIVE_RX_MASK'])
        return SlotOwnership(tx, rx)

    def set_slots(self, ownership, *, timeout=5.0, target_role=None):
        """Stage both local masks and wait for the scheduler's commit."""
        state = self.status()
        if not state['scheduler_control']:
            raise RuntimeError('firmware lacks live scheduler control')
        role = state['role']
        if role == 'standby':
            if target_role is None:
                raise ValueError('provide target role while in standby')
            role = target_role
        ownership.validate(role)
        c = self.client
        response = c.batch([c.op_write('TDD_TXMASK',ownership.tx),
                            c.op_write('TDD_RXMASK',ownership.rx),
                            c.op_write('SLOT_CONTROL',1), c.op_read('SLOT_CONTROL')])
        status = struct.unpack('<I', response[-1][2])[0]
        if (status >> 1) & 7:
            raise RuntimeError(f'ownership submit rejected: status {status:#x}')

        def committed():
            status, tx, rx = c.reg_get_many(['SLOT_CONTROL', 'ACTIVE_TX_MASK', 'ACTIVE_RX_MASK'])
            if not status & 1:
                if (tx,rx) != (ownership.tx,ownership.rx):
                    raise RuntimeError('committed scheduler masks differ from submission')
                return ownership
        return wait_until(committed, timeout, 'slot ownership commit')

    def standby(self, timeout=5.0):
        """Park a running radio and wait for sample-domain TX-off acknowledgement."""
        c = self.client
        mode, cfg, flags = c.reg_get_many(['MODE','TDD_CFG','SLOT_CONTROL'])
        if mode != 1 or not cfg & (1 << 19) or not flags & 16:
            raise RuntimeError('role switching requires a running automatic bridge with scheduler control')
        c.reg_set('TDD_CFG', (cfg & ~3) | 3)
        wait_until(lambda: True if c.reg_get('SLOT_CONTROL') & 32 else None, timeout, 'radio standby')

    def set_role(self, role, ownership, *, profile=None, band=None, timeout=5.0):
        """Reconfigure one radio, keeping the bridge, MODE, and resident neural models active."""
        ownership.validate(role)
        if role == 'nr' and not isinstance(profile, FrameProfile):
            raise ValueError('promotion to NR requires a complete profile')
        if role == 'ue' and (type(band) is not int or not 1 <= band <= 255 or not contiguous(band)):
            raise ValueError('transition to UE requires an exact contiguous local band')
        self.standby(timeout)
        c = self.client
        if role == 'nr':
            self._submit_profile(profile, timeout, require_active=False)
        else:
            cfg = c.reg_get('BAND_CFG')
            c.reg_set('BAND_CFG', (cfg & ~255) | band)
        self.set_slots(ownership, target_role=role, timeout=timeout)
        cfg = c.reg_get('TDD_CFG')
        c.reg_set('TDD_CFG', (cfg & ~3) | (1 if role == 'nr' else 2))
        def running():
            flags, control = c.reg_get_many(['SLOT_CONTROL','LINK_CTRL_STATUS'])
            if not flags & 32 and (control >> 5) & 3 == (1 if role == 'nr' else 2):
                if role == 'ue' or c.reg_get('ACTIVE_PROFILE') == profile.pack():
                    return role
        return wait_until(running, timeout, 'scheduler role activation')

    def set_ue_band(self, band):
        """Set the locally required UE payload band. NR and UE must match to resume."""
        if type(band) is not int or not 1 <= band <= 255:
            raise ValueError('UE band must be a nonempty eight-bit mask')
        if not contiguous(band):
            raise ValueError('UE band must be contiguous')
        self.client.set_ue_band(band)
        if self.client.reg_get('BAND_CFG') & 255 != band:
            raise RuntimeError('UE band setting was superseded')

    def set_neural(self, *, plane=None, decoder=None, history=None, timeout=5.0):
        """Change either local receiver stage independently and wait for FPGA application."""
        if history is not None:
            if not self.rich_demod or plane is not None:
                raise ValueError('history requires a major9 receiver and a single correction control')
            plane = history
        if plane is None and decoder is None:
            raise ValueError('specify plane or decoder')
        for value in (plane, decoder):
            if value is not None and type(value) is not bool:
                raise ValueError('neural enables must be boolean')
        mask = int(plane is not None) | (int(decoder is not None) << 2)
        desired = int(bool(plane)) | (int(bool(decoder)) << 2)
        if decoder:
            mode, active, ready = self.client.reg_get_many(['MODE', 'ACTIVE_PROFILE', 'BNN_STATUS'])
            banks = (ready >> 12) & 15
            if not banks & 8 or not banks & 7 or (mode and active and not banks & (1 << (active & 3))):
                raise RuntimeError('load the matching resident decoder before enabling it')
        self.client.update_neural_enables(mask, desired)

        def applied():
            s = self.status()
            for name, expected in [('plane', plane), ('decoder', decoder)]:
                if expected is None:
                    continue
                if s['requested_'+name] != expected:
                    raise RuntimeError(f'another controller superseded {name} enable')
                if s['applied_'+name] != expected:
                    return None
            return s
        return wait_until(applied, timeout, 'neural enable application')


def assign_slots(nr, ue, nr_slots, ue_slots):
    """Move local slots on a two-radio link. Complete both releases before any grants."""
    nr_slots.validate('nr')
    ue_slots.validate('ue')
    if nr_slots.tx & ue_slots.tx:
        raise ValueError('both radios cannot transmit in the same slot')
    if nr.status()['role'] != 'nr' or ue.status()['role'] != 'ue':
        raise RuntimeError('endpoint roles differ from the requested assignment')
    endpoints = [(nr, nr_slots), (ue, ue_slots)]
    for radio, desired in endpoints:
        previous = radio.ownership()
        radio.set_slots(SlotOwnership(previous.tx & desired.tx, desired.rx))
    for radio, desired in endpoints:
        radio.set_slots(desired)


def swap_roles(nr, ue, *, profile, new_nr_slots, new_ue_slots):
    """Swap a two-radio link, demoting the old NR before promoting the new NR."""
    new_nr_slots.validate('nr')
    new_ue_slots.validate('ue')
    if not isinstance(profile, FrameProfile) or new_nr_slots.tx & new_ue_slots.tx:
        raise ValueError('role swap needs a valid profile and non-overlapping transmit masks')
    if nr.status()['role'] != 'nr' or ue.status()['role'] != 'ue':
        raise RuntimeError('endpoint roles differ from the requested swap')
    nr.standby()
    ue.standby()
    nr.set_role('ue',new_ue_slots,band=profile.band)
    ue.set_role('nr',new_nr_slots,profile=profile)
    nr.wait_peer(profile)
    ue.wait_peer(profile)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ip', required=True)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('status')
    profile = commands.add_parser('profile')
    for name in FrameProfile.__dataclass_fields__:
        profile.add_argument('--'+name.replace('_','-'), type=lambda s: int(s, 0), required=True)
    profile.add_argument('--wait-peer', action='store_true')
    slots = commands.add_parser('slots')
    role = commands.add_parser('role')
    role.add_argument('name', choices=['nr','ue','standby'])
    role.add_argument('--band', type=lambda s: int(s,0))
    role.add_argument('--profile-word',type=lambda s: int(s,0), help='packed NR profile in word 35 format')
    for cmd in (slots, role):
        cmd.add_argument('--tx-mask', required=cmd is slots, type=lambda s: int(s,0))
        cmd.add_argument('--rx-mask', required=cmd is slots, type=lambda s: int(s,0))
    ue_band = commands.add_parser('ue-band')
    ue_band.add_argument('mask', type=lambda s: int(s, 0))
    neural = commands.add_parser('neural')
    for name in ('plane','history','decoder'):
        neural.add_argument('--'+name, choices=('on', 'off'))
    args = parser.parse_args()
    with LinkControl(args.ip) as link:
        if args.command == 'profile':
            p = FrameProfile(**{k:getattr(args, k) for k in FrameProfile.__dataclass_fields__})
            link.apply_profile(p)
            if args.wait_peer:
                link.wait_peer(p)
        if args.command == 'slots':
            link.set_slots(SlotOwnership(args.tx_mask,args.rx_mask))
        if args.command == 'role':
            if args.name == 'standby':
                link.standby()
            else:
                link.set_role(args.name, SlotOwnership(args.tx_mask,args.rx_mask), band=args.band,
                              profile=FrameProfile.unpack(args.profile_word) if args.profile_word is not None else None)
        if args.command == 'ue-band':
            link.set_ue_band(args.mask)
        if args.command == 'neural':
            link.set_neural(**{k:getattr(args,k)=='on' for k in ('plane','history','decoder') if getattr(args,k) is not None})
        print(json.dumps(link.status(), indent=2))


if __name__ == '__main__':
    main()
