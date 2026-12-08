"""Host-side frame profile encoding, serialized submit and definitive feedback."""
from pathlib import Path
import struct
import sys
from dataclasses import replace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from link_control import FrameProfile, LinkControl, SlotOwnership, assign_slots, swap_roles


PROFILE = FrameProfile(1, 24, 8, 2, 0x18, 1, 2, 4)


class Registers:
    def __init__(self):
        self.regs = dict(LINK_CTRL_STATUS=48, ACTIVE_PROFILE=0, BOOT_STATUS=0,
                         NR_PROFILE_REQUEST=0, BOOT_PROFILE=0, BNN_CTRL=0xf00, BAND_CFG=0x418, SLOT_CONTROL=16, ACTIVE_TX_MASK=1, ACTIVE_RX_MASK=6, NODE_ADDRESS=0)
        self.error = 0
        self.complete = True

    def reg_get(self, name):
        return self.regs[name]

    def reg_get_many(self, names):
        return [self.reg_get(name) for name in names]

    def op_read(self, name):
        return name, None

    def op_write(self, name, value):
        return name, value

    def batch(self, operations):
        responses = []
        for name, value in operations:
            if value is not None:
                assert name == 'NR_PROFILE_REQUEST'
                self.regs['LINK_CTRL_STATUS'] = 48 | self.error << 1 | int(not self.complete)
                if not self.error:
                    self.regs[name] = value
                    if self.complete:
                        self.regs['ACTIVE_PROFILE'] = value
            responses.append((0,0,struct.pack('<I', self.regs[name])))
        return responses


def control():
    link = object.__new__(LinkControl)
    link.client = Registers()
    return link


def test_profile_layout_and_limits():
    assert PROFILE.pack() == 0x1a18a861
    assert FrameProfile.unpack(PROFILE.pack()) == PROFILE
    for fields in [dict(modulation=2, band=0x18), dict(repetitions=3), dict(slots=1),
                   dict(band=5), dict(guard_symbols=0), dict(e_blocks=4), dict(modulation=True)]:
        with pytest.raises(ValueError):
            replace(PROFILE, **fields)


def test_local_commit_and_peer_acceptance_are_distinct():
    link = control()
    assert link.apply_profile(PROFILE) == PROFILE
    assert link.apply_profile(PROFILE) == PROFILE
    with pytest.raises(TimeoutError):
        link.wait_peer(PROFILE, timeout=0)
    link.client.regs.update(BOOT_STATUS=1, BOOT_PROFILE=PROFILE.pack())
    assert link.wait_peer(PROFILE) == PROFILE
    link.client.error = 2
    with pytest.raises(RuntimeError, match='pending'):
        link.apply_profile(replace(PROFILE,iterations=9))
    assert link.status()['active_profile'] == PROFILE.pack()


def test_accepted_but_uncommitted_times_out():
    link = control()
    link.client.complete = False
    with pytest.raises(TimeoutError):
        link.apply_profile(PROFILE, timeout=0)


def test_multicast_address_status():
    link = control()
    assert not link.status()['multicast_capable']
    assert link.status()['last_frame_source'] is None
    link.client.regs['NODE_ADDRESS'] = 0x4d43c92b
    assert not link.status()['multicast_capable']
    link.client.regs['LINK_CTRL_STATUS'] |= 1 << 13
    assert not link.status()['session_counters']
    link.client.regs['LINK_CTRL_STATUS'] |= 1 << 14
    state = link.status()
    assert state['session_counters']
    assert state['multicast_capable'] and state['node_address'] == 43 and state['last_frame_source'] == 201


def test_slot_mask_validation():
    SlotOwnership(0, 1).validate('ue')
    SlotOwnership(1, 6).validate('nr')
    for role, masks in [('nr',(2,1)), ('ue',(1,2)), ('ue',(2,3)), ('ue',(0,0))]:
        with pytest.raises(ValueError):
            SlotOwnership(*masks).validate(role)


def test_transfer_releases_before_grants():
    owners = {}
    class Endpoint:
        def __init__(self, role, slots):
            self.role = role
            owners[self] = slots
        def status(self):
            return dict(role=self.role)
        def ownership(self):
            return owners[self]
        def set_slots(self, slots):
            owners[self] = slots
            assert not owners[nr].tx & owners[ue].tx
    nr = Endpoint('nr', SlotOwnership(3,12))
    ue = Endpoint('ue', SlotOwnership(12,3))
    assign_slots(nr, ue, SlotOwnership(5,10), SlotOwnership(10,5))
    assert nr.ownership().tx == 5 and ue.ownership().tx == 10
    with pytest.raises(ValueError):
        assign_slots(nr,ue,SlotOwnership(5,10),SlotOwnership(4,1))


def test_role_swap_parks_both_then_starts_follower_first():
    events = []
    class Endpoint:
        def __init__(self, role):
            self.original = self.role = role
        def status(self):
            return dict(role=self.role)
        def standby(self):
            self.role = 'standby'
            events.append((self.original,self.role))
        def set_role(self, role, slots, **params):
            assert self.role == 'standby'
            self.role = role
            events.append((self.original,role))
        def wait_peer(self, profile):
            assert nr.role == 'ue' and ue.role == 'nr'
    nr, ue = Endpoint('nr'), Endpoint('ue')
    swap_roles(nr,ue,profile=PROFILE,new_nr_slots=SlotOwnership(1,6),new_ue_slots=SlotOwnership(6,1))
    assert events == [('nr','standby'),('ue','standby'),('nr','ue'),('ue','nr')]
