# Live control of a running link

An application sends payloads to the bridge's existing UDP socket. Independent calls to
`host/link_control.py` reach the addressed radio's AXI registers through the control daemon.
The NR advertises the committed profile over the same RF carrier. No additional RF channel
or application-packet header is required. The bridges and payload sockets stay open.

With the host directory on the Python path, the control API can be used alongside a payload sender.

```python
from link_control import FrameProfile, LinkControl

profile = FrameProfile(modulation=1, e_blocks=24, iterations=8, repetitions=2,
                       band=0x18, pilot_pattern=1, guard_symbols=2, slots=4)
with LinkControl(nr_ip) as nr, LinkControl(ue_ip) as ue:
    ue.set_ue_band(profile.band)  # set exact local UE policy if changing band
    nr.apply_profile(profile)  # local FPGA commit
    ue.wait_peer(profile)      # UE accepted the new NR header
    nr.wait_peer(profile)      # NR received the UE echo
    ue.set_neural(decoder=True)
    nr.set_neural(plane=False)
```

| Operation | Command after starting both bridges |
|---|---|
| Read local/peer profiles and requested/applied enables | `python host/link_control.py --ip "$NR_IP" status` |
| Change the running stream and wait for the peer echo | `python host/link_control.py --ip "$NR_IP" profile --modulation 1 --e-blocks 24 --iterations 8 --repetitions 2 --band 0x18 --pilot-pattern 1 --guard-symbols 2 --slots 4 --wait-peer` |
| Set the exact local UE payload band | `python host/link_control.py --ip "$UE_IP" ue-band 0x18` |
| Change only the UE decoder | `python host/link_control.py --ip "$UE_IP" neural --decoder on` |
| Change both NR neural stages | `python host/link_control.py --ip "$NR_IP" neural --plane off --decoder on` |

A submit changes the stream at a safe frame boundary. Datagrams already queued can cross this
boundary. Changing the slot count or guard duration adds a quiet interval for UE reacquisition.
Application delivery can pause or lose packets during a transition. Exact duplicate submits are
idempotent. An overlapping different request reports busy. A timeout leaves the request's outcome
unknown until the caller checks status. Each control instance owns one socket and should be used by
one thread. Independent instances may update the two enable bits concurrently.

### Slot ownership and role changes

Write local TX/RX masks as a pair. Bit 0 belongs to the NR transmitter and every UE receives it.
Other bits identify individual slots. A UE with TX mask zero can listen without claiming uplink slots.
The control anchor and resident neural programs stay available across a role change.

| Operation | Example |
|---|---|
| Apply both local masks at a safe boundary | `python host/link_control.py --ip "$UE_IP" slots --tx-mask 0x4 --rx-mask 0x3` |
| Park a radio before changing its role | `python host/link_control.py --ip "$NR_IP" role standby` |
| Set a parked radio to UE | `python host/link_control.py --ip "$NR_IP" role ue --band 0x18 --tx-mask 0x6 --rx-mask 1` |
| Set a parked radio to NR | `python host/link_control.py --ip "$UE_IP" role nr --profile-word 0x1a18a861 --tx-mask 1 --rx-mask 0x6` |

For two radios, use `assign_slots(nr, ue, nr_slots, ue_slots)` to release both old transmit
allocations before either radio gains a slot. Use `swap_roles(nr, ue, profile=profile,
new_nr_slots=SlotOwnership(1,6), new_ue_slots=SlotOwnership(6,1))` to park both radios,
start the new follower, then start the new NR. It waits for both peer headers.
These calls assume one scheduler controls the link. A partial failure can leave a radio
parked or a released slot unassigned. Its status reports the applied state.

Standby resets the in-flight modem pipelines immediately. A role swap can lose queued or partially
transmitted data. Confirmed standby acknowledges that RF transmission and the DMA data ports are
quiet before the other radio becomes NR.
