# NavLaneChange (T-20261112-03)

Default off: `NavLaneChange` is a persistent BOOL, default `0`, sampled at most
once per second in modeld and the Tesla card adapter. Enable it under Settings >
Steering > Customize Lane Change > Navigation Lane Change.

Only an adopted phone big-model frame with navigationModel AND navigationActive
can request a stalk tap. Intent is max(now, +2 s) blinker probability >60%,
held in the same direction for 1 s, with at least 8 s between requests.
Requires fresh valid car/control context, active lateral control, >=30 km/h,
no steering/gas/brake input, no existing blinker or lane change, and no target
blindspot. ModelDataV2SP.navLaneChange @21 is a one-frame signed request.

The Tesla adapter rechecks vehicle gates and a <=200 ms model request. It clones
only fresh (<=300 ms) idle 4-byte vehicle-bus 0x249 frames, once per received
frame, for at most 0.6 s. Loss of navigation, lateral control, valid CAN or model
freshness, driver intervention, or target blindspot terminates the pulse.
No DesireHelper change: only the real car blinker starts SP's existing lane
change. AutoLaneChangeTimer=1 is still needed for nudgeless completion; SP's
blindspot, road-edge and speed checks remain in force.

Safety lives in opendbc (panda includes opendbc/safety/safety.h): only bus 1,
4-byte 0x249, vehicle-bus configuration and controls_allowed; valid-CRC idle
RX template <=300 ms old; unchanged non-turn fields; counter template+1 modulo
16; recomputed CRC8/openSAFETY with per-counter magic; turn nibble exactly 2/6.
Each template is consumed once. TX spacing >=50 ms and <=30 frames per 10-second
window, matching the reference plugin budget. Full idle nibble is required
(the reference plugin only checks its low three bits).

Host verification: nav logic + adapter pulse pytest (2 passed), existing
lane-turn pytest (23 passed), opendbc/safety/tests/test_tesla.py (402 passed,
123 skipped, 235 subtests passed). The safety suite compiles the actual C hooks.
The host Params library was built from this checkout's params sources and
regenerated Cap'n Proto headers, linking existing host util/swaglog/json11
objects. No target firmware build or device access was performed.

Before on-car use, verify the installed panda firmware contains this gitlink's
safety, physical bus-1 stalk reception, actual CRC/counter acceptance, real
left/right signalling and cancellation, driver override, lost/stale navigation,
blindspot/road-edge rejection and SP auto-lane-change completion. Host tests do
not establish these facts. C3 active SHA is user-reported 9863baf, not read back.

No phone road attributes arrive here: single-lane/roundabout/ramp/tunnel gates
from the reference plugin are absent. No navigation turn-only feature is ported.
