# NavLaneChange (T-20261112-03)

Default off: `NavLaneChange` is a persistent BOOL, default `0`, sampled at most
once per second in modeld and the Tesla card adapter. Enable it under Settings >
Steering > Customize Lane Change > Navigation Lane Change.

Only an adopted phone big-model frame with navigationModel AND navigationActive
can request a stalk tap. Intent is max(now, +2 s) blinker probability >60%,
held in the same direction for 1 s, with at least 8 s between requests.
Requires fresh valid car/control context, active lateral control,
no steering/gas/brake input, no existing blinker or lane change, with no speed or target-blindspot gate for signalling. ModelDataV2SP.navLaneChange @21 is a one-frame signed request.

The Tesla adapter rechecks vehicle gates and a <=200 ms model request. It clones
only fresh (<=300 ms) idle 4-byte vehicle-bus 0x249 frames, once per received
frame, for at most 0.6 s. Loss of navigation, lateral control, valid CAN or model
freshness or driver intervention terminates the pulse.
Only the real car blinker starts SP's lane-change state machine.
AutoLaneChangeTimer=1 is still needed for nudgeless completion; SP's blindspot
and road-edge checks remain in force. Tesla uses the explicit OEM permission
gates described below instead of the generic lane-change speed floor.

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

## Signal and maneuver gates

The phone-model signal request reads the current decoded big-model meta head,
not the big/small blended meta. Raw offsets 833/834 are present-time left/right
blinker logits; the production parser applies sigmoid. Active navigation and
fresh adopted big output remain required. Signalling does not require a free
target lane or a minimum speed; these are not permission to move laterally.

Tesla maneuver initiation uses fresh OEM status plus SP blindspot/edge gates,
without the generic 20 mph floor. Other brands keep their existing speed floor.
OEM ALC disabled (0) and no-lanes (1) do not veto SP; ongoing left/right states
(9/10) preserve the corresponding permission. State 1 is not proof that a lane
is safe; SP blindspot/edge gates still apply. Other blocked/unavailable states,
including solid-line state 21, and stale or invalid data remain denied. Low-speed LaneTurnDesire behavior is unchanged.

Host regression covers raw big-model logits -> parsed probabilities -> signal
request, low-speed signalling with an occupied blindspot, and low-speed maneuver
permission/obstacle rejection. This does not verify actual phone inference or
vehicle stalk acceptance; device access is currently unavailable.
