# Navigation signalling and lane-change availability

`NavLaneChange` enables phone-model signalling. It defaults off. The current
adopted big-model output must have active navigation and a left/right intent
above 0.6: the driver-blinker probability (now or +2 s), or the summed
turn/lane-change/keep desire classes of that side in `desire_state` or in the
first two `desire_pred` rows. Confirmation takes 1 s;
requests are at least 8 s apart. A fallback gap of at most 200 ms preserves
confirmation, but only a newly adopted navigation-active big frame may emit a
request. Longer gaps or a fresh navigation-inactive frame clear confirmation.
Like xpilot's `nav_lane_change`, a model request also needs at least 30 km/h and
no blindspot on the requested side; the confirmed intent is kept (no tap is
spent) until the blindspot clears.

Navigation turn signal (xpilot `TurnSignal`): with `NavLaneChange` on, when the
phone's `navStateSP` (fresh within 500 ms, location and route valid, not
rerouting) has a turn (Valhalla 10–15) within 80 m and the car is below
20 mph − 3 km/h, the adapter taps the stalk once per approach. It never taps
while stopped (below 1 km/h); a stop holds the tap without spending or re-arming it. It does not use
the model, lateral control or driver-input gates; it needs openpilot engaged
(Panda only accepts the clone while controls are allowed) and is skipped when a
blinker is already on.

The Tesla adapter requires lateral control, valid CAN, no steering/gas/brake
intervention, fresh model intent (200 ms), no existing blinker or lane change,
a fresh neutral vehicle-bus stalk template (300 ms), and a fresh (750 ms) CH
`0x247.DAS_laneChangeState` that explicitly allows the requested side (8/9/10). The pulse lasts at
most 600 ms. BLE wins while it is signalling; a fresh (2 s) BLE request that is
blocked only blocks navigation signalling in the opposite direction (and ends
such a pulse), never the same direction. Actual vehicle blinker feedback
starts the existing SP lane-change state machine. While a navigation tap (model
or turn signal) owns the blinker — from the tap until the blinker has been off
for 1 s; a BLE signal ends ownership — the lane change also needs that explicit
fresh CH availability: missing/expired data or states 0/4 block it (“导航变道：0x247
未确认该侧可用”), regardless of the `TeslaLanePermissionCheck` switch.

## CH availability gate

`TeslaLanePermissionCheck` checks `0x247.DAS_laneChangeState`, little-endian
bits 50–55, received from the selected ESP32 CH source:

| Value | Initiation permission |
|---|---|
| 8 AVAILABLE_LEFT_ONLY | Left |
| 9 AVAILABLE_RIGHT_ONLY | Right |
| 10 AVAILABLE_BOTH | Both |
| 0 feature disabled, 4 stock AP inactive | Both (normal while openpilot steers) |
| Missing/invalid, mismatched source or older than 750 ms | Both (no explicit CH data) |
| All other fresh values | Neither |

The receiver caches the state and its source-adjusted timestamp separately
from raw CH frames. Other notifications do not renew this timestamp. BOOT,
BUS_OFF, disconnect, invalid input and a mismatched source drop the cached state;
only an explicit fresh CH value can block, so they never block by themselves.
Skipped availability reasons stay visible on the HUD as “已跳过”.
Turning the availability switch off skips only this OEM gate.

This gate applies at maneuver initiation. A later OEM state transition to
in-progress does not withdraw SP's maneuver. `LaneChangeRecheck` now rechecks
the target-side blindspot and the selected CH obstacle reasons during the maneuver.
An obstacle withdraws the desire; it does not command a reverse maneuver.

The following additional obstacles block initiation independently of the availability switch:

| Field | Left | Right |
|---|---|---|
| `0x247.DAS_rqstedBehaviorStatus` (bits 40–44) | 20 slow target | 21 slow target |
| `0x399.DAS_autoLaneChangeState` (bits 46–50) | 11 side obstacle | 12 side obstacle |
| same | 13 forward obstacle | 14 forward obstacle |
| same | 22 vehicle TTC | 24 vehicle TTC |

These fields are not `0x247.DAS_laneChangeState`. Both frames have independent
750 ms freshness, selected-source validation and BOOT/BUS_OFF/disconnect reset.
Stale/missing obstacle data does not assert an obstacle; the 0x247 availability
gate denies initiation only for a fresh explicit unavailable value other than 0/4.
Other request/ALC reason values, including 23/25, are not new obstacle gates.
No `0x39B` ALC gate or separate OEM lane-type gate is used. The old `TeslaLaneLineCheck` and `TeslaLaneObstacleCheck`
switches and parameter definitions are removed. Their old stored values are
not read or deleted by this source change.

SP's existing lateral-control, real-blinker, automatic-mode/delay, braking,
blindspot, road-edge and driver-intervention rules remain. Tesla retains its
existing zero lane-change speed floor; low-speed LaneTurnDesire classification
is unchanged. Neither left-blocked nor right-blocked is interpreted as proof
that the opposite side is available.

## Validation scope

Host checks cover all 64 CH states, source/freshness rejection, cached state
across unrelated CH frames, BOOT/disconnect revocation, initiation in both
directions, preserved blindspot recheck, and settings persistence. The existing
BLE end-to-end check uses isolated IPC and the compiled Panda safety library,
with no real CAN output. Real vehicle availability and maneuver behavior still
require validation; source changes alone do not establish deployment.

## Onroad diagnostics

The C3 standard SP HUD shows left/right initiation restrictions continuously,
including every simultaneous CH reason with address, field category and numeric value,
0x247 availability (missing/expired shown as skipped) and existing 0x39B rear blindspot blockers.
The panel consumes card's published reasons rather than re-decoding raw BLE frames.
“报文检查通过” describes only these checks; SP mode, delay, road-edge and other
conditions may still prevent a lane change. The panel does not imply permission
to drive or that these reverse-engineered states have been validated on-road.
