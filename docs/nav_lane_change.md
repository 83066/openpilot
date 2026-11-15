# Navigation signalling and lane-change availability

`NavLaneChange` enables phone-model signalling. It defaults off. The current
adopted big-model output must have active navigation and a left/right blinker
probability above 0.6 (maximum of now and +2 s). Confirmation takes 1 s;
requests are at least 8 s apart. A fallback gap of at most 200 ms preserves
confirmation, but only a newly adopted navigation-active big frame may emit a
request. Longer gaps or a fresh navigation-inactive frame clear confirmation.

The Tesla adapter requires lateral control, valid CAN, no steering/gas/brake
intervention, fresh model intent (200 ms), no existing blinker or lane change,
and a fresh neutral vehicle-bus stalk template (300 ms). The pulse lasts at
most 600 ms. BLE arbitration remains separate. Actual vehicle blinker feedback
starts the existing SP lane-change state machine.

## CH availability gate

`TeslaLanePermissionCheck` checks only `0x247.DAS_laneChangeState`, little-endian
bits 50–55, received from the selected ESP32 CH source:

| Value | Initiation permission |
|---|---|
| 8 AVAILABLE_LEFT_ONLY | Left |
| 9 AVAILABLE_RIGHT_ONLY | Right |
| 10 AVAILABLE_BOTH | Both |
| All other values, missing/invalid or older than 750 ms | Neither |

The receiver caches the state and its source-adjusted timestamp separately
from raw CH frames. Other notifications do not renew this timestamp. BOOT,
BUS_OFF, disconnect, invalid input and a mismatched source revoke permission.
Turning the availability switch off skips only this OEM gate.

This gate applies at maneuver initiation. A later OEM state transition to
in-progress does not withdraw SP's maneuver. `LaneChangeRecheck` now rechecks
only the existing target-side blindspot signal during the maneuver.

No `0x39B` ALC gate, requested-behavior reason, OEM lane-type or OEM obstacle
reason is used. The old `TeslaLaneLineCheck` and `TeslaLaneObstacleCheck`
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
