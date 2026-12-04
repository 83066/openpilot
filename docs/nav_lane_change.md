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
while stopped (below 1 km/h); a stop holds the tap without spending or re-arming it. When the car stops with
our lit junction lamp, a stop cancel turns it off and, once the lamp is confirmed off, re-arms one restart tap
(up to 4 per approach, separate from the one failed-tap retry); with no re-arm left the lamp stays on. It does not use
the model, lateral control or driver-input gates; it needs openpilot engaged
(Panda only accepts the clone while controls are allowed) and is skipped when a
blinker is already on.

The Tesla adapter requires lateral control, valid CAN, no steering/gas/brake
intervention, fresh model intent (200 ms), no existing blinker or lane change,
a fresh neutral vehicle-bus stalk template (300 ms), and no fresh (750 ms) explicit CH
block on the requested side. The pulse lasts at
most 600 ms. The CH 0x24A intent (ESP32 over BLE) wins while it is signalling; a fresh (2 s) CH request that is
blocked only blocks navigation signalling in the opposite direction (and ends
such a pulse), never the same direction. Actual vehicle blinker feedback
starts the existing SP lane-change state machine. Both navigation-triggered and
driver-initiated lane changes use the same permissive CH gate: missing/stale data
and states 0/2/3/4 do not block; only fresh explicit CH blocks stop initiation.

## Navigation lane approach (`NavSideLaneChange`)

Fallback for the AMap lane advice, which had no junction lane list ("link lanes only") 78% of the time in the
2026-12-04 logs. Off by default; needs `NavLaneChange` and CH CAN lane presence (`lanesFresh`). Pure policy in
`nav_side_lane.py`; the Tesla stalk arbiter owns the tap as `Owner.NAV_SIDE`.

- Move: for a turn (Valhalla 10–15) or an exit / fork / slight turn (9, 16, 18–21, 23, 24) with a lane on its side,
  at 20 km/h or more and `max(80 m, 3 s)` ≤ distance ≤ `clamp(25 s, 250 m, 800 m)`, request one lane change toward it.
  Each move passes the route-advice gates (`advice_allowed`), so taps keep `SPACING_NS` and the CH `ROUTE_ADVICE` policy.
- Exit: from the outermost lane (no lane on that side), signal an exit / fork / slight-turn maneuver once within
  `max(80 m, 6 s)`, under the `JUNCTION_TURN` CH policy. Ordinary turns from the outermost lane stay with the
  junction-turn tap.
- A driver stalk, steering or opposite blinker during the tap pauses the approach until the next junction
  (`junction_m`, or a distance 50 m longer without it). A nonzero route advice direction always wins.
- Window constants are design choices, not rlog statistics (`shortcut:` in the module).

## CH availability gate

`TeslaLanePermissionCheck` checks `0x247.DAS_laneChangeState`, little-endian
bits 50–55, read by card from 8-byte 0x247 frames the ESP32 relays over BLE (`ch_can_bled`, `TeslaChCan` on):

| Value | Initiation permission |
|---|---|
| 8 AVAILABLE_LEFT_ONLY, 27 CHANGING_LANES_LEFT | Left |
| 9 AVAILABLE_RIGHT_ONLY, 28 CHANGING_LANES_RIGHT | Right |
| 10 AVAILABLE_BOTH | Both |
| 0 feature disabled, 2 speed, 3 no lane markings, 4 stock AP inactive | Both (normal while openpilot steers) |
| Missing/invalid, mismatched source or older than 750 ms | Both (no explicit CH data) |
| All other fresh values | Neither |

The receiver caches the state and its source-adjusted timestamp separately
from raw CH frames. Other notifications do not renew this timestamp. BOOT,
BUS_OFF, disconnect, invalid input and a mismatched source drop the cached state;
only an explicit fresh CH value can block, so they never block by themselves.
Skipped availability reasons stay visible on the HUD as “已跳过”.
Turning the availability switch off skips only this OEM gate.

This gate applies at maneuver initiation. A later OEM state transition to
in-progress or single-side availability does not withdraw SP's maneuver.
`LaneChangeRecheck` rechecks the target-side blindspot, the selected CH obstacle
reasons (`0x247` slow target, `0x399` side/front/TTC), and explicit `0x247`
obstruction/blindspot states (14/29/30/36) during the maneuver.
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

Host checks cover all 64 CH states, bus/length/freshness rejection, cached state
across unrelated CH frames, revocation when `TeslaChCan` is turned off, initiation in both
directions, preserved blindspot recheck, and settings persistence. The CH CAN
end-to-end check (`tests/ch_can_e2e.py`) sends serialized `can` messages through IPC to the
card adapter and the compiled Panda safety library, with no real CAN output. Real vehicle availability and maneuver behavior still
require validation; source changes alone do not establish deployment.

## Onroad diagnostics

The C3 standard SP HUD shows left/right initiation restrictions continuously,
including every simultaneous CH reason with address, field category and numeric value,
0x247 availability (missing/expired shown as skipped) and existing 0x39B rear blindspot blockers.
The panel consumes card's published reasons rather than re-decoding raw CH frames.
With `TeslaChCan` on, the panel also shows raw CH CAN debug lines (0x24A intent, armed/pending,
TX switch, 0x247/0x399 values with fresh/stale/missing, and the count of wrong-length frames)
even without Developer UI.
“报文检查通过” describes only these checks; SP mode, delay, road-edge and other
conditions may still prevent a lane change. The panel does not imply permission
to drive or that these reverse-engineered states have been validated on-road.

### 低速转弯意图

自动打灯仍保留。`carStateSP.laneTurnLeftBlocked/RightBlocked` 只用于延后新的同侧转弯意图：
新鲜 CH 0x247 的 29/30（对应侧受阻）、14/36（盲区禁止），以及 0x399 的
11/12、13/14、22/24（对应侧/前方障碍、碰撞时间限制）。仅用于变道的速度、车道线、
原车 AP 状态、相邻车道目标车过慢和单侧变道可用状态不直接禁止路口转弯。
CH 超过 750 ms 或 carStateSP 本身无效时不阻止 Tesla 转弯意图（fail-open，仅在新鲜 CH 明确阻止时延后）。
导航拥有的低速信号灯还要求当前导航新鲜、路线有效且方向一致，取消或改向不会缓存待发转弯。
变道用的道路边缘（RELC）不阻止路口转弯，盲区持续检查；灯灭、双闪、速度不满足、横向退出或驾驶员转向接管会清除意图。
同侧意图一旦发给模型，后来的 CH/边缘 veto 不突然撤回它，避免轨迹跳变；这不构成不压线保证。
新增 cereal 字段后，安装时须重新生成/构建相关消息绑定，不能只替换 Python 文件。
