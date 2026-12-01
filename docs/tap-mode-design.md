# Tap mode, plug-power feedback and re-zero on demand (design, not built)

Status: implemented in v1.3 (2026-12-01); the HA side follows the separate
plan. Deviations from the design below are listed in section 9. The
Home Assistant (HA) side is planned in a separate, local document; this file
covers the firmware and the shared contract, using generic names
(`<dev>` = the ESPHome device slug, bed 1 / bed 2).

Prerequisite: the working tree has uncommitted changes (the diagnostic
`hold_key` action). Commit them, or set them aside, before this work starts.

## 1. What changed in our understanding

| Finding (hardware, 2026-12-01) | Consequence |
|---|---|
| A CU170 has a persistent **press-and-release ("tap") mode**: hold `0x01800000` 6 s (beep) to enter, `0x08010000` 6 s to go back to hold mode. Survives a 15 s power cut. | Flat and presets no longer need a 40-45 s hold from the ESP32. |
| In tap mode a ~1 s press of Flat or a memory key (1-4, 3 = Snore) runs the preset **to completion** on the base. | The ESP32 sends a short press; the run length is decided by the base. |
| Motor keys (head/feet/pillow/lumbar up/down) **stay hold-to-run** in tap mode. | `move`, covers, `stop_motor` keep today's semantics and accounting. |
| The CU170 stop key `0x00040000` interrupts a running tap preset. | `stop` keeps working; it is now the only way to end a preset early. |
| Status notifications carry no motor or position data. | Completion must come from outside (HA, from the bed plug's power). |
| The base stores memory positions exactly (slots 1, 2, 4; 3 = Snore). | Exact favourites without dead reckoning. |
| Plug power (Tapo P115, HA-side): idle ~1 W, motor up 27-36 W, down 14-21 W, limit-switch chatter 7-10 W. The plug refreshes its value ~every 5 s when polled; HA's integration polls every 30 s by default. | Plug power is a usable "is a motor running" signal with ~5 s resolution, not a timing source. |
| Bed 1's head limit switch chatters at the bottom while Flat is held. | A tap Flat should shorten or remove this; verify. |

Safety change to accept knowingly: in hold mode nothing moves once frames stop
(link loss, ESP32 reboot). In tap mode a started Flat or preset finishes on its
own even if the ESP32 or HA dies. It is bounded (a preset ends at its target,
at most ~36 s), and the stop key and the handset still interrupt it.

## 2. Division of work

- **ESP32 (this repo):** frames, holds, taps, stop, the base-mode flag, a
  mirror of the positions, and actual run times of the motor keys it sends.
- **HA:** decides when a preset has finished (plug power back to idle), detects
  use of the handset/app (motor power while nothing commanded the bed), owns
  the tracked position (`position_known`, per-motor percent), calibration and
  the "incline X%" logic, and pushes the result back to the ESP32.

Rationale: only HA sees the plug, so only HA can know when a tap preset ended
or that someone used the handset. Keeping the authoritative position in HA
(where the scripts, sliders and voice already read it) and mirroring it into
the ESP32 avoids two competing models. The estimate covers stay as a mirror
plus the dead reckoning of moves the ESP32 itself times.

## 3. Firmware changes (v1.3)

### F1. Base mode flag

- New per-bed option `base_mode: hold | tap` (default `hold`) giving the
  initial value; the live value is persisted in NVS (own preference key) and
  restored at boot. Exposed as a binary sensor `Bed N tap mode`.
- Constants: `KEY_MODE_TAP = 0x01800000` (massage head-down + foot-down
  together), `KEY_MODE_HOLD = 0x08010000` (Flat + Store), `MODE_SWITCH_MS =
  6000` (try 6500 if the beep is unreliable).
- Action `set_base_mode(bed, mode)`: runs a program holding the mode key for
  `MODE_SWITCH_MS`, then the release burst; sets the flag **only if the hold
  ran to the end** (not pre-empted, link still up). Marks every estimate
  unreliable (as `hold_key` does). Logs at INFO.
- Action `assume_base_mode(bed, mode)`: sets the flag without sending anything
  (to align the flag with a base already switched, or after a factory reset).
- Guard: massage taps are single frames and never combined, so they cannot
  hit the mode combo by accident. Keep it that way (note in README).

### F2. Programs in tap mode

| Program | Hold mode (unchanged) | Tap mode |
|---|---|---|
| `flat(duration_s)`, `flat_for`, Flat button | hold Flat `duration_s` | hold Flat `tap_press` (default 1000 ms), then release; `duration_s` ignored |
| `recall_memory(slot[, hold_s])`, memory/snore buttons | hold memory key `memory_hold`/`hold_s` | hold memory key `tap_press`, then release; `hold_s` ignored |
| `store_memory` | Store 5 s + slot 2 s | unchanged until tested in tap mode (open question Q4) |
| `move`, covers, `stop_motor` | hold-to-run | unchanged (motors stay hold-to-run) |
| `stop` | stop key + release | unchanged (verified to interrupt tap presets) |
| light, massage | tap | unchanged |
| `hold_key` | diagnostic | unchanged (diagnostic, not capped by mode) |

New option `tap_press` (default `1000ms`, range 200-2000 ms). In tap mode the
Flat/recall hold is capped at `tap_press` even if a caller asks for longer, so
a long hold can never reach a base long-press function.

`Bed N active` keeps its meaning ("frames on the wire") and so turns off
~1.5 s after a tap even though the base keeps moving. HA must not use it as
"the bed has stopped" in tap mode (it uses plug power instead).

### F3. Estimates in tap mode

- Tap Flat: at the first Flat frame, close every motor run, mark every motor
  **unreliable** and set `flat_pending`. Covers show direction "closing" while
  pending (purely cosmetic). `flat_reset_min` is **not** applied in tap mode
  (a duration says nothing about completion).
- Tap recall: as today, every motor unreliable (the box moves to a stored
  position the ESP32 does not know).
- `stop` while `flat_pending`: clear the flag, stay unreliable.
- `flat_pending` is cleared only by HA (F4) or by `stop`/link loss/any move.
  No time-based fallback in firmware: a guess would be worse than "unknown".
- Hold mode keeps today's behaviour, including `flat_reset_min`.

### F4. Estimate actions for HA

| Action | Fields | Effect |
|---|---|---|
| `set_estimates` | bed, head, feet, lumbar, pillow (0-100, or -1 = leave), valid (bool) | Overwrite the positions/validity; clears `flat_pending`; ignored for a motor that is currently running (logged) |
| `confirm_flat` | bed | All motors 0 and reliable; clears `flat_pending` (shorthand used after a completed tap Flat) |
| `invalidate_estimates` | bed | All motors unreliable (after detected handset use) |

Covers persist the result as today (save on idle).

### F5. Retime a running move

Action `move_retime(bed, motor, total_ms)`: if that motor is held, set its
deadline to `first_frame + total_ms` (shorter or longer, capped by `max_hold`);
if that point has passed, drop the key now (as `stop_motor`). No effect if the
motor is not held. Lets HA correct a long move once the plug shows the bed is
empty or occupied (speed differs by up to ~18 %). Engine change: only
`HeldKey::deadline_us`/`duration_us` under the lock.

### F6. Run report event

When a motor run closes (deadline, `stop_motor`, `stop`, program pre-emption,
link loss), fire an HA event `esphome.bed_run` with
`{bed, motor, dir: up|down, ms: <first frame to first frame without the key>,
cause: deadline|stop_motor|stop|preempt|link}`. Implemented as a new trigger
`on_run_complete` (main-loop side, via an atomic queue like
`flat_done_ms_`) and `homeassistant.event` in `packages/bed.yaml`. HA uses the
actual run time instead of the requested one for its position bookkeeping and
for calibration.

### F7. Tests (tests/host)

- Tap mode: Flat and recall send `tap_press` of frames then the release burst,
  whatever duration was asked; hold mode unchanged (existing tests).
- Estimates: tap Flat sets unreliable + pending; no re-zero after any duration
  in tap mode; `confirm_flat`, `set_estimates` (partial -1 fields, running
  motor ignored), `invalidate_estimates`.
- `set_base_mode`: frames = mode word for 6 s then release; flag set only on
  completion; pre-emption by `stop` leaves the flag; restore from NVS stub.
- `move_retime`: shorten, lengthen, already-past (drops now), not-held (no-op),
  `max_hold` cap.
- Run report: one report per closed run with correct ms and cause.

### F8. README

New sections: base modes and how to switch, tap-mode semantics of Flat/recall,
the safety note from section 1, the HA contract (section 4), new actions and
options in the reference tables.

## 4. Contract between HA and the firmware

1. HA commands a Flat or preset in tap mode through the existing actions (or
   buttons); the ESP32 taps.
2. HA watches the bed plug: motion seen, then idle again (thresholds in the HA
   plan), with a timeout. On success HA calls `confirm_flat` (Flat) or
   `set_estimates` with the stored favourite positions (recall), on failure it
   leaves the estimates unreliable.
3. HA moves motors with `move` (hold-to-run), reads the actual run time from
   `esphome.bed_run`, and pushes its resulting positions with `set_estimates`.
4. When HA detects motor power that nothing commanded (handset, app, the base's
   own sleep timer), it calls `invalidate_estimates`.
5. A future absolute head-angle sensor (section 6) feeds HA, which pushes the
   head position with `set_estimates`. The firmware needs no change for it.

## 5. Calibration model (implemented HA-side, parameters documented here)

Per motor and direction:

- `T[load]`: full travel time for `load` in {empty, occupied} (substitution
  values today: occupied head 34 up / 30.5 down, feet 22/18.5, lumbar 12/8.5,
  pillow 12.5/9; empty head 34/36, feet 20.5/17.5, lumbar 13/9.5, pillow
  12.5/9).
- `L_start`: time from the first frame until the motor moves; `L_coast`: motion
  after the last frame (CU170 watchdog 217 ms plus mechanics). Effective travel
  of a run held `h` ms is `h - L_start + L_coast`.
- `P[load]`: typical plug power while running, to classify the load.

For one 10 % head move (~3.4 s) a 0.3 s latency error is ~1 % of travel, so
latency matters mostly for many small nudges (jog, sliders); the empty vs
occupied speed difference (up to ~18 %) matters for every move and comes first.

Measuring `L_start - L_coast` without new hardware (differential pulse test):
from Flat, run head up once for 20 s (A) and, separately, as 40 pulses of
0.5 s with 1 s gaps (B). Return each to Flat with a tap Flat while sampling the
plug as fast as it refreshes; the difference of the two return durations,
divided by 40 and scaled by `T_down/T_up`, is the per-pulse loss. Repeat 3x;
the ~5 s plug resolution gives about +/-0.1 s per pulse. A tilt sensor replaces
this with a direct measurement.

## 6. Slot for an absolute head-angle sensor (future)

A separate ESPHome device (M5Stack AtomS3, MPU6886 accelerometer) fixed to the
head deck reports pitch in degrees. HA maps it to percent with two calibration
points (angle at Flat = 0 %, at full up = 100 %), takes the head position from
it whenever it is fresh, uses it for a single closed-loop correction after a
head move, and pushes it into the ESP32 with `set_estimates`. Nothing in this
firmware depends on it; the HA plan reserves the settings for it.

## 7. Rollout and rollback (firmware)

1. Commit the pending `hold_key` work; tag the current firmware (`v1.2.1`) and
   keep its compiled image.
2. Implement F1-F8 with tests; flash. Both flags default to `hold`; bed 2 (already
   in tap mode on the base) gets `assume_base_mode(2, tap)`.
3. After the HA side handles tap mode, switch bed 1 with `set_base_mode(1, tap)`.

Rollback: `set_base_mode(N, hold)` (or `hold_key` with `0x08010000` for 6 s on
v1.2) puts a base back into hold mode; re-flash the tagged image; the HA plan
restores its scripts from backups. Bases stay paired through all of this.

## 8. Open questions

- Q1. Minimum reliable `tap_press` (is 300 ms enough, or is ~1 s needed)?
- Q2. Does a tap Flat on bed 1 still make the head limit switch chatter, and
  for how long after the motors stop?
- Q3. Does a held Flat or memory key longer than ~1 s do anything different
  in tap mode (long-press functions)? Until known, cap at `tap_press`.
- Q4. Does `store_memory` (Store 5 s, slot 2 s) still work in tap mode, or
  does tap mode change Store into a toggle?
- Q5. Do massage taps behave the same in tap mode?
- Q6. Can the mode be read back from the base (any status bit change)? If yes,
  the flag could be verified instead of assumed.
- Q7. Keep the estimate covers as a mirror, or drop the cover platform once HA
  owns positions?

## 9. As built (v1.3) and hardware notes

- `MODE_SWITCH_MS` is 6500: on bed 1 a 6000 ms hold did not switch the base;
  6500 ms did. From ~5 s into the hold the base flashes its under-bed light,
  which shows as the light bit toggling every ~100 ms in the status reports
  (answers Q6 in part: the switch can be confirmed, the mode itself still
  cannot be read). `set_base_mode` sets the flag only when the hold ran to the
  end and at least two such toggles were seen; the light state is not updated
  from those reports.
- `flat_hold` (action and "flat (long hold)" button): a Flat held for
  `flat_default_s` in either mode, kept as a fallback on request; it uses the
  hold-mode bookkeeping (including `flat_reset_min`).
- While any program other than a held Flat runs (tap Flat, recall, store, mode
  switch, taps, `hold_key`), frames are not counted as motor runs.
- Power: the ESP32 is probably powered from a USB port on bed 2's base, so
  power-cycling bed 2's outlet reboots the controller as well. Nothing is lost
  (mode flag, bonds and estimates are in flash); HA's plug detector ignores a
  plug for a while after it was switched on or came back.
- Bed 1's plug also feeds a phone charger on the base's USB port (~5 W while
  charging); HA's rolling-median baseline absorbs it.
