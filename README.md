# esphome-leggett-okin-bed

ESPHome firmware that turns an ESP32 into a direct Bluetooth controller for one
or two Leggett & Platt adjustable bases with a DewertOkin CU170 receiver (the
"Prodigy CE / Prodigy 4" app profile, Okin 32-bit N-frames), for Home
Assistant.

Smooth motor moves without Bluetooth proxies, Flat and memory presets, the
under-bed light, massage, position estimates as covers, and the base's
hold/tap preset modes. Every hold has a deadline on the ESP32 itself, so a
Wi-Fi or Home Assistant outage cannot keep a motor running.

Not affiliated with Leggett & Platt or DewertOkin. Use at your own risk: this
moves furniture people lie on. Keep the handset within reach.

## Contents

- [Hardware](#hardware)
- [Why](#why)
- [Architecture](#architecture)
- [Setup](#setup)
- [Home Assistant interface](#home-assistant-interface)
- [Configuration reference](#configuration-reference-leggett_bed)
- [Troubleshooting](#troubleshooting)
- [Limitations](#limitations)
- [Tests](#tests)
- [Protocol source](#protocol-source)
- [Licence](#licence)

## Hardware

- **Bed base**: Leggett & Platt base with a DewertOkin **CU170** control box
  that the "Prodigy CE" / "Prodigy 4" phone app (or the Home Assistant
  [ha-adjustable-bed](https://github.com/kristofferR/ha-adjustable-bed)
  integration's Leggett Okin / Prodigy CE profile) controls over Bluetooth.
  A base advertises the Okin service `62741523-52f9-8864-b1ab-3b3a8d65950b`.
  Other Okin boxes may share the frame format but are untested; check the key
  words in `components/leggett_bed/leggett_bed.h` against your profile first.
- **Controller**: any ESP32 with Bluetooth LE that ESPHome supports with the
  ESP-IDF framework (classic ESP32 such as an `esp32dev` board, or ESP32-S3,
  C3, C6). Developed on a classic ESP32 DevKit; one ESP32 drives two bases.
- **Power**: a USB power supply, or a USB port on one of the bases. If it
  hangs off a base, power-cycling that base's outlet reboots the ESP32 too
  (harmless, see the power note below).
- **Placement**: within Bluetooth range of both control boxes, usually under
  or next to the bed. Check the "Bed N RSSI" sensors; above about -85 dBm is
  fine.
- Optional, for the tap-mode contract below: a smart plug with power metering
  on each bed's outlet, read by Home Assistant.

No wiring to the bed: the ESP32 talks to the control box over Bluetooth only,
like the phone app.

## Why

The CU170 moves a motor only while its key keeps arriving. A held key is
re-sent every ~100 ms, and the box stops the motor when no fresh frame arrives
within ~217 ms. Through Home Assistant -> Wi-Fi -> Bluetooth proxy -> bed,
Wi-Fi jitter delivers those frames in bursts, so the motor stops and restarts.

Here the ESP32 talks to both bases itself and generates the frame stream
locally from a hardware timer. Wi-Fi only carries high-level commands such as
"head up for 12 s", "stop", "go flat" or "recall memory 2".

## Architecture

```
Home Assistant ──(ESPHome API: actions, covers, buttons)──> ESP32
                                                            │
                            leggett_bed engine (per bed)    │ esp_timer, every 100 ms
                            held keys + deadlines ──OR──> one command word
                                                            │
                            ble_client (per bed, bonded, encrypted)
                                                            │ write without response
                                                            ▼
                                         Leggett base (CU170), service 62741523-…
```

- `bed-controller.yaml`: board, Wi-Fi, API (with the actions), OTA, BLE
  security, the two bed packages, travel-time substitutions.
- `packages/bed.yaml`: everything for one bed: `ble_client`, the engine,
  connected/RSSI/bond/encryption/light/active sensors, buttons, the light and
  Bluetooth link switches and four estimate covers. Included twice with `n` and `mac`.
- `components/leggett_bed/`: the external component (C++ engine + codegen),
  with the `leggett_bed` cover platform for the position estimates.

### The engine

Per bed it keeps:

- **Held motor keys**: head, feet, pillow, lumbar, each up or down with its own
  deadline. All held keys are ORed into one word and sent every refresh tick
  (CU170 combines keys, as the HA integration's merged stream does). A motor's
  time counts from its first frame. Renewing the same motor and direction
  extends the hold; the opposite direction replaces it after one frame without
  that motor. When every key has expired, the release burst follows: 4 zero
  frames 100 ms apart.
- **Exclusive programs**: Flat (held key `0x08000000` for 45 s by default, then
  release), memory recall (the memory key held for `memory_hold`, 40 s by
  default, then release; see below), memory store (STORE
  `0x10000` 5 s, then the slot key 2 s, then release; slots 1, 2, 4 only, slot 3
  is the fixed Snore position), taps for the light and the massage keys (one
  frame, one 100 ms interval, then release). Starting a program drops held
  motors; anything that was streaming is released first, so a massage or light
  key is never ORed with a motor key.
- **Stop**: clears everything at once, sends the CU170 stop key `0x00040000`
  (interrupts a running recall or store), then the release burst.

**Memory recall is a held key.** These CU170 boxes are set to hold-required
presets: they drive toward a stored position only while the memory key keeps
arriving. The integration's one-shot burst (10 frames) moved the motors for
under 2 s on the real beds. So `recall_memory` streams the memory key every
100 ms for `memory_hold` (substitution `memory_hold_s`, 40 s; the slowest full
travel is ~36 s, head down) and then sends the release burst, like Flat. Slot 3
(Snore) uses the same path. A stop, a move, Flat, a store or another recall
pre-empts it at once (a stop with the CU170 stop key, the others with the
release burst first). **Expected, to be verified on hardware:** the box stops
each motor at the stored position on its own while the key is still held, so
the rest of the hold does nothing. If a bed overshoots or keeps going, shorten
`memory_hold_s` or use `recall_memory_for` with a shorter hold.

Memory store matches the integration's `program_memory`: STORE held 5 s (50
frames), then the slot key held 2 s (20 frames) with no zero frame between the
two stages, then the four-frame release. Not hardware-tested yet.

### Base modes: hold and tap

A CU170 has two preset modes, switched on the base itself and kept across power
cuts:

- **Hold mode** (factory): Flat and memory presets move only while their key
  keeps arriving. The ESP32 holds Flat for `flat_default_s` (45 s) and a recall
  for `memory_hold_s` (40 s), as described above.
- **Tap mode** (press-and-release): a ~1 s press of Flat or a memory key (1-4,
  3 = Snore) runs the preset **to completion** on the base. The ESP32 presses
  the key for `tap_press` (1 s) and releases. The motor keys (head, feet,
  pillow, lumbar) stay hold-to-run in both modes, so `move`, the covers and
  `stop_motor` work the same. The CU170 stop key interrupts a running preset.

Switch with the `set_base_mode` action (`mode: tap` or `hold`): it holds the
base's mode key for 6.5 s (tap: `0x01800000`, massage head-down + foot-down;
hold: `0x08010000`, Flat + Store) and releases. The base beeps and, from about
5 s into the hold, flashes its under-bed light; the flashes show up in its
status reports. The component changes its mode flag ("Bed N tap mode") only if
the hold ran to the end **and** the flashes were seen; otherwise it logs a
warning and leaves the flag. 6.0 s was not always enough on real bases.
`assume_base_mode` sets the flag without sending anything (for a base already
switched, or after a factory reset). The flag is stored in flash and restored
at boot; `base_mode` (substitution, default `hold`) is only the value before
anything was stored.

Massage taps are single frames and are never combined, so they cannot form the
tap-mode combo by accident. Keep it that way.

**Safety change in tap mode:** in hold mode nothing moves once frames stop
(link loss, ESP32 reboot). In tap mode a started Flat or preset finishes on
its own even if the ESP32 or Home Assistant dies. It is bounded (a preset ends
at its target, at most ~36 s), and the stop key and the handset still
interrupt it.

The press is never longer than `tap_press`, so it cannot reach a long-press
function of the base. The one exception is the fallback **`flat_hold`** (and
the "Bed N flat (long hold)" button): it holds Flat for `flat_default_s`
whatever the mode, which works in both modes (in tap mode the first second
starts Flat and the rest of the hold is harmless).

"Bed N active" still means "frames on the wire": in tap mode it turns off
~1.5 s after a Flat or recall press while the base keeps moving. Do not use it
as "the bed has stopped"; the Home Assistant side uses the bed plug's power.

Power note: the ESP32 itself may be powered from a USB port on one of the
bases. Power-cycling that base's outlet then reboots the controller too; the
mode flag, bonds and estimates come back from flash, and anything that was
streaming stops (in hold mode the motors stop at the CU170 watchdog).

Safety:

- The frame stream and every deadline live in an `esp_timer` callback, not in
  Home Assistant and not in the ESPHome main loop. A Wi-Fi, API or HA stall
  cannot extend a hold: the worst case is the hold you asked for, at most 60 s
  (`max_hold`, also the cap for Flat).
- Nothing is queued while the link is down or not encrypted; commands are
  refused (logged), and a dropped link clears all holds. The CU170 itself stops
  ~217 ms after the last frame.
- `skip_unhandled_events` is set on the timer, so a stalled task never fires a
  burst of catch-up frames.

- **Light state**: the base reports the under-bed light (and its alarm and
  sleep-timer indicators) in its status notifications. After subscribing, the
  component sends the app's four idle zero frames, which make the box report
  its status without toggling anything. `light_set` decides from the last
  reported state and toggles when it differs. While a toggle is in flight (up
  to 3 s, until a report shows the new state) a repeated `light_set` to the
  same state does not toggle again. If nothing was reported on this link yet,
  it sends the idle frames, waits up to 1.5 s for the report and then decides.
  Every decision is logged at INFO (`light_set on: the base reports it off;
  toggling`). A dropped link forgets the state.

### Frames

Revision 1 (plain, used when characteristic `0x1721` exists under the service):
`04 02 <word big-endian>`, e.g. head up `04 02 00 00 00 01`, release
`04 02 00 00 00 00`. Revision 0 (otherwise): `E5 FE 16 <word> <checksum>`, the
checksum being the inverted low byte of the sum of the first seven bytes.
`frame_format: auto` (default) picks per connection, like the integration.

### Diagnostics

Each bed has "max frame gap (last move)" and "late frames (last move)" sensors,
published when a stream ends (after its release burst). Gaps over
`gap_warning` (150 ms) are logged as warnings. Set the substitution
`log_frames: "true"` to log every frame with its time and gap.

## Setup

### 1. Secrets

```
cp secrets.example.yaml secrets.yaml
```

Fill in Wi-Fi, a fresh API key (`openssl rand -base64 32`), an OTA password,
and the two base MAC addresses (`bed1_mac`, `bed2_mac`). The HA
adjustable_bed integration shows them, as does a BLE scanner app.
`secrets.yaml` is git-ignored.

If your board is not an `esp32dev`, change `board` (and `variant`) under
`esp32:` in `bed-controller.yaml`. Use a classic ESP32 or an ESP32-S3/C3/C6
with Bluetooth LE, with the ESP-IDF framework.

**One bed only:** delete the `bed2` entry under `packages:` and the `bed2_mac`
secret.

**Using only the component** in your own ESPHome config: pull it from GitHub
and copy `packages/bed.yaml` (or the parts you want) next to your config.

```yaml
external_components:
  - source: github://theSiegs/esphome-leggett-okin-bed@main
    components: [leggett_bed]
```

### 2. Compile and flash

ESPHome CLI:

```
python3 -m venv ~/esphome-venv && ~/esphome-venv/bin/pip install esphome
~/esphome-venv/bin/esphome config bed-controller.yaml
~/esphome-venv/bin/esphome compile bed-controller.yaml
~/esphome-venv/bin/esphome run bed-controller.yaml     # USB the first time, OTA after
```

ESPHome Device Builder (HA add-on): copy `bed-controller.yaml`, `packages/` and
`components/` into the add-on's `/config/esphome/` folder (keep the relative
paths), put the secrets into its `secrets.yaml`, then Install.

Then adopt the device in Home Assistant (Settings > Devices > ESPHome) with the
API key.

### 3. Hand the bases over from the HA integration

A base accepts one Bluetooth connection. While the ESP32 owns a bed, **disable
that bed's adjustable_bed config entry** (Settings > Devices & services >
Adjustable Bed > the entry > ⋮ > Disable). Otherwise the integration (through a
proxy) and the ESP32 fight over the connection. Also keep the phone app closed.

To give a bed back temporarily, switch off "Bed N Bluetooth link" on the ESP32
(it disconnects and stops reconnecting), then enable the integration entry.

### 4. First pairing (once per bed)

The write characteristic needs an encrypted, bonded link. The base accepts a
new pairing only in a window that opens ~60-90 s after power-on.

1. Make sure the ESP32 is running and "Bed N Bluetooth link" is on. The log
   shows `Not bonded. Power-cycle the base…` once connected.
2. Unplug the base, wait 10 s, plug it back in.
3. Wait ~60-90 s until its light turns off and a blue light flashes.
4. Press **Bed N pair now** in Home Assistant. If the ESP32 is connected it
   pairs on the live link; if not, it pairs on the next connection within
   3 minutes (`pairing_window`).
5. The log shows `Link encrypted (new bond)` and `Ready for commands`;
   "Bed N bonded" and "Bed N link encrypted" turn on.

The bond is stored in the ESP32's NVS and survives reboots and OTA updates.
On every later connection the component encrypts the link with the stored keys
(`Link encrypted (stored bond)`); it never asks for a fresh pairing on its own.

If the base loses its bond (factory reset, other pairing), the log shows
`The base rejected the stored bond`. Press **forget bond**, then repeat the
pairing steps. Only press forget bond when you can do the pairing window.

## Home Assistant interface

Actions (Developer tools > Actions, `esphome.bed_controller_<action>`), `bed`
is 1 or 2:

| Action | Fields | What it does |
|---|---|---|
| `move` | bed, motor (`head`, `feet`, `pillow`, `lumbar`), direction (`up`, `down`), duration_ms | Hold one motor key for duration_ms (max 60000), then release. Concurrent moves of different motors combine. |
| `stop_motor` | bed, motor | Release one motor; others keep moving |
| `stop` | bed | CU170 stop + release, everything |
| `flat` | bed | Hold mode: hold Flat 45 s. Tap mode: a 1 s press (the base finishes Flat) |
| `flat_for` | bed, duration_s | Hold mode: hold Flat duration_s (max 60). Tap mode: the same 1 s press |
| `flat_hold` | bed, duration_s | Hold Flat duration_s (0 = 45 s) in either mode (fallback) |
| `recall_memory` | bed, slot 1-4 | Hold mode: hold the memory key for `memory_hold_s` (40 s), then release (3 = Snore). Tap mode: a 1 s press |
| `recall_memory_for` | bed, slot 1-4, hold_s | The same with an explicit hold, 1-60 s (0 = `memory_hold_s`); ignored in tap mode |
| `set_base_mode` | bed, mode (`tap`, `hold`) | Hold the base's mode key 6.5 s; the flag follows if the base acknowledged it |
| `assume_base_mode` | bed, mode | Set the mode flag only |
| `set_estimates` | bed, head, feet, lumbar, pillow (0-100, -1 = leave), valid | Overwrite the estimates (HA mirror); running motors are left alone |
| `confirm_flat` | bed | Every estimate 0 and reliable (HA saw a tap Flat finish) |
| `invalidate_estimates` | bed | Every estimate unreliable (HA saw handset/app use) |
| `move_retime` | bed, motor, total_ms | A running move ends total_ms after its first frame (now, if that is past) |
| `hold_key` | bed, key (decimal), duration_ms | Diagnostic: hold any key word, then release |
| `store_memory` | bed, slot 1, 2, 4 | Save the current position into the slot |
| `light_toggle` | bed | Toggle the under-bed light |
| `light_set` | bed, on (bool) | Light on or off: toggles only if the reported state differs; asks the base first if nothing was reported yet |
| `massage` | bed, control (`toggle`, `head_up`, `head_down`, `foot_up`, `foot_down`, `mode`) | One tap of a massage key: `toggle` is power (on and off), head/foot up/down the intensity, `mode` steps the wave pattern |

Example:

```yaml
action: esphome.bed_controller_move
data: {bed: 1, motor: head, direction: up, duration_ms: 12000}
```

Every action returns as soon as the command is queued; none blocks for the
movement. To wait for a move, Flat or recall to finish, wait for "Bed N active"
(`binary_sensor.<device>_bed_N_active`) to turn off. It is on while anything is
sent, including the release burst, and turns off ~0.4 s after the last key
frame. For a recall that is `memory_hold_s` plus ~0.5 s, unless something
pre-empts it.

Entities per bed: estimate covers for head, feet, pillow tilt and lumbar
(open = up, close = down), buttons (stop, flat, light toggle, memories, the six
massage controls, pair now, forget bond), the light switch (`Bed N light`,
driven by `light_set`, state from the base), sensors (connected, RSSI, bonded,
encrypted, under-bed light, alarm, sleep timer, active, estimates reliable, max
frame gap, late frames) and the Bluetooth link switch.

Not provided, on purpose:

- **Anti-snore**: on this base it is the same key as memory 3 (`0x4000`). Use
  `recall_memory` with slot 3 or the "snore (memory 3)" button; it is held like
  every recall.
- **Massage off**: the base has no discrete off key; `toggle` switches massage
  on and off.
- **Setting or cancelling the sleep timer and the alarm**: the integration's
  `leggett_sleep_timer` / `leggett_alarm_timer` frames come from the app and are
  not hardware-verified on the CU170, and an expiring sleep timer moves the bed
  on its own. Only the indicators are exposed.

### Contract with Home Assistant (tap mode)

Only Home Assistant sees the bed plug's power, so it owns the tracked
positions and the covers mirror it:

1. HA starts a Flat or preset through the actions or buttons; in tap mode the
   ESP32 presses the key.
2. HA watches the plug: motion, then idle again (or no motion at all), with a
   timeout. On success it calls `confirm_flat` (Flat) or `set_estimates` with
   the stored favourite's positions (recall); on failure the estimates stay
   unreliable.
3. HA moves motors with `move` (hold-to-run), reads the actual run time from the
   `esphome.bed_run` event (`bed`, `motor`, `dir`, `ms`, `cause`: `deadline`,
   `stop_motor`, `stop`, `preempt` or `link`), may shorten or lengthen a long
   move with `move_retime` once the plug shows whether the bed is occupied, and
   pushes its positions with `set_estimates`.
4. Motor power that nothing commanded (handset, app, the base's sleep timer)
   makes HA call `invalidate_estimates`.

A tap Flat marks every estimate unreliable at its first frame and the covers
show "closing" until HA confirms it (`confirm_flat`/`set_estimates`) or a stop,
a move or a link loss ends that; there is no time-based re-zero in tap mode.
A tap recall marks the estimates unreliable as before. `esphome.bed_run` is
fired for every closed run of a motor key, not for Flat.

**The covers are estimates.** The base reports no position. The engine times
every run of each motor from the frames it actually sends, with the measured
travel times (substitutions `*_up_s`/`*_down_s`, measured with someone on the bed), so the covers
follow everything the ESP32 does:

- `move`, the covers themselves, `stop_motor` and `stop`: the motor ran from
  the first frame with its key to the first frame without it (the actual
  elapsed time, not the requested one). A run at least as long as the full
  travel puts the motor at its limit exactly.
- Flat: every motor counts as moving down while Flat is held. A Flat that ran
  at least `flat_reset_min_s` sets every estimate to 0.
- Link loss: the run ends at the CU170 watchdog, 217 ms after the last frame.
- Memory recall: the box moves to a stored position the estimates do not know.
  The covers freeze where they were and "Bed N estimates reliable" turns off.
  Each motor becomes reliable again after a run long enough to reach a limit
  (a cover sent fully open or closed does this) or after a full Flat.
- Massage, light and store do not move the estimates.
- The handset, the phone app and the base's own sleep timer are not seen.

A cover sent fully open or closed holds for the full travel plus
`endstop_margin_ms`; a partial target is a timed move from the current
estimate. Positions and reliability are saved and restored across reboots.

## Configuration reference (`leggett_bed`)

| Option | Default | |
|---|---|---|
| `ble_client_id` | | the bed's `ble_client` |
| `bed_number` | | 1-9, the `bed` field of the actions |
| `frame_format` | `auto` | `auto`, `plain` (rev 1), `envelope` (rev 0) |
| `refresh_interval` | `100ms` | 50-150 ms |
| `release_frames` | `4` | zero frames after a hold, 100 ms apart |
| `max_hold` | `60s` | cap for any single hold, including Flat |
| `cu170_stop` | `true` | send the CU170 stop key on Stop |
| `require_encryption` | `true` | refuse commands until the link is encrypted |
| `pairing_window` | `180s` | how long a "pair now" press stays armed |
| `gap_warning` | `150ms` | log gaps longer than this |
| `log_frames` | `false` | log every frame |
| `max_frame_gap`, `late_frames` | | sensors |
| `memory_hold` | `40s` | how long `recall_memory` holds the memory key (1-60 s), hold mode |
| `flat_reset_min` | `45s` | a held Flat at least this long resets every estimate to 0 (not in tap mode) |
| `base_mode` | `hold` | `hold` or `tap`: mode flag before anything is stored in flash |
| `tap_press` | `1000ms` | tap mode: Flat/memory press length (200-2000 ms) |
| `bonded`, `encrypted`, `light`, `alarm`, `sleep_timer`, `active`, `estimates_valid`, `tap_mode` | | binary sensors |
| `on_flat_complete` | | trigger, `duration_ms` (held Flat only) |
| `on_run_complete` | | trigger: `motor`, `dir`, `ms`, `cause` per closed motor-key run |
| `on_holds_cleared` | | trigger: stop/flat/recall/store/link loss dropped motor holds |

Cover platform `leggett_bed`: `leggett_bed_id`, `motor` (`head`, `feet`,
`pillow`, `lumbar`), `up_duration`, `down_duration` (full travel), and
`endstop_margin` (default `3s`), plus the usual cover options.

## Troubleshooting

| Symptom | What to check |
|---|---|
| `Okin write characteristic not found` | Not a CU170/Okin base, or the wrong MAC. Check the MAC with a BLE scanner app; the base advertises service `62741523-…`. |
| "Bed N connected" stays off | Out of range (check RSSI), or something else holds the base's one connection: the HA adjustable_bed entry, a Bluetooth proxy, or the phone app. Disable or close them. |
| `Not bonded. Power-cycle the base…` | First pairing not done yet: follow [First pairing](#4-first-pairing-once-per-bed). |
| `Encryption failed … rejected the stored bond` | The base lost its bond (factory reset, paired elsewhere). Press **forget bond**, then pair again in the pairing window. |
| `Pairing was refused` | The base was not in its pairing window. Power-cycle it, wait until the blue light flashes (~60-90 s), then press **pair now**. |
| `Frame write failed … link not encrypted` | The link came up without encryption; check the bond as above. |
| A motor stops and starts during a move | Look at "max frame gap" / "late frames" and the `Frame gap` warnings. Gaps over ~200 ms mean the ESP32 is too busy (other components, heavy logging) or the radio is crowded; move the ESP32 closer and leave `log_frames` off. |
| A memory recall or Flat stops early (hold mode) | Raise `memory_hold_s` / `flat_default_s`, or switch the base to tap mode with `set_base_mode`. |
| `set_base_mode` logs "did not acknowledge" | The base did not flash its light during the hold. Try again; if the base did beep and switch, use `assume_base_mode`. |
| The covers are wrong | They are estimates (see above). Send a cover fully closed, or run Flat, to put them back at a known limit; handset and app use is not seen. |
| Commands are ignored with "not encrypted" | `require_encryption` is on (default) and the link is not encrypted yet. Wait for "Ready for commands" in the log. |

Logs: `esphome logs bed-controller.yaml`, or the device's log in the ESPHome
Device Builder. Every command, refusal and decision is logged at INFO or WARN
with a `[bed N]` prefix.

## Limitations

- No position feedback: the base reports none, so the covers are dead
  reckoning from measured travel times. Measure your own (substitutions
  `*_up_s`/`*_down_s`); the defaults are for one particular bed with someone
  lying on it, and travel times differ with load.
- Handset, phone app and the base's own sleep timer are not seen by the ESP32.
- A base accepts one Bluetooth connection: while the ESP32 has it, the phone
  app and the HA integration cannot connect (switch "Bed N Bluetooth link"
  off to lend it).
- Memory store and the alarm/sleep timer commands are not hardware-tested
  (store) or not offered (timers).
- Run on real beds with ESPHome 2026.10 on a classic ESP32; the config also
  validates with ESPHome 2026.12.

## Tests

`tests/host/run.sh` compiles the real engine (`leggett_bed.cpp`) on the host
against stub ESPHome/ESP-IDF headers with a fake clock and checks the frames it
writes: single and combined moves, stop, per-motor stop, reversal, renewal,
the held recall (default, explicit and capped holds, Snore, pre-emption by
stop, a move and another recall), store, flat, the 60 s cap, light tap, every
massage tap (words, both frame formats, timing, never mixed with motors), the
status request on subscribe, `light_set` (reported off then on, in-flight,
unconfirmed and not-yet-reported states), the position estimates (move, stop,
stop_motor, reversal, clamping, Flat, recall, link loss), the active flag, link
loss, both frame formats and the 50 ms cadence; and for tap mode: Flat and
recall presses whatever the duration asked, `tap_press`, `flat_hold`, no
re-zero and `flat_pending` after a tap Flat, `confirm_flat`, `set_estimates`
(partial, running motor), `invalidate_estimates`, `set_base_mode` (frames,
acknowledgement, pre-emption, the flag in flash), `move_retime` (shorten,
lengthen, past, idle, cap) and the run reports with their causes. It needs a host C++ compiler
(`g++`, or set `CXX`; `zig c++` from the `ziglang` package works).

## Protocol source

The frame format, key words, timing and pairing behaviour come from the
ha-adjustable-bed integration (Leggett Okin family, Prodigy CE profile:
`profiles/okin_nframe.py`, `beds/leggett/okin.py`, `docs/beds/okin-nframe.md`)
and measurements on real CU170 bases.

Thanks to the ha-adjustable-bed authors for the protocol work; no code was
copied from it.

## Licence

MIT, see [LICENSE](LICENSE).
