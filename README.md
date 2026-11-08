# bed-controller

ESPHome firmware that turns an ESP32 into a direct Bluetooth controller for two
Leggett & Platt adjustable bases with a DewertOkin CU170 receiver (the
"Prodigy CE / Prodigy 4" app profile, Okin 32-bit N-frames).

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
  connected/RSSI/bond/encryption/light sensors, buttons, a Bluetooth link
  switch and four estimate covers. Included twice with `n` and `mac`.
- `components/leggett_bed/`: the external component (C++ engine + codegen).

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
  release), memory recall (10 frames 100 ms apart, then silence; the box
  finishes the move itself and a release could cancel it), memory store (STORE
  `0x10000` 5 s, then the slot key 2 s, then release; slots 1, 2, 4 only, slot 3
  is the fixed Snore position), taps for the light and the massage keys (one
  frame, one 100 ms interval, then release). Starting a program drops held
  motors; anything that was streaming is released first, so a massage or light
  key is never ORed with a motor key.
- **Stop**: clears everything at once, sends the CU170 stop key `0x00040000`
  (interrupts a running recall or store), then the release burst.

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
  its status without toggling anything. `light_set` toggles only when the
  reported state differs and waits up to 3 s for the new state; without that
  confirmation the state becomes unknown. While it is unknown `light_set` is
  refused (and asks the box for its status again). A dropped link forgets it.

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

If your board is not an `esp32dev`, change the `board` substitution. Use a
classic ESP32 or an ESP32-S3/C3/C6 with Bluetooth LE.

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
| `flat` | bed | Hold Flat 45 s |
| `flat_for` | bed, duration_s | Hold Flat duration_s (max 60) |
| `recall_memory` | bed, slot 1-4 | Recall (3 = Snore) |
| `store_memory` | bed, slot 1, 2, 4 | Save the current position into the slot |
| `light_toggle` | bed | Toggle the under-bed light |
| `light_set` | bed, on (bool) | Light on or off: toggles only if the reported state differs; refused while unknown |
| `massage` | bed, control (`toggle`, `head_up`, `head_down`, `foot_up`, `foot_down`, `mode`) | One tap of a massage key: `toggle` is power (on and off), head/foot up/down the intensity, `mode` steps the wave pattern |

Example:

```yaml
action: esphome.bed_controller_move
data: {bed: 1, motor: head, direction: up, duration_ms: 12000}
```

Entities per bed: estimate covers for head, feet, pillow tilt and lumbar
(open = up, close = down), buttons (stop, flat, light toggle, memories, the six
massage controls, pair now, forget bond), the light switch (`Bed N light`,
driven by `light_set`, state from the base), sensors (connected, RSSI, bonded,
encrypted, under-bed light, alarm, sleep timer, max frame gap, late frames) and
the Bluetooth link switch.

Not provided, on purpose:

- **Anti-snore**: on this base it is the same key and the same recall burst as
  memory 3 (`0x4000`). Use `recall_memory` with slot 3 or the "snore (memory
  3)" button.
- **Massage off**: the base has no discrete off key; `toggle` switches massage
  on and off.
- **Setting or cancelling the sleep timer and the alarm**: the integration's
  `leggett_sleep_timer` / `leggett_alarm_timer` frames come from the app and are
  not hardware-verified on the CU170, and an expiring sleep timer moves the bed
  on its own. Only the indicators are exposed.

**The covers are estimates.** The base reports no position. They time moves
with the measured empty-bed travel times (substitutions `*_up_s`/`*_down_s`)
and only know about moves they started. A Flat that ran at least
`flat_reset_min_s` resets them to 0; a stop, recall, store or link loss
freezes them where they are. Memory recalls and the handset are not tracked.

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
| `bonded`, `encrypted`, `light`, `alarm`, `sleep_timer` | | binary sensors |
| `on_flat_complete` | | trigger, `duration_ms` |
| `on_holds_cleared` | | trigger: stop/flat/recall/store/link loss dropped motor holds |

## Tests

`tests/host/run.sh` compiles the real engine (`leggett_bed.cpp`) on the host
against stub ESPHome/ESP-IDF headers with a fake clock and checks the frames it
writes: single and combined moves, stop, per-motor stop, reversal, renewal,
recall, store, flat, the 60 s cap, light tap, every massage tap (words, both
frame formats, timing, never mixed with motors), the status request on
subscribe, `light_set` against reported, pending and unconfirmed states, link
loss, both frame formats and the 50 ms cadence. It needs a host C++ compiler
(`g++`, or set `CXX`; `zig c++` from the `ziglang` package works).

## Protocol source

The frame format, key words, timing and pairing behaviour come from the
ha-adjustable-bed integration (Leggett Okin family, Prodigy CE profile:
`profiles/okin_nframe.py`, `beds/leggett/okin.py`, `docs/beds/okin-nframe.md`)
and measurements on real CU170 bases.
