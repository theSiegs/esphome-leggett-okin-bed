#pragma once

// Direct BLE controller for Leggett & Platt bases with a DewertOkin CU170
// receiver (Prodigy CE / Prodigy 4 app profile, Okin 32-bit N-frames).
//
// The CU170 moves a motor only while its key keeps arriving: it stops the
// motor ~217 ms after the last frame. This component generates the held-key
// stream on the ESP32 itself, from an esp_timer, so Wi-Fi only carries
// high-level commands and every hold has an on-device deadline.

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif

#ifdef USE_ESP32

#include <esp_gap_ble_api.h>
#include <esp_gattc_api.h>
#include <esp_timer.h>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace esphome::leggett_bed {

namespace espbt = esphome::esp32_ble_tracker;

// Okin key words for the Prodigy CE profile (ha-adjustable-bed,
// profiles/okin_nframe.py `_LEGGETT_KEYS` and `cu170_stop`).
static constexpr uint32_t KEY_HEAD_UP = 0x00000001;
static constexpr uint32_t KEY_HEAD_DOWN = 0x00000002;
static constexpr uint32_t KEY_FEET_UP = 0x00000004;
static constexpr uint32_t KEY_FEET_DOWN = 0x00000008;
static constexpr uint32_t KEY_PILLOW_UP = 0x00000010;
static constexpr uint32_t KEY_PILLOW_DOWN = 0x00000020;
static constexpr uint32_t KEY_LUMBAR_UP = 0x00000040;
static constexpr uint32_t KEY_LUMBAR_DOWN = 0x00000080;
static constexpr uint32_t KEY_MEMORY_1 = 0x00001000;
static constexpr uint32_t KEY_MEMORY_2 = 0x00002000;
static constexpr uint32_t KEY_MEMORY_3 = 0x00004000;  // ships as the Snore position
static constexpr uint32_t KEY_MEMORY_4 = 0x00008000;
static constexpr uint32_t KEY_MEMORY_STORE = 0x00010000;
static constexpr uint32_t KEY_LIGHT = 0x00020000;
static constexpr uint32_t KEY_CU170_STOP = 0x00040000;
static constexpr uint32_t KEY_FLAT = 0x08000000;
// Massage keys, as bound in the Prodigy CE layouts (not the app's FBP_KEYCODE_*
// names). Power is one toggle; there is no discrete massage-off key on this box.
static constexpr uint32_t KEY_MASSAGE_TOGGLE = 0x00000100;     // massage_step
static constexpr uint32_t KEY_MASSAGE_FOOT_UP = 0x00000400;
static constexpr uint32_t KEY_MASSAGE_HEAD_UP = 0x00000800;
static constexpr uint32_t KEY_MASSAGE_HEAD_DOWN = 0x00800000;
static constexpr uint32_t KEY_MASSAGE_FOOT_DOWN = 0x01000000;
static constexpr uint32_t KEY_MASSAGE_MODE = 0x10000000;       // massage_wave_step
// Base mode switches (hardware-verified, CU170): held ~6 s, the base beeps and
// flashes its light (the light bit toggles in the status reports) and keeps the
// new mode across power cuts. Tap = press-and-release presets (a short Flat or
// memory press runs to completion); hold = presets move only while held.
static constexpr uint32_t KEY_MODE_TAP = KEY_MASSAGE_HEAD_DOWN | KEY_MASSAGE_FOOT_DOWN;  // 0x01800000
static constexpr uint32_t KEY_MODE_HOLD = KEY_FLAT | KEY_MEMORY_STORE;                    // 0x08010000
// 6000 ms was not always enough on hardware; the acknowledgement starts ~5 s in.
static constexpr uint32_t MODE_SWITCH_MS = 6500;
// Light-bit changes during the mode hold that count as the base's acknowledgement.
static constexpr uint32_t MODE_ACK_FLIPS = 2;

// CU170 status receipt bit for the under-bed light (integration: CU170_LIGHT_MASK).
static constexpr uint32_t STATUS_LIGHT_MASK = 0x00020000;
static constexpr uint32_t STATUS_ALARM_MASK = 0x00400000;        // CU170_ALARM_MASK
static constexpr uint32_t STATUS_SLEEP_TIMER_MASK = 0x00800000;  // CU170_SLEEP_MASK
// light_set: how long a sent toggle counts as in flight (integration
// LIGHT_STATE_TIMEOUT_S), and how long an unknown state waits for a report.
static constexpr uint32_t LIGHT_CONFIRM_MS = 3000;
static constexpr uint32_t LIGHT_STATUS_WAIT_MS = 1500;
// The CU170 stops a motor this long after the last frame that carried its key.
static constexpr uint32_t CU170_WATCHDOG_MS = 217;

// Timing from the integration's Prodigy CE profile.
static constexpr uint32_t RELEASE_SPACING_MS = 100;  // LEGGETT_HOLD release_ms
static constexpr uint32_t TAP_HOLD_MS = 100;  // tap: one write, one 100 ms interval, then release
static constexpr uint32_t STORE_ARM_MS = 5000;  // LEGGETT_STORE_HOLD_MS
static constexpr uint32_t STORE_SLOT_MS = 2000;

enum Motor : uint8_t { MOTOR_HEAD = 0, MOTOR_FEET, MOTOR_PILLOW, MOTOR_LUMBAR, MOTOR_COUNT };

enum class FrameFormat : uint8_t { AUTO = 0, PLAIN, ENVELOPE };

/// Why a motor run ended (run report, on_run_complete).
enum RunCause : uint8_t { CAUSE_DEADLINE = 0, CAUSE_STOP_MOTOR, CAUSE_STOP, CAUSE_PREEMPT, CAUSE_LINK, CAUSE_COUNT };

enum MassageControl : uint8_t {
  MASSAGE_TOGGLE = 0,
  MASSAGE_HEAD_UP,
  MASSAGE_HEAD_DOWN,
  MASSAGE_FOOT_UP,
  MASSAGE_FOOT_DOWN,
  MASSAGE_MODE,
  MASSAGE_COUNT
};

class LeggettBed;

class FlatCompleteTrigger : public Trigger<uint32_t> {
 public:
  explicit FlatCompleteTrigger(LeggettBed *parent);
};

class HoldsClearedTrigger : public Trigger<> {
 public:
  explicit HoldsClearedTrigger(LeggettBed *parent);
};

/// motor, dir ("up"/"down"), ms (first frame with the key to the first without), cause.
class RunCompleteTrigger : public Trigger<std::string, std::string, uint32_t, std::string> {
 public:
  explicit RunCompleteTrigger(LeggettBed *parent);
};

class LeggettBed : public Component, public ble_client::BLEClientNode {
 public:
  // --- ESPHome lifecycle -------------------------------------------------
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_BLUETOOTH; }

  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;
  void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) override;

  // --- configuration -----------------------------------------------------
  void set_bed_number(uint8_t n) { this->bed_number_ = n; }
  void set_frame_format(FrameFormat f) { this->frame_format_ = f; }
  void set_refresh_interval(uint32_t ms) { this->refresh_ms_ = ms; }
  void set_release_frames(uint8_t n) { this->release_frames_ = n; }
  void set_max_hold(uint32_t ms) { this->max_hold_ms_ = ms; }
  void set_use_stop_key(bool v) { this->use_stop_key_ = v; }
  void set_require_encryption(bool v) { this->require_encryption_ = v; }
  void set_pairing_window(uint32_t ms) { this->pairing_window_ms_ = ms; }
  void set_gap_warning(uint32_t ms) { this->gap_warning_ms_ = ms; }
  void set_log_frames(bool v) { this->log_frames_ = v; }
  void set_memory_hold(uint32_t ms) { this->memory_hold_ms_ = ms; }
  void set_flat_reset_min(uint32_t ms) { this->flat_reset_ms_ = ms; }
  /// Initial base mode when nothing is stored yet (true = tap).
  void set_initial_tap_mode(bool tap) { this->initial_tap_ = tap; }
  /// Tap mode: how long Flat and memory keys are pressed (200-2000 ms).
  void set_tap_press(uint32_t ms) { this->tap_press_ms_ = ms; }
  /// Full travel times of one motor (estimate covers). 0 = not tracked.
  void set_travel(Motor m, uint32_t up_ms, uint32_t down_ms) {
    if (m < MOTOR_COUNT) {
      this->travel_up_ms_[m] = up_ms;
      this->travel_down_ms_[m] = down_ms;
    }
  }
#ifdef USE_SENSOR
  void set_max_frame_gap_sensor(sensor::Sensor *s) { this->max_gap_sensor_ = s; }
  void set_late_frames_sensor(sensor::Sensor *s) { this->late_frames_sensor_ = s; }
#endif
#ifdef USE_BINARY_SENSOR
  void set_bonded_binary_sensor(binary_sensor::BinarySensor *s) { this->bonded_sensor_ = s; }
  void set_encrypted_binary_sensor(binary_sensor::BinarySensor *s) { this->encrypted_sensor_ = s; }
  void set_light_binary_sensor(binary_sensor::BinarySensor *s) { this->light_sensor_ = s; }
  void set_alarm_binary_sensor(binary_sensor::BinarySensor *s) { this->alarm_sensor_ = s; }
  void set_sleep_timer_binary_sensor(binary_sensor::BinarySensor *s) { this->sleep_timer_sensor_ = s; }
  void set_active_binary_sensor(binary_sensor::BinarySensor *s) { this->active_sensor_ = s; }
  void set_estimates_valid_binary_sensor(binary_sensor::BinarySensor *s) { this->estimates_valid_sensor_ = s; }
  void set_tap_mode_binary_sensor(binary_sensor::BinarySensor *s) { this->tap_mode_sensor_ = s; }
#endif
  /// Fired (main loop) once per closed motor run of a motor key (not Flat).
  void add_on_run_complete_callback(std::function<void(std::string, std::string, uint32_t, std::string)> &&cb) {
    this->run_complete_callback_.add(std::move(cb));
  }
  void add_on_flat_complete_callback(std::function<void(uint32_t)> &&cb) {
    this->flat_complete_callback_.add(std::move(cb));
  }
  /// Fired (main loop) when motor holds are dropped by something other than
  /// their own deadline or stop_motor(): stop, flat/recall/store, link loss.
  void add_on_holds_cleared_callback(std::function<void()> &&cb) { this->holds_cleared_callback_.add(std::move(cb)); }

  // --- commands (call from the main loop: lambdas, API actions, covers) ----
  /// Hold one motor key for duration_ms (capped at max_hold). Renewing the
  /// same motor and direction extends the hold; the other direction replaces it.
  bool move(const std::string &motor, bool up, uint32_t duration_ms);
  bool move(Motor motor, bool up, uint32_t duration_ms);
  /// Drop one motor's key; the other held motors keep moving.
  void stop_motor(const std::string &motor);
  void stop_motor(Motor motor);
  /// Clear everything now, send the CU170 stop key (if enabled), then the release burst.
  void stop();
  /// Flat. Hold mode: hold FLAT for duration_s (capped at max_hold), then
  /// release. Tap mode: press FLAT for tap_press, then release; the base runs
  /// Flat to completion on its own and duration_s is ignored.
  bool flat(uint32_t duration_s);
  /// Hold FLAT for duration_s whatever the base mode (fallback that works in
  /// either mode: in tap mode the first second starts Flat, the rest is held).
  bool flat_hold(uint32_t duration_s);
  /// Switch the base's preset mode: hold the mode key for MODE_SWITCH_MS, then
  /// release. The flag changes only if the hold ran to the end and the base
  /// acknowledged it (light flashing in the status reports).
  bool set_base_mode(bool tap);
  /// Set the flag without sending anything (base already switched).
  void assume_base_mode(bool tap);
  bool tap_mode() const { return this->tap_mode_.load(); }
  /// Overwrite position estimates (0-1; negative = leave that motor) and their
  /// validity. Motors that are running are left alone. Clears flat_pending.
  void set_estimates(const float pos[MOTOR_COUNT], bool valid);
  /// Every motor at 0 and reliable (after HA saw a tap Flat finish).
  void confirm_flat();
  /// Every motor unreliable (after HA detected handset or app use).
  void invalidate_estimates();
  /// Change the length of a running move: deadline = first frame + total_ms
  /// (capped at max_hold); drops the key now if that is already past.
  bool move_retime(const std::string &motor, uint32_t total_ms);
  bool move_retime(Motor motor, uint32_t total_ms);
  /// A tap Flat was sent and HA has not confirmed it yet.
  bool flat_pending();
  /// Diagnostic: hold an arbitrary key word for duration_ms (capped at
  /// max_hold), then release. Used to try base-level combos such as the
  /// press-and-hold / press-and-release mode switches. Marks every estimate
  /// unreliable, since the effect of an arbitrary word is unknown.
  bool hold_key(uint32_t word, uint32_t duration_ms);
  /// Hold the memory key for memory_hold (CU170 boxes in hold-required preset
  /// mode drive toward the stored position only while it is held), then
  /// release. Slot 3 is Snore. Pre-empted by stop, a move or another program.
  bool recall_memory(int slot);
  bool recall_memory(int slot, uint32_t hold_s);
  /// Hold STORE 5 s, then the slot key 2 s, then release. Slot 3 (Snore) is fixed.
  bool store_memory(int slot);
  /// Tap the light key: one hold interval, then the release burst.
  bool light_toggle();
  /// Toggle the light only if the last reported state differs from `on`. If no
  /// state was reported on this link yet, ask the box and decide on its reply.
  bool light_set(bool on);
  /// Last reported light state: 1 on, 0 off, -1 unknown (no report on this link).
  int8_t light_state() const { return this->light_state_; }
  /// Tap one massage key (one hold interval, then the release burst), like the
  /// integration. Controls: toggle, head_up, head_down, foot_up, foot_down, mode.
  bool massage(const std::string &control);
  bool massage(MassageControl control);

  /// Pair during the base's pairing window. Removes a stale local bond first.
  void pair_now();
  /// Remove the local bond for this bed and drop the link.
  void forget_bond();

  bool is_ready() const { return this->link_ready_.load(); }
  uint8_t get_bed_number() const { return this->bed_number_; }

  /// Look up a configured bed by its bed_number (for API actions). nullptr if none.
  static LeggettBed *get(int bed_number);

  /// Position estimate of one motor from the frames actually sent: 0 = down
  /// limit, 1 = up limit. direction: +1 up, -1 down, 0 idle. valid: false after
  /// a recall (the box moved to an unknown stored position) or when not
  /// restored, until a run long enough to reach a limit or a full Flat.
  struct Estimate {
    float position;
    int8_t direction;
    bool valid;
  };
  Estimate get_estimate(Motor m);
  void restore_estimate(Motor m, float position, bool valid);
  bool estimates_valid();
  /// Anything on the wire or queued (keys, programs, release burst).
  bool is_active();

  static bool parse_motor(const std::string &name, Motor *out);
  static bool parse_massage(const std::string &name, MassageControl *out);

 protected:
  // A program is an exclusive key sequence (flat, recall, store, tap, stop key).
  struct Step {
    uint32_t word{0};
    uint32_t duration_us{0};  // held step: stream every tick until the deadline
    uint16_t frames{0};       // burst step: this many frames ...
    uint32_t spacing_us{0};   // ... this far apart
  };
  enum class ProgramKind : uint8_t { NONE, FLAT, RECALL, STORE, TAP, STOP_KEY, MODE };
  struct Program {
    ProgramKind kind{ProgramKind::NONE};
    Step steps[2];
    uint8_t step_count{0};
    bool release_after{true};
    bool tap{false};  // FLAT/RECALL as a tap-mode press (the base finishes on its own)
  };
  struct HeldKey {
    uint32_t key{0};            // 0 = not held
    uint32_t duration_us{0};    // requested hold, counted from its first frame
    int64_t deadline_us{0};     // 0 = not on the wire yet
    int64_t not_before_us{0};   // reversal gap: leave one frame without this motor
    int64_t first_us{0};        // first frame with this key (move_retime)
  };
  struct RunReport {
    uint8_t motor;
    int8_t dir;
    uint32_t ms;
    uint8_t cause;
  };
  static constexpr uint8_t RUN_QUEUE = 16;

  static void timer_cb_(void *arg);
  void tick_();                                     // takes the lock
  void tick_locked_(int64_t now);                   // lock held
  void send_locked_(uint32_t word, int64_t now);    // lock held
  void build_frame_(uint32_t word, uint8_t *buf, size_t *len) const;
  bool start_program_locked_(const Program &p, int64_t now);  // true if motor holds were dropped
  bool run_program_(const Program &p);
  void abort_program_locked_();
  void clear_all_locked_();
  void end_session_locked_(int64_t now);
  void kick_();  // immediate tick + restart the cadence from now
  bool check_can_command_(const char *what);
  bool tap_(uint32_t word, const char *what);
  void request_status_();  // idle zero frames: the CU170 answers with its status
  void light_decide_(bool on);
  void account_locked_(uint32_t word, int64_t now);
  void close_run_locked_(uint8_t m, int64_t end);
  void close_runs_after_loss_locked_(int64_t now);
  bool motor_running_locked_(uint8_t m) const;
  void publish_tap_mode_();
  void store_tap_mode_(bool tap);
  bool active_locked_() const;

  bool is_bonded_() const;
  void on_link_ready_change_();
  void detect_frame_format_();
  void handle_status_notify_(const uint8_t *data, uint16_t len);

  // configuration
  uint8_t bed_number_{1};
  FrameFormat frame_format_{FrameFormat::AUTO};
  uint32_t refresh_ms_{100};
  uint8_t release_frames_{4};
  uint32_t max_hold_ms_{60000};
  bool use_stop_key_{true};
  bool require_encryption_{true};
  uint32_t pairing_window_ms_{180000};
  uint32_t gap_warning_ms_{150};
  bool log_frames_{false};
  uint32_t memory_hold_ms_{40000};
  uint32_t flat_reset_ms_{45000};
  uint32_t travel_up_ms_[MOTOR_COUNT]{};
  uint32_t travel_down_ms_[MOTOR_COUNT]{};
  bool initial_tap_{false};
  uint32_t tap_press_ms_{1000};

  // base mode (flag read by the commands; switch tracked in the main loop)
  std::atomic<bool> tap_mode_{false};
  ESPPreferenceObject mode_pref_;
  std::atomic<bool> mode_switching_{false};  // a mode hold is queued or on the wire
  bool mode_target_tap_{false};
  uint32_t mode_ack_flips_{0};
  int8_t mode_last_light_{-1};
  std::atomic<int8_t> mode_done_{-1};  // set by the timer task when the hold ran to the end
  int8_t tap_published_{-1};

  // link (written in the main loop, read by the timer task)
  std::atomic<bool> link_ready_{false};
  uint16_t write_handle_{0};
  uint16_t status_handle_{0};
  // Diagnostic raw-notification log (only on change).
  uint8_t last_notify_[32]{};
  uint16_t last_notify_len_{0};
  uint32_t notify_repeats_{0};
  uint16_t conn_id_{0};
  esp_gatt_if_t gattc_if_{ESP_GATT_IF_NONE};
  bool plain_frames_{true};
  bool services_found_{false};
  bool encrypted_{false};
  bool encrypting_with_stored_keys_{false};
  uint32_t pair_requested_until_{0};
  bool pair_after_remove_{false};

  // engine state (guarded by lock_)
  std::mutex lock_;
  esp_timer_handle_t timer_{nullptr};
  HeldKey held_[MOTOR_COUNT];
  Program program_;
  uint8_t step_idx_{0};
  int64_t step_deadline_us_{0};  // 0 = step not started
  uint16_t step_frames_sent_{0};
  int64_t step_next_send_us_{0};
  bool program_pending_{false};  // waits for the release burst to finish
  Program pending_program_;
  uint8_t release_left_{0};
  bool release_blocking_{false};  // motors wait for this release (after a stop or an interrupted program)
  int64_t release_next_us_{0};
  bool streaming_{false};         // a non-zero word went out since the last release
  int64_t flat_started_us_{0};

  // position estimates (guarded by lock_)
  float est_pos_[MOTOR_COUNT]{};
  bool est_valid_[MOTOR_COUNT]{};
  int8_t run_dir_[MOTOR_COUNT]{};
  int64_t run_start_us_[MOTOR_COUNT]{};
  bool run_flat_[MOTOR_COUNT]{};  // run driven by a held Flat (not reported)
  uint8_t end_cause_[MOTOR_COUNT]{CAUSE_PREEMPT, CAUSE_PREEMPT, CAUSE_PREEMPT, CAUSE_PREEMPT};
  bool flat_pending_{false};  // tap Flat sent, HA has not confirmed it
  RunReport run_queue_[RUN_QUEUE]{};
  uint8_t run_queue_len_{0};
  uint32_t run_queue_dropped_{0};

  // diagnostics (written by the timer task, published by loop())
  bool session_active_{false};
  int64_t last_frame_us_{0};
  uint32_t session_max_gap_us_{0};
  uint32_t session_late_frames_{0};
  uint32_t session_frames_{0};
  std::atomic<bool> session_done_{false};
  std::atomic<uint32_t> report_max_gap_us_{0};
  std::atomic<uint32_t> report_late_frames_{0};
  std::atomic<uint32_t> report_frames_{0};
  std::atomic<uint32_t> flat_done_ms_{0};  // non-zero: FLAT ran to completion for this long
  std::atomic<uint32_t> write_errors_{0};

  uint32_t last_bond_check_{0};

  // light state from the status notifications (main loop only)
  int8_t light_state_{-1};
  int8_t light_pending_{-1};  // toggle sent, waiting for this state
  uint32_t light_pending_until_{0};
  int8_t light_wanted_{-1};   // light_set waiting for a first report
  uint32_t light_wanted_until_{0};
  int8_t active_published_{-1};
  int8_t valid_published_{-1};
  CallbackManager<void(uint32_t)> flat_complete_callback_;
  CallbackManager<void()> holds_cleared_callback_;
  CallbackManager<void(std::string, std::string, uint32_t, std::string)> run_complete_callback_;

#ifdef USE_SENSOR
  sensor::Sensor *max_gap_sensor_{nullptr};
  sensor::Sensor *late_frames_sensor_{nullptr};
#endif
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *bonded_sensor_{nullptr};
  binary_sensor::BinarySensor *encrypted_sensor_{nullptr};
  binary_sensor::BinarySensor *light_sensor_{nullptr};
  binary_sensor::BinarySensor *alarm_sensor_{nullptr};
  binary_sensor::BinarySensor *sleep_timer_sensor_{nullptr};
  binary_sensor::BinarySensor *active_sensor_{nullptr};
  binary_sensor::BinarySensor *estimates_valid_sensor_{nullptr};
  binary_sensor::BinarySensor *tap_mode_sensor_{nullptr};
#endif

  static std::vector<LeggettBed *> registry_;
};

inline FlatCompleteTrigger::FlatCompleteTrigger(LeggettBed *parent) {
  parent->add_on_flat_complete_callback([this](uint32_t ms) { this->trigger(ms); });
}

inline HoldsClearedTrigger::HoldsClearedTrigger(LeggettBed *parent) {
  parent->add_on_holds_cleared_callback([this]() { this->trigger(); });
}

inline RunCompleteTrigger::RunCompleteTrigger(LeggettBed *parent) {
  parent->add_on_run_complete_callback([this](std::string motor, std::string dir, uint32_t ms, std::string cause) {
    this->trigger(motor, dir, ms, cause);
  });
}

}  // namespace esphome::leggett_bed

#endif  // USE_ESP32
