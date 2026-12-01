#include "leggett_bed.h"

#ifdef USE_ESP32

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cinttypes>
#include <cstring>

namespace esphome::leggett_bed {

static const char *const TAG = "leggett_bed";

// Okin service and characteristics (ha-adjustable-bed const.py).
static const char *const SERVICE_UUID = "62741523-52f9-8864-b1ab-3b3a8d65950b";
static const char *const WRITE_UUID = "62741525-52f9-8864-b1ab-3b3a8d65950b";
static const char *const STATUS_UUID = "62741625-52f9-8864-b1ab-3b3a8d65950b";
// Its presence under the service selects the plain (revision 1) frame.
static constexpr uint16_t REVISION_SELECTOR_UUID16 = 0x1721;

std::vector<LeggettBed *> LeggettBed::registry_;  // NOLINT

static const char *const MOTOR_NAMES[MOTOR_COUNT] = {"head", "feet", "pillow", "lumbar"};
static const char *const MASSAGE_NAMES[MASSAGE_COUNT] = {"toggle",  "head_up",   "head_down",
                                                          "foot_up", "foot_down", "mode"};
static constexpr uint32_t MASSAGE_KEYS[MASSAGE_COUNT] = {
    KEY_MASSAGE_TOGGLE, KEY_MASSAGE_HEAD_UP, KEY_MASSAGE_HEAD_DOWN,
    KEY_MASSAGE_FOOT_UP, KEY_MASSAGE_FOOT_DOWN, KEY_MASSAGE_MODE,
};
static constexpr uint32_t MOTOR_KEYS[MOTOR_COUNT][2] = {
    // {down, up}
    {KEY_HEAD_DOWN, KEY_HEAD_UP},
    {KEY_FEET_DOWN, KEY_FEET_UP},
    {KEY_PILLOW_DOWN, KEY_PILLOW_UP},
    {KEY_LUMBAR_DOWN, KEY_LUMBAR_UP},
};

// ---------------------------------------------------------------------------
// lifecycle
// ---------------------------------------------------------------------------

static const char *const CAUSE_NAMES[CAUSE_COUNT] = {"deadline", "stop_motor", "stop", "preempt", "link"};

void LeggettBed::setup() {
  registry_.push_back(this);
  // Base mode: the stored value wins over the configured initial value.
  this->mode_pref_ = global_preferences->make_preference<uint8_t>(0x4C424D00UL + this->bed_number_);
  uint8_t stored = 0xFF;
  bool tap = this->initial_tap_;
  if (this->mode_pref_.load(&stored) && stored <= 1)
    tap = stored == 1;
  this->tap_mode_.store(tap);
  ESP_LOGI(TAG, "[bed %u] Base mode: %s (%s)", this->bed_number_, tap ? "tap" : "hold",
           stored <= 1 ? "stored" : "configured");
  this->publish_tap_mode_();
  esp_timer_create_args_t args{};
  args.callback = &LeggettBed::timer_cb_;
  args.arg = this;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "leggett_bed";
  args.skip_unhandled_events = true;  // never burst-fire to "catch up" after a stall
  if (esp_timer_create(&args, &this->timer_) != ESP_OK ||
      esp_timer_start_periodic(this->timer_, uint64_t(this->refresh_ms_) * 1000) != ESP_OK) {
    ESP_LOGE(TAG, "[bed %u] Could not start the frame timer", this->bed_number_);
    this->mark_failed();
    return;
  }
#ifdef USE_BINARY_SENSOR
  if (this->encrypted_sensor_ != nullptr)
    this->encrypted_sensor_->publish_initial_state(false);
#endif
}

void LeggettBed::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Leggett bed %u:\n"
                "  Frame format: %s\n"
                "  Refresh interval: %" PRIu32 " ms\n"
                "  Release frames: %u\n"
                "  Max hold: %" PRIu32 " ms\n"
                "  CU170 stop key: %s\n"
                "  Require encryption: %s\n"
                "  Gap warning: %" PRIu32 " ms\n"
                "  Memory hold: %" PRIu32 " ms\n"
                "  Base mode: %s, tap press: %" PRIu32 " ms",
                this->bed_number_,
                this->frame_format_ == FrameFormat::AUTO    ? "auto"
                : this->frame_format_ == FrameFormat::PLAIN ? "plain (revision 1)"
                                                            : "envelope (revision 0)",
                this->refresh_ms_, this->release_frames_, this->max_hold_ms_, YESNO(this->use_stop_key_),
                YESNO(this->require_encryption_), this->gap_warning_ms_, this->memory_hold_ms_,
                this->tap_mode_.load() ? "tap" : "hold", this->tap_press_ms_);
}

void LeggettBed::publish_tap_mode_() {
#ifdef USE_BINARY_SENSOR
  int8_t tap = this->tap_mode_.load() ? 1 : 0;
  if (tap != this->tap_published_ && this->tap_mode_sensor_ != nullptr)
    this->tap_mode_sensor_->publish_state(tap);
  this->tap_published_ = tap;
#endif
}

void LeggettBed::store_tap_mode_(bool tap) {
  this->tap_mode_.store(tap);
  uint8_t v = tap ? 1 : 0;
  this->mode_pref_.save(&v);
  global_preferences->sync();
  this->publish_tap_mode_();
}

void LeggettBed::loop() {
  // Publish what the timer task measured; sensors are only touched here.
  if (this->session_done_.exchange(false)) {
    float gap_ms = this->report_max_gap_us_.load() / 1000.0f;
    uint32_t late = this->report_late_frames_.load();
    ESP_LOGI(TAG, "[bed %u] Stream ended: %" PRIu32 " frames, max gap %.1f ms, %" PRIu32 " gaps over %" PRIu32 " ms",
             this->bed_number_, this->report_frames_.load(), gap_ms, late, this->gap_warning_ms_);
#ifdef USE_SENSOR
    if (this->max_gap_sensor_ != nullptr)
      this->max_gap_sensor_->publish_state(gap_ms);
    if (this->late_frames_sensor_ != nullptr)
      this->late_frames_sensor_->publish_state(late);
#endif
  }
  uint32_t flat_ms = this->flat_done_ms_.exchange(0);
  if (flat_ms != 0) {
    ESP_LOGI(TAG, "[bed %u] Flat completed after %" PRIu32 " ms", this->bed_number_, flat_ms);
    if (flat_ms >= this->flat_reset_ms_) {
      // A Flat this long leaves every motor at its lower limit.
      std::lock_guard<std::mutex> guard(this->lock_);
      for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
        this->est_pos_[m] = 0.0f;
        this->est_valid_[m] = true;
      }
    }
    this->flat_complete_callback_.call(flat_ms);
  }
  // Run reports, queued by the engine under the lock; callbacks outside it.
  RunReport reports[RUN_QUEUE];
  uint8_t n_reports = 0;
  uint32_t dropped_reports = 0;
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    n_reports = this->run_queue_len_;
    for (uint8_t i = 0; i < n_reports; i++)
      reports[i] = this->run_queue_[i];
    this->run_queue_len_ = 0;
    dropped_reports = this->run_queue_dropped_;
    this->run_queue_dropped_ = 0;
  }
  if (dropped_reports != 0)
    ESP_LOGW(TAG, "[bed %u] %" PRIu32 " run report(s) dropped (queue full)", this->bed_number_, dropped_reports);
  for (uint8_t i = 0; i < n_reports; i++) {
    const RunReport &r = reports[i];
    ESP_LOGI(TAG, "[bed %u] Run: %s %s %" PRIu32 " ms (%s)", this->bed_number_, MOTOR_NAMES[r.motor],
             r.dir > 0 ? "up" : "down", r.ms, CAUSE_NAMES[r.cause]);
    this->run_complete_callback_.call(MOTOR_NAMES[r.motor], r.dir > 0 ? "up" : "down", r.ms, CAUSE_NAMES[r.cause]);
  }

  // Base mode switch: the flag changes only after a full hold the base acknowledged.
  int8_t mode_done = this->mode_done_.exchange(-1);
  if (mode_done >= 0) {
    bool tap = mode_done == 1;
    this->mode_switching_.store(false);
    if (this->mode_ack_flips_ >= MODE_ACK_FLIPS || this->status_handle_ == 0) {
      ESP_LOGI(TAG, "[bed %u] Base mode switched to %s (acknowledged: %" PRIu32 " light flashes)", this->bed_number_,
               tap ? "tap" : "hold", this->mode_ack_flips_);
      this->store_tap_mode_(tap);
    } else {
      ESP_LOGW(TAG,
               "[bed %u] Mode hold for %s ran to the end but the base did not acknowledge it (no light flashes); "
               "flag left at %s. Try again, or use assume_base_mode if the base did switch.",
               this->bed_number_, tap ? "tap" : "hold", this->tap_mode_.load() ? "tap" : "hold");
    }
  } else if (this->mode_switching_.load() && !this->is_active()) {
    this->mode_switching_.store(false);
    ESP_LOGW(TAG, "[bed %u] Mode switch to %s interrupted; flag left at %s", this->bed_number_,
             this->mode_target_tap_ ? "tap" : "hold", this->tap_mode_.load() ? "tap" : "hold");
  }

  uint32_t errs = this->write_errors_.exchange(0);
  if (errs != 0)
    ESP_LOGW(TAG, "[bed %u] %" PRIu32 " frame write(s) could not be queued", this->bed_number_, errs);

  uint32_t now = millis();
  if (this->light_pending_ >= 0 && int32_t(now - this->light_pending_until_) > 0) {
    // The last report stays the reference: every write draws a fresh one.
    ESP_LOGW(TAG, "[bed %u] The base did not confirm the light %s within %" PRIu32 " ms; last reported: %s",
             this->bed_number_, this->light_pending_ ? "on" : "off", LIGHT_CONFIRM_MS,
             this->light_state_ < 0 ? "unknown" : this->light_state_ ? "on" : "off");
    this->light_pending_ = -1;
  }
  if (this->light_wanted_ >= 0 && int32_t(now - this->light_wanted_until_) > 0) {
    ESP_LOGW(TAG, "[bed %u] light_set %s: no status report from the base within %" PRIu32 " ms; not switching",
             this->bed_number_, this->light_wanted_ ? "on" : "off", LIGHT_STATUS_WAIT_MS);
    this->light_wanted_ = -1;
  }
#ifdef USE_BINARY_SENSOR
  int8_t active = this->is_active() ? 1 : 0;
  if (active != this->active_published_ && this->active_sensor_ != nullptr)
    this->active_sensor_->publish_state(active);
  this->active_published_ = active;
  int8_t valid = this->estimates_valid() ? 1 : 0;
  if (valid != this->valid_published_ && this->estimates_valid_sensor_ != nullptr)
    this->estimates_valid_sensor_->publish_state(valid);
  this->valid_published_ = valid;
#endif
  if (now - this->last_bond_check_ > 5000) {
    this->last_bond_check_ = now;
#ifdef USE_BINARY_SENSOR
    if (this->bonded_sensor_ != nullptr)
      this->bonded_sensor_->publish_state(this->is_bonded_());
#endif
  }
}

LeggettBed *LeggettBed::get(int bed_number) {
  for (auto *bed : registry_) {
    if (bed->bed_number_ == bed_number)
      return bed;
  }
  ESP_LOGW(TAG, "No bed with bed_number %d", bed_number);
  return nullptr;
}

bool LeggettBed::parse_motor(const std::string &name, Motor *out) {
  std::string n = str_lower_case(name);
  if (n == "back")
    n = "head";
  if (n == "legs" || n == "foot")
    n = "feet";
  if (n == "tilt" || n == "head_tilt")
    n = "pillow";
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    if (n == MOTOR_NAMES[i]) {
      *out = static_cast<Motor>(i);
      return true;
    }
  }
  return false;
}

bool LeggettBed::parse_massage(const std::string &name, MassageControl *out) {
  std::string n = str_lower_case(name);
  for (auto &c : n) {
    if (c == ' ' || c == '-')
      c = '_';
  }
  if (n == "feet_up")
    n = "foot_up";
  if (n == "feet_down")
    n = "foot_down";
  if (n == "wave" || n == "mode_step")
    n = "mode";
  for (uint8_t i = 0; i < MASSAGE_COUNT; i++) {
    if (n == MASSAGE_NAMES[i]) {
      *out = static_cast<MassageControl>(i);
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// BLE link: discovery, encryption, notifications
// ---------------------------------------------------------------------------

bool LeggettBed::is_bonded_() const {
  int num = esp_ble_get_bond_device_num();
  if (num <= 0)
    return false;
  std::vector<esp_ble_bond_dev_t> list(num);
  if (esp_ble_get_bond_device_list(&num, list.data()) != ESP_OK)
    return false;
  for (int i = 0; i < num; i++) {
    if (memcmp(list[i].bd_addr, this->parent_->get_remote_bda(), sizeof(esp_bd_addr_t)) == 0)
      return true;
  }
  return false;
}

void LeggettBed::detect_frame_format_() {
  if (this->frame_format_ != FrameFormat::AUTO) {
    this->plain_frames_ = this->frame_format_ == FrameFormat::PLAIN;
    return;
  }
  auto *selector = this->parent_->get_characteristic(espbt::ESPBTUUID::from_raw(SERVICE_UUID),
                                                     espbt::ESPBTUUID::from_uint16(REVISION_SELECTOR_UUID16));
  this->plain_frames_ = selector != nullptr;
}

void LeggettBed::on_link_ready_change_() {
  bool ready = this->services_found_ && (this->encrypted_ || !this->require_encryption_);
  bool was = this->link_ready_.exchange(ready);
  if (!ready) {
    // A report from an earlier link says nothing about now (integration on_disconnect).
    this->light_state_ = -1;
    this->light_pending_ = -1;
    this->light_wanted_ = -1;
  }
  if (was && !ready) {
    {
      std::lock_guard<std::mutex> guard(this->lock_);
      this->close_runs_after_loss_locked_(esp_timer_get_time());
      this->clear_all_locked_();
      this->end_session_locked_(esp_timer_get_time());
    }
    this->holds_cleared_callback_.call();
  }
  if (ready != was)
    ESP_LOGI(TAG, "[bed %u] %s", this->bed_number_, ready ? "Ready for commands" : "Not ready for commands");
#ifdef USE_BINARY_SENSOR
  if (this->encrypted_sensor_ != nullptr)
    this->encrypted_sensor_->publish_state(this->encrypted_);
  if (this->bonded_sensor_ != nullptr)
    this->bonded_sensor_->publish_state(this->is_bonded_());
#endif
}

void LeggettBed::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                     esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_OPEN_EVT: {
      if (param->open.status == ESP_GATT_OK && this->parent_->check_addr(param->open.remote_bda)) {
        this->encrypted_ = false;
        this->services_found_ = false;
        this->encrypting_with_stored_keys_ = false;
      }
      break;
    }
    case ESP_GATTC_DISCONNECT_EVT: {
      if (!this->parent_->check_addr(param->disconnect.remote_bda))
        break;
      ESP_LOGI(TAG, "[bed %u] Disconnected (reason 0x%02x)", this->bed_number_, param->disconnect.reason);
      this->services_found_ = false;
      this->encrypted_ = false;
      this->on_link_ready_change_();
      break;
    }
    case ESP_GATTC_CLOSE_EVT: {
      if (param->close.conn_id != this->conn_id_)
        break;
      this->services_found_ = false;
      this->encrypted_ = false;
      this->on_link_ready_change_();
      break;
    }
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      if (param->search_cmpl.conn_id != this->parent_->get_conn_id())
        break;
      auto service = espbt::ESPBTUUID::from_raw(SERVICE_UUID);
      auto *write_chr = this->parent_->get_characteristic(service, espbt::ESPBTUUID::from_raw(WRITE_UUID));
      if (write_chr == nullptr) {
        ESP_LOGE(TAG, "[bed %u] Okin write characteristic not found; is this a Leggett Okin base?",
                 this->bed_number_);
        this->node_state = espbt::ClientState::ESTABLISHED;
        break;
      }
      auto *status_chr = this->parent_->get_characteristic(service, espbt::ESPBTUUID::from_raw(STATUS_UUID));
      this->detect_frame_format_();
      {
        std::lock_guard<std::mutex> guard(this->lock_);
        this->write_handle_ = write_chr->handle;
        this->status_handle_ = status_chr != nullptr ? status_chr->handle : 0;
        this->conn_id_ = this->parent_->get_conn_id();
        this->gattc_if_ = gattc_if;
      }
      this->services_found_ = true;
      ESP_LOGI(TAG, "[bed %u] Services found: write handle 0x%04x, %s frames", this->bed_number_,
               this->write_handle_, this->plain_frames_ ? "plain (revision 1)" : "envelope (revision 0)");

      // Security. Nothing in ESPHome raises link security after a reconnect,
      // and the write characteristic needs an encrypted link (ATT error 5).
      // With a stored bond, esp_ble_set_encryption() starts LL encryption
      // with the stored LTK: no new pairing, so the base's pairing window is
      // not needed. Without a bond it would start fresh pairing, which the
      // base only accepts in its pairing window, so it waits for "Pair now".
      if (this->is_bonded_()) {
        ESP_LOGI(TAG, "[bed %u] Bonded: encrypting the link with the stored keys", this->bed_number_);
        this->encrypting_with_stored_keys_ = true;
        esp_err_t err = this->parent_->pair();
        if (err != ESP_OK)
          ESP_LOGW(TAG, "[bed %u] esp_ble_set_encryption failed: %d", this->bed_number_, err);
      } else if (millis() < this->pair_requested_until_) {
        ESP_LOGI(TAG, "[bed %u] Not bonded; pairing now as requested", this->bed_number_);
        this->encrypting_with_stored_keys_ = false;
        this->parent_->pair();
      } else {
        ESP_LOGW(TAG,
                 "[bed %u] Not bonded. Power-cycle the base, wait until its light goes off and the blue "
                 "light flashes, then press \"Pair now\".",
                 this->bed_number_);
      }

      if (!this->require_encryption_ && this->status_handle_ != 0) {
        this->parent_->register_for_notify(this->status_handle_);
      } else if (this->status_handle_ == 0) {
        this->node_state = espbt::ClientState::ESTABLISHED;
      }
      // Otherwise keep the GATT cache until the link is encrypted, then
      // register for the status notifications (their CCCD may need encryption).
      this->on_link_ready_change_();
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
      if (param->reg_for_notify.handle == this->status_handle_ && this->status_handle_ != 0) {
        this->node_state = espbt::ClientState::ESTABLISHED;
        // As the app and the integration: idle zero frames after subscribing.
        // The CU170 answers with its live status (light, alarm, sleep timer).
        if (this->link_ready_.load())
          this->request_status_();
      }
      break;
    }
    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.conn_id != this->conn_id_ || param->notify.handle != this->status_handle_)
        break;
      this->handle_status_notify_(param->notify.value, param->notify.value_len);
      break;
    }
    case ESP_GATTC_WRITE_CHAR_EVT: {
      if (param->write.conn_id != this->conn_id_ || param->write.handle != this->write_handle_)
        break;
      if (param->write.status != ESP_GATT_OK)
        ESP_LOGW(TAG, "[bed %u] Frame write failed, GATT status %d%s", this->bed_number_, param->write.status,
                 param->write.status == ESP_GATT_INSUF_AUTHENTICATION || param->write.status == ESP_GATT_INSUF_ENCRYPTION
                     ? " (link not encrypted: bond missing?)"
                     : "");
      break;
    }
    default:
      break;
  }
}

void LeggettBed::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (event != ESP_GAP_BLE_AUTH_CMPL_EVT)
    return;
  if (!this->parent_->check_addr(param->ble_security.auth_cmpl.bd_addr))
    return;
  if (param->ble_security.auth_cmpl.success) {
    ESP_LOGI(TAG, "[bed %u] Link encrypted (%s)", this->bed_number_,
             this->encrypting_with_stored_keys_ ? "stored bond" : "new bond");
    this->encrypted_ = true;
    this->pair_requested_until_ = 0;
    if (this->services_found_ && this->require_encryption_ && this->status_handle_ != 0 &&
        this->node_state != espbt::ClientState::ESTABLISHED) {
      this->parent_->register_for_notify(this->status_handle_);
    }
  } else {
    this->encrypted_ = false;
    ESP_LOGE(TAG, "[bed %u] Encryption failed, reason 0x%02x. %s", this->bed_number_,
             param->ble_security.auth_cmpl.fail_reason,
             this->encrypting_with_stored_keys_
                 ? "The base rejected the stored bond; it may have lost it. Press \"Forget bond\", then pair again "
                   "in the base's pairing window."
                 : "Pairing was refused; is the base in its pairing window (light off, blue light flashing)?");
  }
  this->on_link_ready_change_();
}

void LeggettBed::handle_status_notify_(const uint8_t *data, uint16_t len) {
  // Diagnostic: log the raw notification whenever its bytes change, to learn what the
  // ten trailing bytes carry (e.g. motor or limit state during a move or Flat).
  if (len <= sizeof(this->last_notify_) &&
      (len != this->last_notify_len_ || memcmp(data, this->last_notify_, len) != 0)) {
    char hex[3 * sizeof(this->last_notify_) + 1];
    size_t p = 0;
    for (uint16_t i = 0; i < len; i++)
      p += snprintf(hex + p, sizeof(hex) - p, "%02X%s", data[i], i + 1 < len ? " " : "");
    ESP_LOGD(TAG, "[bed %u] Notify (%u B, %" PRIu32 " same before): %s", this->bed_number_, len,
             this->notify_repeats_, hex);
    memcpy(this->last_notify_, data, len);
    this->last_notify_len_ = len;
    this->notify_repeats_ = 0;
  } else {
    this->notify_repeats_++;
  }
  // CU170 receipt: 09 0B, the status mask twice (big-endian), ten trailing bytes.
  if (len != 20 || data[0] != 0x09 || data[1] != 0x0B || memcmp(data + 2, data + 6, 4) != 0)
    return;
  uint32_t mask = encode_uint32(data[2], data[3], data[4], data[5]);
  ESP_LOGV(TAG, "[bed %u] Status mask 0x%08" PRIx32, this->bed_number_, mask);
  if (this->mode_switching_.load()) {
    // The base acknowledges a mode switch by flashing its light; those reports
    // say nothing about the light itself, so they are only counted.
    int8_t light = (mask & STATUS_LIGHT_MASK) != 0 ? 1 : 0;
    if (this->mode_last_light_ >= 0 && light != this->mode_last_light_)
      this->mode_ack_flips_++;
    this->mode_last_light_ = light;
    return;
  }
  // A toggle's receipt carries the old state, the next notification the new one;
  // both are processed (integration _handle_notification).
  this->light_state_ = (mask & STATUS_LIGHT_MASK) != 0 ? 1 : 0;
  if (this->light_pending_ == this->light_state_)
    this->light_pending_ = -1;
  if (this->light_wanted_ >= 0) {
    bool on = this->light_wanted_ == 1;
    this->light_wanted_ = -1;
    ESP_LOGI(TAG, "[bed %u] light_set %s: the base reports the light %s", this->bed_number_, on ? "on" : "off",
             this->light_state_ ? "on" : "off");
    this->light_decide_(on);
  }
#ifdef USE_BINARY_SENSOR
  if (this->light_sensor_ != nullptr)
    this->light_sensor_->publish_state((mask & STATUS_LIGHT_MASK) != 0);
  if (this->alarm_sensor_ != nullptr)
    this->alarm_sensor_->publish_state((mask & STATUS_ALARM_MASK) != 0);
  if (this->sleep_timer_sensor_ != nullptr)
    this->sleep_timer_sensor_->publish_state((mask & STATUS_SLEEP_TIMER_MASK) != 0);
#endif
}

void LeggettBed::pair_now() {
  this->pair_requested_until_ = millis() + this->pairing_window_ms_;
  bool connected = this->parent_->connected();
  if (this->is_bonded_()) {
    // A stale local bond would make esp_ble_set_encryption() try the old key.
    ESP_LOGI(TAG, "[bed %u] Removing the old local bond before pairing again", this->bed_number_);
    this->encrypted_ = false;
    this->on_link_ready_change_();
    esp_ble_remove_bond_device(this->parent_->get_remote_bda());
    if (connected) {
      // A link encrypted with the old keys cannot be re-paired in place.
      // Drop it if Bluedroid has not already; the reconnect pairs because
      // pair_requested_until_ is set.
      this->set_timeout("pair_after_remove", 1000, [this]() {
        if (this->parent_->connected())
          this->parent_->disconnect();
      });
    }
    return;
  }
  if (connected) {
    ESP_LOGI(TAG, "[bed %u] Pairing on the live link", this->bed_number_);
    this->encrypting_with_stored_keys_ = false;
    esp_err_t err = this->parent_->pair();
    if (err != ESP_OK)
      ESP_LOGW(TAG, "[bed %u] esp_ble_set_encryption failed: %d", this->bed_number_, err);
  } else {
    ESP_LOGI(TAG, "[bed %u] Not connected; will pair on the next connection within %" PRIu32 " s",
             this->bed_number_, this->pairing_window_ms_ / 1000);
  }
}

void LeggettBed::forget_bond() {
  ESP_LOGW(TAG, "[bed %u] Forgetting the local bond", this->bed_number_);
  this->pair_requested_until_ = 0;
  esp_ble_remove_bond_device(this->parent_->get_remote_bda());
  this->encrypted_ = false;
  this->on_link_ready_change_();
  if (this->parent_->connected())
    this->parent_->disconnect();
}

// ---------------------------------------------------------------------------
// commands
// ---------------------------------------------------------------------------

bool LeggettBed::check_can_command_(const char *what) {
  if (this->link_ready_.load())
    return true;
  ESP_LOGW(TAG, "[bed %u] Ignoring %s: %s", this->bed_number_, what,
           !this->parent_->connected()  ? "not connected"
           : !this->services_found_     ? "services not discovered"
                                        : "link not encrypted (bond missing? see \"Pair now\")");
  return false;
}

bool LeggettBed::move(const std::string &motor, bool up, uint32_t duration_ms) {
  Motor m;
  if (!parse_motor(motor, &m)) {
    ESP_LOGW(TAG, "[bed %u] Unknown motor '%s' (head, feet, pillow, lumbar)", this->bed_number_, motor.c_str());
    return false;
  }
  return this->move(m, up, duration_ms);
}

bool LeggettBed::move(Motor motor, bool up, uint32_t duration_ms) {
  if (motor >= MOTOR_COUNT || !this->check_can_command_("move"))
    return false;
  if (duration_ms == 0)
    return false;
  if (duration_ms > this->max_hold_ms_) {
    ESP_LOGW(TAG, "[bed %u] Move of %" PRIu32 " ms capped at %" PRIu32 " ms", this->bed_number_, duration_ms,
             this->max_hold_ms_);
    duration_ms = this->max_hold_ms_;
  }
  ESP_LOGD(TAG, "[bed %u] Move %s %s for %" PRIu32 " ms", this->bed_number_, MOTOR_NAMES[motor], up ? "up" : "down",
           duration_ms);
  uint32_t key = MOTOR_KEYS[motor][up ? 1 : 0];
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    int64_t now = esp_timer_get_time();
    if (this->program_.kind != ProgramKind::NONE)
      this->abort_program_locked_();
    this->program_pending_ = false;
    this->flat_pending_ = false;
    HeldKey &h = this->held_[motor];
    if (h.key == key) {
      h.duration_us = duration_ms * 1000;
      if (h.deadline_us != 0)
        h.deadline_us = now + h.duration_us;  // renew from now
    } else {
      bool reversal = h.key != 0;
      h.key = key;
      h.duration_us = duration_ms * 1000;
      h.deadline_us = 0;
      // Reversing a running motor: one frame without its key first, as a
      // finger moving from one button to the other would produce.
      h.not_before_us = reversal ? now + this->refresh_ms_ * 500 : 0;
    }
  }
  this->kick_();
  return true;
}

void LeggettBed::stop_motor(const std::string &motor) {
  Motor m;
  if (parse_motor(motor, &m))
    this->stop_motor(m);
}

void LeggettBed::stop_motor(Motor motor) {
  if (motor >= MOTOR_COUNT)
    return;
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    if (this->held_[motor].key == 0)
      return;
    this->held_[motor] = HeldKey{};
    // Only an open run has an end to label: a key dropped before its first
    // frame must not leave its cause behind for this motor's next run.
    if (this->run_dir_[motor] != 0)
      this->end_cause_[motor] = CAUSE_STOP_MOTOR;
  }
  ESP_LOGD(TAG, "[bed %u] Stop %s", this->bed_number_, MOTOR_NAMES[motor]);
  this->kick_();
}

void LeggettBed::stop() {
  ESP_LOGI(TAG, "[bed %u] Stop all", this->bed_number_);
  bool ready = this->link_ready_.load();
  // The cause is set in the same critical section that drops the keys, and only
  // for runs that are open: a key that never reached the wire has no run to
  // label, and its cause would otherwise stick to this motor's next run.
  if (!ready) {
    {
      std::lock_guard<std::mutex> guard(this->lock_);
      for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
        if (this->run_dir_[m] != 0)
          this->end_cause_[m] = CAUSE_STOP;
      }
      this->clear_all_locked_();
    }
    // Outside the lock: the callback reaches stop_motor() through the covers.
    this->holds_cleared_callback_.call();
    return;
  }
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    int64_t now = esp_timer_get_time();
    for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
      if (this->run_dir_[m] != 0)
        this->end_cause_[m] = CAUSE_STOP;
    }
    this->clear_all_locked_();
    if (this->use_stop_key_) {
      // CU170 stop interrupts latched recalls and the store sequence (#368).
      this->send_locked_(KEY_CU170_STOP, now);
      this->release_next_us_ = now + int64_t(RELEASE_SPACING_MS) * 1000;
    } else {
      this->release_next_us_ = 0;
    }
    this->release_left_ = this->release_frames_;
    this->release_blocking_ = true;
  }
  this->kick_();
  this->holds_cleared_callback_.call();
}

bool LeggettBed::flat(uint32_t duration_s) {
  if (!this->tap_mode_.load())
    return this->flat_hold(duration_s);
  if (!this->check_can_command_("flat"))
    return false;
  // Tap mode: a short press; the base runs Flat to completion on its own. The
  // press is never longer than tap_press, so it cannot reach a long-press function.
  Program p;
  p.kind = ProgramKind::FLAT;
  p.tap = true;
  p.steps[0].word = KEY_FLAT;
  p.steps[0].duration_us = this->tap_press_ms_ * 1000;
  p.step_count = 1;
  p.release_after = true;
  ESP_LOGI(TAG, "[bed %u] Flat (tap mode: %" PRIu32 " ms press, the base finishes on its own)", this->bed_number_,
           this->tap_press_ms_);
  return this->run_program_(p);
}

bool LeggettBed::flat_hold(uint32_t duration_s) {
  if (!this->check_can_command_("flat"))
    return false;
  uint32_t ms = duration_s * 1000;
  if (ms == 0 || ms > this->max_hold_ms_)
    ms = this->max_hold_ms_;
  Program p;
  p.kind = ProgramKind::FLAT;
  p.steps[0].word = KEY_FLAT;
  p.steps[0].duration_us = ms * 1000;
  p.step_count = 1;
  p.release_after = true;
  ESP_LOGI(TAG, "[bed %u] Flat held for %" PRIu32 " ms", this->bed_number_, ms);
  return this->run_program_(p);
}

bool LeggettBed::set_base_mode(bool tap) {
  if (!this->check_can_command_("set_base_mode"))
    return false;
  Program p;
  p.kind = ProgramKind::MODE;
  p.steps[0].word = tap ? KEY_MODE_TAP : KEY_MODE_HOLD;
  p.steps[0].duration_us = MODE_SWITCH_MS * 1000;
  p.step_count = 1;
  p.release_after = true;
  ESP_LOGI(TAG, "[bed %u] Switching the base to %s mode: key 0x%08" PRIX32 " for %" PRIu32 " ms", this->bed_number_,
           tap ? "tap" : "hold", p.steps[0].word, MODE_SWITCH_MS);
  this->mode_target_tap_ = tap;
  this->mode_ack_flips_ = 0;
  this->mode_last_light_ = -1;
  this->mode_done_.store(-1);
  this->mode_switching_.store(true);
  return this->run_program_(p);
}

void LeggettBed::assume_base_mode(bool tap) {
  ESP_LOGI(TAG, "[bed %u] Base mode flag set to %s (nothing sent)", this->bed_number_, tap ? "tap" : "hold");
  this->store_tap_mode_(tap);
}

bool LeggettBed::motor_running_locked_(uint8_t m) const {
  return this->held_[m].key != 0 || this->run_dir_[m] != 0;
}

void LeggettBed::set_estimates(const float pos[MOTOR_COUNT], bool valid) {
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->flat_pending_ = false;
    for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
      if (pos[m] < 0.0f)
        continue;
      if (this->motor_running_locked_(m)) {
        ESP_LOGW(TAG, "[bed %u] set_estimates: %s is running; left alone", this->bed_number_, MOTOR_NAMES[m]);
        continue;
      }
      this->est_pos_[m] = pos[m] > 1.0f ? 1.0f : pos[m];
      this->est_valid_[m] = valid;
    }
  }
  ESP_LOGI(TAG, "[bed %u] Estimates set: head %.0f, feet %.0f, pillow %.0f, lumbar %.0f (%%, -1 = left), %s",
           this->bed_number_, pos[MOTOR_HEAD] < 0 ? -1.0f : pos[MOTOR_HEAD] * 100,
           pos[MOTOR_FEET] < 0 ? -1.0f : pos[MOTOR_FEET] * 100, pos[MOTOR_PILLOW] < 0 ? -1.0f : pos[MOTOR_PILLOW] * 100,
           pos[MOTOR_LUMBAR] < 0 ? -1.0f : pos[MOTOR_LUMBAR] * 100, valid ? "reliable" : "not reliable");
}

void LeggettBed::confirm_flat() {
  const float zeros[MOTOR_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
  ESP_LOGI(TAG, "[bed %u] Flat confirmed", this->bed_number_);
  this->set_estimates(zeros, true);
}

void LeggettBed::invalidate_estimates() {
  std::lock_guard<std::mutex> guard(this->lock_);
  this->flat_pending_ = false;
  for (uint8_t m = 0; m < MOTOR_COUNT; m++)
    this->est_valid_[m] = false;
  ESP_LOGI(TAG, "[bed %u] Estimates marked unreliable", this->bed_number_);
}

bool LeggettBed::flat_pending() {
  std::lock_guard<std::mutex> guard(this->lock_);
  return this->flat_pending_;
}

bool LeggettBed::move_retime(const std::string &motor, uint32_t total_ms) {
  Motor m;
  if (!parse_motor(motor, &m)) {
    ESP_LOGW(TAG, "[bed %u] move_retime: unknown motor '%s'", this->bed_number_, motor.c_str());
    return false;
  }
  return this->move_retime(m, total_ms);
}

bool LeggettBed::move_retime(Motor motor, uint32_t total_ms) {
  if (motor >= MOTOR_COUNT)
    return false;
  if (total_ms > this->max_hold_ms_)
    total_ms = this->max_hold_ms_;
  bool dropped = false;
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    HeldKey &h = this->held_[motor];
    if (h.key == 0) {
      ESP_LOGD(TAG, "[bed %u] move_retime: %s is not held", this->bed_number_, MOTOR_NAMES[motor]);
      return false;
    }
    int64_t now = esp_timer_get_time();
    h.duration_us = total_ms * 1000;
    if (h.deadline_us != 0) {
      int64_t deadline = h.first_us + int64_t(total_ms) * 1000;
      if (deadline <= now) {
        h = HeldKey{};
        this->end_cause_[motor] = CAUSE_DEADLINE;
        dropped = true;
      } else {
        h.deadline_us = deadline;
      }
    }
  }
  ESP_LOGI(TAG, "[bed %u] Move %s retimed to %" PRIu32 " ms%s", this->bed_number_, MOTOR_NAMES[motor], total_ms,
           dropped ? " (already past: released now)" : "");
  if (dropped)
    this->kick_();
  return true;
}

bool LeggettBed::hold_key(uint32_t word, uint32_t duration_ms) {
  if (word == 0) {
    ESP_LOGW(TAG, "[bed %u] hold_key: word must not be 0", this->bed_number_);
    return false;
  }
  if (!this->check_can_command_("hold_key"))
    return false;
  uint32_t ms = duration_ms;
  if (ms == 0 || ms > this->max_hold_ms_)
    ms = this->max_hold_ms_;
  // Run it as a recall-type program: exclusive, released afterwards, and the
  // estimates become unreliable (the base may move in ways we cannot track).
  Program p;
  p.kind = ProgramKind::RECALL;
  p.steps[0].word = word;
  p.steps[0].duration_us = ms * 1000;
  p.step_count = 1;
  p.release_after = true;
  ESP_LOGI(TAG, "[bed %u] Hold key 0x%08" PRIX32 " for %" PRIu32 " ms", this->bed_number_, word, ms);
  return this->run_program_(p);
}

static uint32_t memory_key(int slot) {
  switch (slot) {
    case 1:
      return KEY_MEMORY_1;
    case 2:
      return KEY_MEMORY_2;
    case 3:
      return KEY_MEMORY_3;
    case 4:
      return KEY_MEMORY_4;
    default:
      return 0;
  }
}

bool LeggettBed::recall_memory(int slot) { return this->recall_memory(slot, this->memory_hold_ms_ / 1000); }

bool LeggettBed::recall_memory(int slot, uint32_t hold_s) {
  uint32_t key = memory_key(slot);
  if (key == 0) {
    ESP_LOGW(TAG, "[bed %u] Invalid memory slot %d (1-4; 3 is Snore)", this->bed_number_, slot);
    return false;
  }
  if (!this->check_can_command_("recall"))
    return false;
  // These CU170 boxes are in hold-required preset mode: they drive toward the
  // stored position only while the memory key keeps arriving, and stop there
  // on their own. So the key is held like Flat, then released.
  uint32_t ms = hold_s * 1000;
  if (ms == 0)
    ms = this->memory_hold_ms_;
  if (ms > this->max_hold_ms_)
    ms = this->max_hold_ms_;
  bool tap = this->tap_mode_.load();
  if (tap)
    ms = this->tap_press_ms_;  // tap mode: a short press runs the preset to completion
  Program p;
  p.kind = ProgramKind::RECALL;
  p.tap = tap;
  p.steps[0].word = key;
  p.steps[0].duration_us = ms * 1000;
  p.step_count = 1;
  p.release_after = true;
  ESP_LOGI(TAG, "[bed %u] Recall memory %d (%s %" PRIu32 " ms)", this->bed_number_, slot, tap ? "tap mode: press" : "hold",
           ms);
  return this->run_program_(p);
}

bool LeggettBed::store_memory(int slot) {
  // Slot 3 is the fixed Snore entry; the integration refuses to program it.
  if (slot != 1 && slot != 2 && slot != 4) {
    ESP_LOGW(TAG, "[bed %u] Memory slot %d cannot be programmed (1, 2 or 4)", this->bed_number_, slot);
    return false;
  }
  if (!this->check_can_command_("store"))
    return false;
  // No program opcode: hold STORE ~5 s to arm, then hold the slot key ~2 s,
  // then the normal release (integration program_memory()).
  Program p;
  p.kind = ProgramKind::STORE;
  p.steps[0].word = KEY_MEMORY_STORE;
  p.steps[0].duration_us = STORE_ARM_MS * 1000;
  p.steps[1].word = memory_key(slot);
  p.steps[1].duration_us = STORE_SLOT_MS * 1000;
  p.step_count = 2;
  p.release_after = true;
  ESP_LOGI(TAG, "[bed %u] Store current position as memory %d", this->bed_number_, slot);
  return this->run_program_(p);
}

bool LeggettBed::tap_(uint32_t word, const char *what) {
  if (!this->check_can_command_(what))
    return false;
  // Light and massage keys are held keys in the app: one write, one 100 ms
  // interval, then the release burst (integration _tap_keycode). Exclusive like
  // every program: held motors are dropped and released first, so a tap is
  // never ORed with a motor key.
  Program p;
  p.kind = ProgramKind::TAP;
  p.steps[0].word = word;
  p.steps[0].duration_us = TAP_HOLD_MS * 1000;
  p.step_count = 1;
  p.release_after = true;
  return this->run_program_(p);
}

bool LeggettBed::light_toggle() {
  // In flight: the toggle already sent decides; otherwise the last report.
  int8_t expected = this->light_pending_ >= 0 ? this->light_pending_ : this->light_state_;
  ESP_LOGI(TAG, "[bed %u] Light toggle (last reported: %s)", this->bed_number_,
           this->light_state_ < 0 ? "unknown" : this->light_state_ ? "on" : "off");
  if (!this->tap_(KEY_LIGHT, "light toggle"))
    return false;
  this->light_wanted_ = -1;
  if (expected >= 0) {
    this->light_pending_ = expected ? 0 : 1;
    this->light_pending_until_ = millis() + LIGHT_CONFIRM_MS;
  }
  return true;
}

bool LeggettBed::light_set(bool on) {
  if (!this->check_can_command_("light set"))
    return false;
  if (this->light_pending_ < 0 && this->light_state_ < 0) {
    // Nothing reported on this link yet: ask, and decide when the report comes.
    ESP_LOGI(TAG, "[bed %u] light_set %s: light state not reported yet; asking the base and waiting up to %" PRIu32
             " ms", this->bed_number_, on ? "on" : "off", LIGHT_STATUS_WAIT_MS);
    this->light_wanted_ = on ? 1 : 0;
    this->light_wanted_until_ = millis() + LIGHT_STATUS_WAIT_MS;
    this->request_status_();
    return true;
  }
  this->light_wanted_ = -1;
  this->light_decide_(on);
  return true;
}

void LeggettBed::light_decide_(bool on) {
  const char *want = on ? "on" : "off";
  if (this->light_pending_ >= 0) {
    // A toggle is in flight; its receipt still carries the old state.
    if ((this->light_pending_ == 1) == on) {
      ESP_LOGI(TAG, "[bed %u] light_set %s: a toggle to %s is already in flight; not toggling again",
               this->bed_number_, want, want);
      return;
    }
    ESP_LOGI(TAG, "[bed %u] light_set %s: the toggle in flight goes the other way; toggling back", this->bed_number_,
             want);
  } else if ((this->light_state_ == 1) == on) {
    ESP_LOGI(TAG, "[bed %u] light_set %s: the base reports it %s already; nothing to do", this->bed_number_, want,
             want);
    return;
  } else {
    ESP_LOGI(TAG, "[bed %u] light_set %s: the base reports it %s; toggling", this->bed_number_, want,
             this->light_state_ ? "on" : "off");
  }
  if (!this->tap_(KEY_LIGHT, "light set"))
    return;
  this->light_pending_ = on ? 1 : 0;
  this->light_pending_until_ = millis() + LIGHT_CONFIRM_MS;
}

bool LeggettBed::massage(const std::string &control) {
  MassageControl c;
  if (!parse_massage(control, &c)) {
    ESP_LOGW(TAG, "[bed %u] Unknown massage control '%s' (toggle, head_up, head_down, foot_up, foot_down, mode)",
             this->bed_number_, control.c_str());
    return false;
  }
  return this->massage(c);
}

bool LeggettBed::massage(MassageControl control) {
  if (control >= MASSAGE_COUNT)
    return false;
  ESP_LOGI(TAG, "[bed %u] Massage %s", this->bed_number_, MASSAGE_NAMES[control]);
  return this->tap_(MASSAGE_KEYS[control], "massage");
}

void LeggettBed::request_status_() {
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    // Only when idle: any frame already on the wire draws a status receipt.
    if (this->active_locked_())
      return;
    this->release_left_ = this->release_frames_;
    this->release_next_us_ = 0;
  }
  this->kick_();
}

// ---------------------------------------------------------------------------
// position estimates: every motor run is timed from the frames actually sent
// ---------------------------------------------------------------------------

void LeggettBed::close_run_locked_(uint8_t m, int64_t end) {
  int8_t dir = this->run_dir_[m];
  if (dir == 0)
    return;
  this->run_dir_[m] = 0;
  uint8_t cause = this->end_cause_[m];
  this->end_cause_[m] = CAUSE_PREEMPT;
  int64_t elapsed_us = end - this->run_start_us_[m];
  if (elapsed_us < 0)
    elapsed_us = 0;
  if (!this->run_flat_[m]) {
    // Report the actual run of a motor key (HA bookkeeping and calibration).
    if (this->run_queue_len_ < RUN_QUEUE) {
      this->run_queue_[this->run_queue_len_++] = RunReport{m, dir, uint32_t(elapsed_us / 1000), cause};
    } else {
      this->run_queue_dropped_++;
    }
  }
  this->run_flat_[m] = false;
  uint32_t travel_ms = dir > 0 ? this->travel_up_ms_[m] : this->travel_down_ms_[m];
  if (travel_ms == 0)
    return;
  if (elapsed_us <= 0)
    return;
  if (elapsed_us >= int64_t(travel_ms) * 1000) {
    // Ran at least a full travel: whatever the start, it is at the limit now.
    this->est_pos_[m] = dir > 0 ? 1.0f : 0.0f;
    this->est_valid_[m] = true;
    return;
  }
  float p = this->est_pos_[m] + dir * float(elapsed_us) / (float(travel_ms) * 1000.0f);
  this->est_pos_[m] = p < 0.0f ? 0.0f : p > 1.0f ? 1.0f : p;
}

void LeggettBed::account_locked_(uint32_t word, int64_t now) {
  // A held Flat (hold-mode program) drives every motor down while it is held.
  // Other programs (tap Flat, recall, store, mode switch, taps, hold_key) are
  // not motor runs of ours: their motion is unknown and handled at program start.
  bool flat = false;
  if (this->program_.kind != ProgramKind::NONE) {
    flat = this->program_.kind == ProgramKind::FLAT && !this->program_.tap && (word & KEY_FLAT) != 0;
    word = 0;
  }
  for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
    int8_t dir = 0;
    if (flat || (word & MOTOR_KEYS[m][0]))
      dir = -1;
    else if (word & MOTOR_KEYS[m][1])
      dir = 1;
    if (dir == this->run_dir_[m])
      continue;
    // The motor stops (or turns) at the first frame without its key.
    this->close_run_locked_(m, now);
    if (dir != 0) {
      this->run_dir_[m] = dir;
      this->run_start_us_[m] = now;
      this->run_flat_[m] = flat;
    }
  }
}

void LeggettBed::close_runs_after_loss_locked_(int64_t now) {
  // No more frames: the box stops each motor its watchdog after the last one.
  int64_t end = this->last_frame_us_ + int64_t(CU170_WATCHDOG_MS) * 1000;
  if (end > now)
    end = now;
  for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
    if (this->run_dir_[m] != 0 && this->end_cause_[m] == CAUSE_PREEMPT)
      this->end_cause_[m] = CAUSE_LINK;
    this->close_run_locked_(m, end);
  }
}

LeggettBed::Estimate LeggettBed::get_estimate(Motor m) {
  Estimate e{0.0f, 0, false};
  if (m >= MOTOR_COUNT)
    return e;
  std::lock_guard<std::mutex> guard(this->lock_);
  e.position = this->est_pos_[m];
  e.valid = this->est_valid_[m];
  e.direction = this->run_dir_[m];
  if (e.direction != 0) {
    uint32_t travel_ms = e.direction > 0 ? this->travel_up_ms_[m] : this->travel_down_ms_[m];
    if (travel_ms != 0) {
      int64_t elapsed_us = esp_timer_get_time() - this->run_start_us_[m];
      float p = e.position + e.direction * float(elapsed_us) / (float(travel_ms) * 1000.0f);
      e.position = p < 0.0f ? 0.0f : p > 1.0f ? 1.0f : p;
    }
  } else if (this->flat_pending_) {
    e.direction = -1;  // a tap Flat is running on the base (cosmetic: the position is not advanced)
  }
  return e;
}

void LeggettBed::restore_estimate(Motor m, float position, bool valid) {
  if (m >= MOTOR_COUNT)
    return;
  std::lock_guard<std::mutex> guard(this->lock_);
  this->est_pos_[m] = position < 0.0f ? 0.0f : position > 1.0f ? 1.0f : position;
  this->est_valid_[m] = valid;
}

bool LeggettBed::estimates_valid() {
  std::lock_guard<std::mutex> guard(this->lock_);
  for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
    if ((this->travel_up_ms_[m] != 0 || this->travel_down_ms_[m] != 0) && !this->est_valid_[m])
      return false;
  }
  return true;
}

bool LeggettBed::active_locked_() const {
  if (this->program_.kind != ProgramKind::NONE || this->program_pending_ || this->streaming_ ||
      this->release_left_ > 0)
    return true;
  for (const auto &h : this->held_) {
    if (h.key != 0)
      return true;
  }
  return false;
}

bool LeggettBed::is_active() {
  std::lock_guard<std::mutex> guard(this->lock_);
  return this->active_locked_();
}

// ---------------------------------------------------------------------------
// engine (runs in the esp_timer task, and from kick_() in the main loop)
// ---------------------------------------------------------------------------

void LeggettBed::timer_cb_(void *arg) { static_cast<LeggettBed *>(arg)->tick_(); }

void LeggettBed::tick_() {
  std::lock_guard<std::mutex> guard(this->lock_);
  this->tick_locked_(esp_timer_get_time());
}

void LeggettBed::kick_() {
  this->tick_();
  if (this->timer_ != nullptr)
    esp_timer_restart(this->timer_, uint64_t(this->refresh_ms_) * 1000);
}

void LeggettBed::clear_all_locked_() {
  for (auto &h : this->held_)
    h = HeldKey{};
  this->program_ = Program{};
  this->program_pending_ = false;
  this->release_left_ = 0;
  this->release_blocking_ = false;
  this->streaming_ = false;
  this->flat_pending_ = false;
}

void LeggettBed::abort_program_locked_() {
  // An interrupted program ends with the release burst (integration:
  // interrupted special commands and holds are released).
  this->program_ = Program{};
  this->program_pending_ = false;
  this->streaming_ = false;
  this->release_left_ = this->release_frames_;
  this->release_blocking_ = true;
  this->release_next_us_ = 0;
}

bool LeggettBed::start_program_locked_(const Program &p, int64_t now) {
  // Programs are exclusive: held motors are dropped, and whatever was on the
  // wire is released before the program's first frame.
  bool dropped = false;
  for (auto &h : this->held_) {
    dropped |= h.key != 0;
    h = HeldKey{};
  }
  if (this->program_.kind != ProgramKind::NONE) {
    this->abort_program_locked_();
  } else if (this->streaming_) {
    this->streaming_ = false;
    this->release_left_ = this->release_frames_;
    this->release_next_us_ = 0;
  }
  if (this->release_left_ > 0)
    this->release_blocking_ = true;
  this->pending_program_ = p;
  this->program_pending_ = true;
  return dropped;
}

bool LeggettBed::run_program_(const Program &p) {
  bool dropped;
  {
    std::lock_guard<std::mutex> guard(this->lock_);
    dropped = this->start_program_locked_(p, esp_timer_get_time());
  }
  this->kick_();
  // Flat, recall and store move motors on their own; position estimates stop here.
  if (dropped || p.kind != ProgramKind::TAP)
    this->holds_cleared_callback_.call();
  return true;
}

void LeggettBed::build_frame_(uint32_t word, uint8_t *buf, size_t *len) const {
  if (this->plain_frames_) {
    // Revision 1: 04 02 <word, big-endian>
    buf[0] = 0x04;
    buf[1] = 0x02;
    buf[2] = word >> 24;
    buf[3] = word >> 16;
    buf[4] = word >> 8;
    buf[5] = word;
    *len = 6;
  } else {
    // Revision 0: E5 FE 16 <word> <inverted low byte of the sum of the earlier bytes>
    buf[0] = 0xE5;
    buf[1] = 0xFE;
    buf[2] = 0x16;
    buf[3] = word >> 24;
    buf[4] = word >> 16;
    buf[5] = word >> 8;
    buf[6] = word;
    uint32_t sum = 0;
    for (int i = 0; i < 7; i++)
      sum += buf[i];
    buf[7] = (~sum) & 0xFF;
    *len = 8;
  }
}

void LeggettBed::send_locked_(uint32_t word, int64_t now) {
  if (!this->link_ready_.load() || this->write_handle_ == 0)
    return;
  uint8_t buf[8];
  size_t len;
  this->build_frame_(word, buf, &len);
  esp_err_t err = esp_ble_gattc_write_char(this->gattc_if_, this->conn_id_, this->write_handle_, len, buf,
                                           ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK)
    this->write_errors_.fetch_add(1);
  this->account_locked_(word, now);

  uint32_t gap_us = 0;
  if (this->session_active_) {
    gap_us = uint32_t(now - this->last_frame_us_);
    if (gap_us > this->session_max_gap_us_)
      this->session_max_gap_us_ = gap_us;
    if (gap_us > this->gap_warning_ms_ * 1000) {
      this->session_late_frames_++;
      ESP_LOGW(TAG, "[bed %u] Frame gap %" PRIu32 " ms (word 0x%08" PRIx32 ")", this->bed_number_, gap_us / 1000,
               word);
    }
  } else {
    this->session_active_ = true;
    this->session_max_gap_us_ = 0;
    this->session_late_frames_ = 0;
    this->session_frames_ = 0;
  }
  this->session_frames_++;
  this->last_frame_us_ = now;
  if (this->log_frames_)
    ESP_LOGD(TAG, "[bed %u] t=%" PRId64 " ms gap=%" PRIu32 " ms word=0x%08" PRIx32 "%s", this->bed_number_,
             now / 1000, gap_us / 1000, word, err != ESP_OK ? " (queue failed)" : "");
}

void LeggettBed::end_session_locked_(int64_t now) {
  if (!this->session_active_)
    return;
  this->session_active_ = false;
  this->report_max_gap_us_.store(this->session_max_gap_us_);
  this->report_late_frames_.store(this->session_late_frames_);
  this->report_frames_.store(this->session_frames_);
  this->session_done_.store(true);
}

void LeggettBed::tick_locked_(int64_t now) {
  if (!this->link_ready_.load()) {
    // No link: nothing can be sent, and the CU170 stops on its own ~217 ms
    // after the last frame. Drop every hold so nothing resumes on reconnect.
    this->close_runs_after_loss_locked_(now);
    this->clear_all_locked_();
    this->end_session_locked_(now);
    return;
  }
  const int64_t slack = int64_t(this->refresh_ms_) * 500;  // half a tick

  // 1. Deadlines are enforced here, on the device, whatever Wi-Fi does.
  for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
    HeldKey &h = this->held_[m];
    if (h.key != 0 && h.deadline_us != 0 && now >= h.deadline_us) {
      h = HeldKey{};
      this->end_cause_[m] = CAUSE_DEADLINE;
    }
  }

  // Up to a few state transitions per tick; exactly one frame at most.
  for (int pass = 0; pass < 4; pass++) {
    // 2. A blocking release (after stop or an interrupted program) goes first.
    if (this->release_left_ > 0 && this->release_blocking_) {
      if (now + slack >= this->release_next_us_) {
        this->send_locked_(0, now);
        this->release_left_--;
        this->release_next_us_ = now + int64_t(RELEASE_SPACING_MS) * 1000;
        if (this->release_left_ == 0) {
          this->release_blocking_ = false;
          if (!this->program_pending_)
            this->end_session_locked_(now);
        }
      }
      return;
    }

    // 3. A program waiting for the release starts now.
    if (this->program_pending_) {
      this->program_ = this->pending_program_;
      this->program_pending_ = false;
      this->step_idx_ = 0;
      this->step_deadline_us_ = 0;
      this->step_frames_sent_ = 0;
      this->step_next_send_us_ = 0;
      this->flat_pending_ = false;
      if (this->program_.kind == ProgramKind::FLAT)
        this->flat_started_us_ = now;
      bool unknown_motion = this->program_.kind == ProgramKind::RECALL || this->program_.kind == ProgramKind::MODE ||
                            (this->program_.kind == ProgramKind::FLAT && this->program_.tap);
      if (unknown_motion) {
        // Recall: the box drives toward a stored position we do not know. Tap
        // Flat: it runs to the bottom on its own, and only HA (plug power) sees
        // when it ends, so the estimates wait for confirm_flat. Mode switch:
        // the effect of the key on the base is not tracked.
        for (uint8_t m = 0; m < MOTOR_COUNT; m++) {
          this->close_run_locked_(m, now);
          this->est_valid_[m] = false;
        }
        if (this->program_.kind == ProgramKind::FLAT)
          this->flat_pending_ = true;
      }
    }

    // 4. Program steps.
    if (this->program_.kind != ProgramKind::NONE) {
      const Step &step = this->program_.steps[this->step_idx_];
      bool step_done;
      if (step.frames > 0) {
        step_done = this->step_frames_sent_ >= step.frames;
      } else {
        if (this->step_deadline_us_ == 0)
          this->step_deadline_us_ = now + step.duration_us;
        step_done = now >= this->step_deadline_us_;
      }
      if (step_done) {
        this->step_idx_++;
        this->step_deadline_us_ = 0;
        this->step_frames_sent_ = 0;
        this->step_next_send_us_ = 0;
        if (this->step_idx_ >= this->program_.step_count) {
          ProgramKind kind = this->program_.kind;
          bool release = this->program_.release_after;
          bool tap = this->program_.tap;
          uint32_t word = this->program_.steps[0].word;
          this->program_ = Program{};
          if (kind == ProgramKind::FLAT && !tap)
            this->flat_done_ms_.store(uint32_t((now - this->flat_started_us_) / 1000));
          if (kind == ProgramKind::MODE)
            this->mode_done_.store(word == KEY_MODE_TAP ? 1 : 0);
          if (release) {
            this->streaming_ = true;  // step 6 sends the release burst
          } else {
            this->streaming_ = false;
            this->end_session_locked_(now);
          }
        }
        continue;  // re-evaluate within this tick
      }
      if (step.frames > 0) {
        if (now + slack >= this->step_next_send_us_) {
          this->send_locked_(step.word, now);
          this->step_frames_sent_++;
          this->step_next_send_us_ = now + step.spacing_us;
        }
      } else {
        this->send_locked_(step.word, now);
      }
      this->streaming_ = true;
      return;
    }

    // 5. Held motors: OR every key into one word (CU170 combines them, #516).
    bool any_held = false;
    uint32_t word = 0;
    for (auto &h : this->held_) {
      if (h.key == 0)
        continue;
      any_held = true;
      if (now < h.not_before_us)
        continue;
      if (h.deadline_us == 0) {
        h.deadline_us = now + h.duration_us;  // timed from its first frame
        h.first_us = now;
      }
      word |= h.key;
    }
    if (any_held) {
      this->send_locked_(word, now);
      this->streaming_ = true;
      this->release_left_ = 0;
      this->release_blocking_ = false;
      return;
    }

    // 6. Every key has ended: start the release burst (exactly N zero frames).
    if (this->streaming_) {
      this->streaming_ = false;
      this->release_left_ = this->release_frames_;
      this->release_next_us_ = 0;
    }
    if (this->release_left_ > 0) {
      if (now + slack >= this->release_next_us_) {
        this->send_locked_(0, now);
        this->release_left_--;
        this->release_next_us_ = now + int64_t(RELEASE_SPACING_MS) * 1000;
        if (this->release_left_ == 0)
          this->end_session_locked_(now);
      }
      return;
    }

    // 7. Idle.
    this->end_session_locked_(now);
    return;
  }
}

}  // namespace esphome::leggett_bed

#endif  // USE_ESP32
