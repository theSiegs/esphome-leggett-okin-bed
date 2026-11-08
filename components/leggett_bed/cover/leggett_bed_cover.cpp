#include "leggett_bed_cover.h"

#ifdef USE_ESP32

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cmath>

namespace esphome::leggett_bed {

static const char *const TAG = "leggett_bed.cover";
static constexpr uint32_t POLL_MS = 250;

using namespace esphome::cover;

void LeggettBedCover::setup() {
  // Own preference (position and validity); the base cover restore holds no validity.
  this->pref_ = this->make_entity_preference<Saved>(0x4C424356UL);
  Saved saved{};
  if (this->pref_.load(&saved) && std::isfinite(saved.position) && saved.position >= 0.0f &&
      saved.position <= 1.0f) {
    this->parent_->restore_estimate(this->motor_, saved.position, saved.valid != 0);
    this->saved_position_ = saved.position;
    this->saved_valid_ = saved.valid != 0;
  } else {
    // Nothing known: shown at 0 and marked not reliable until a full run or Flat.
    this->parent_->restore_estimate(this->motor_, 0.0f, false);
  }
  auto e = this->parent_->get_estimate(this->motor_);
  this->position = e.position;
  this->last_valid_ = e.valid;
  this->current_operation = COVER_OPERATION_IDLE;
  this->publish_state(false);
}

void LeggettBedCover::loop() {
  uint32_t now = millis();
  if (now - this->last_poll_ < POLL_MS)
    return;
  this->last_poll_ = now;
  auto e = this->parent_->get_estimate(this->motor_);
  CoverOperation op = e.direction > 0   ? COVER_OPERATION_OPENING
                      : e.direction < 0 ? COVER_OPERATION_CLOSING
                                        : COVER_OPERATION_IDLE;
  if (std::fabs(e.position - this->position) > 0.001f || op != this->current_operation) {
    this->position = e.position;
    this->current_operation = op;
    this->publish_state(false);
  }
  if (e.valid != this->last_valid_) {
    ESP_LOGI(TAG, "'%s': estimate %s", this->get_name().c_str(), e.valid ? "reliable again" : "no longer reliable");
    this->last_valid_ = e.valid;
  }
  if (op == COVER_OPERATION_IDLE &&
      (std::fabs(e.position - this->saved_position_) > 0.001f || e.valid != this->saved_valid_)) {
    Saved saved{e.position, uint8_t(e.valid ? 1 : 0)};
    this->pref_.save(&saved);
    this->saved_position_ = e.position;
    this->saved_valid_ = e.valid;
  }
}

void LeggettBedCover::dump_config() {
  LOG_COVER("", "Leggett bed estimate cover", this);
  ESP_LOGCONFIG(TAG,
                "  Up: %.1f s, down: %.1f s, endstop margin: %.1f s",
                this->up_ms_ / 1e3f, this->down_ms_ / 1e3f, this->margin_ms_ / 1e3f);
}

CoverTraits LeggettBedCover::get_traits() {
  auto traits = CoverTraits();
  traits.set_supports_stop(true);
  traits.set_supports_position(true);
  traits.set_supports_toggle(false);
  // An estimate: keep both directions available whatever it shows.
  traits.set_is_assumed_state(true);
  return traits;
}

void LeggettBedCover::control(const CoverCall &call) {
  if (call.get_stop()) {
    this->parent_->stop_motor(this->motor_);
    return;
  }
  auto pos = call.get_position();
  if (!pos.has_value())
    return;
  float target = *pos;
  if (target >= COVER_OPEN) {
    // All the way: full travel plus a margin, so it reaches the limit from anywhere.
    this->parent_->move(this->motor_, true, this->up_ms_ + this->margin_ms_);
    return;
  }
  if (target <= COVER_CLOSED) {
    this->parent_->move(this->motor_, false, this->down_ms_ + this->margin_ms_);
    return;
  }
  auto e = this->parent_->get_estimate(this->motor_);
  float delta = target - e.position;
  if (std::fabs(delta) < 0.005f)
    return;
  bool up = delta > 0;
  uint32_t ms = uint32_t(std::fabs(delta) * float(up ? this->up_ms_ : this->down_ms_));
  if (ms < 100)
    ms = 100;
  this->parent_->move(this->motor_, up, ms);
}

}  // namespace esphome::leggett_bed

#endif  // USE_ESP32
