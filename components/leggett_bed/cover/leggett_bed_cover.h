#pragma once

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/cover/cover.h"
#include "esphome/components/leggett_bed/leggett_bed.h"

#ifdef USE_ESP32

namespace esphome::leggett_bed {

/// Position estimate of one motor. The position comes from the engine, which
/// times every run from the frames it actually sends; this cover only shows it
/// and turns position commands into timed moves.
class LeggettBedCover : public cover::Cover, public Component {
 public:
  void set_parent(LeggettBed *parent) { this->parent_ = parent; }
  void set_motor(Motor motor) { this->motor_ = motor; }
  void set_travel(uint32_t up_ms, uint32_t down_ms) {
    this->up_ms_ = up_ms;
    this->down_ms_ = down_ms;
  }
  void set_endstop_margin(uint32_t ms) { this->margin_ms_ = ms; }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }
  cover::CoverTraits get_traits() override;

 protected:
  void control(const cover::CoverCall &call) override;

  struct Saved {
    float position;
    uint8_t valid;
  } __attribute__((packed));

  LeggettBed *parent_{nullptr};
  Motor motor_{MOTOR_HEAD};
  uint32_t up_ms_{0};
  uint32_t down_ms_{0};
  uint32_t margin_ms_{3000};
  ESPPreferenceObject pref_;
  uint32_t last_poll_{0};
  bool last_valid_{false};
  float saved_position_{-1.0f};
  bool saved_valid_{false};
};

}  // namespace esphome::leggett_bed

#endif  // USE_ESP32
