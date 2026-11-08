#pragma once
#include <functional>
#include <string>
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
namespace esphome {
namespace setup_priority {
static constexpr float AFTER_BLUETOOTH = 700.0f;
}
class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0; }
  void mark_failed() { this->failed_ = true; }
  void set_timeout(const std::string &, uint32_t, std::function<void()> &&f) { this->timeout_ = std::move(f); }
  bool failed_{false};
  std::function<void()> timeout_;
};
}  // namespace esphome
