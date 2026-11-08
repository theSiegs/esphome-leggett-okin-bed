#pragma once
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
namespace esphome {
inline std::string str_lower_case(const std::string &s) {
  std::string r = s;
  std::transform(r.begin(), r.end(), r.begin(), [](unsigned char c) { return std::tolower(c); });
  return r;
}
inline uint32_t encode_uint32(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
  return (uint32_t(a) << 24) | (uint32_t(b) << 16) | (uint32_t(c) << 8) | d;
}
template<typename T> class CallbackManager;
template<typename... Ts> class CallbackManager<void(Ts...)> {
 public:
  void add(std::function<void(Ts...)> &&cb) { this->cbs_.push_back(std::move(cb)); }
  void call(Ts... args) {
    for (auto &cb : this->cbs_)
      cb(args...);
  }

 private:
  std::vector<std::function<void(Ts...)>> cbs_;
};
}  // namespace esphome
