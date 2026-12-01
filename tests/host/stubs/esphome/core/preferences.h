#pragma once
// Host stub of ESPHome preferences: a process-wide map keyed by the preference
// type, so a test can "reboot" a bed (new object, same key) and see what it stored.
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>
namespace esphome {
inline std::map<uint32_t, std::vector<uint8_t>> &fake_nvs() {
  static std::map<uint32_t, std::vector<uint8_t>> m;
  return m;
}
class ESPPreferenceObject {
 public:
  ESPPreferenceObject() = default;
  explicit ESPPreferenceObject(uint32_t key) : key_(key), set_(true) {}
  template<typename T> bool save(const T *src) {
    if (!this->set_)
      return false;
    auto *p = reinterpret_cast<const uint8_t *>(src);
    fake_nvs()[this->key_] = std::vector<uint8_t>(p, p + sizeof(T));
    return true;
  }
  template<typename T> bool load(T *dest) {
    if (!this->set_)
      return false;
    auto it = fake_nvs().find(this->key_);
    if (it == fake_nvs().end() || it->second.size() != sizeof(T))
      return false;
    std::memcpy(dest, it->second.data(), sizeof(T));
    return true;
  }

 private:
  uint32_t key_{0};
  bool set_{false};
};
class ESPPreferences {
 public:
  template<typename T> ESPPreferenceObject make_preference(uint32_t type) { return ESPPreferenceObject(type); }
  bool sync() { return true; }
};
inline ESPPreferences *global_preferences = new ESPPreferences();
}  // namespace esphome
