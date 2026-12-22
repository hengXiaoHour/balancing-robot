// Native-host Preferences shim: a minimal in-memory stand-in for the ESP32
// NVS-backed Preferences class. Values live only for the process lifetime.
// NOTE: getString() returns std::string (the Arduino String class is not
// shimmed) - fine for the control core, which does not use it.
#ifndef PREFERENCES_SHIM_H
#define PREFERENCES_SHIM_H

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <string>

class Preferences {
 public:
  bool begin(const char* name, bool readOnly = false) {
    name_ = name ? name : "";
    readOnly_ = readOnly;
    return true;
  }
  void end() {}

  bool clear() {
    const std::string prefix = name_ + '/';
    for (auto it = store().begin(); it != store().end();) {
      if (it->first.rfind(prefix, 0) == 0) {
        it = store().erase(it);
      } else {
        ++it;
      }
    }
    return true;
  }
  bool remove(const char* key) { return store().erase(fullKey(key)) > 0; }
  bool isKey(const char* key) { return store().count(fullKey(key)) > 0; }

  size_t putFloat(const char* key, float value) { return put(key, std::to_string(value)); }
  float getFloat(const char* key, float defaultValue = NAN) {
    const std::string* v = find(key);
    return v ? std::stof(*v) : defaultValue;
  }

  size_t putInt(const char* key, int32_t value) { return put(key, std::to_string(value)); }
  int32_t getInt(const char* key, int32_t defaultValue = 0) {
    const std::string* v = find(key);
    return v ? static_cast<int32_t>(std::strtol(v->c_str(), nullptr, 10)) : defaultValue;
  }

  size_t putUInt(const char* key, uint32_t value) { return put(key, std::to_string(value)); }
  uint32_t getUInt(const char* key, uint32_t defaultValue = 0) {
    const std::string* v = find(key);
    return v ? static_cast<uint32_t>(std::strtoul(v->c_str(), nullptr, 10)) : defaultValue;
  }

  size_t putBool(const char* key, bool value) { return put(key, value ? "1" : "0"); }
  bool getBool(const char* key, bool defaultValue = false) {
    const std::string* v = find(key);
    return v ? (*v == "1") : defaultValue;
  }

  size_t putString(const char* key, const char* value) { return put(key, value ? value : ""); }
  std::string getString(const char* key, const std::string& defaultValue = std::string()) {
    const std::string* v = find(key);
    return v ? *v : defaultValue;
  }

  size_t putBytes(const char* key, const void* value, size_t len) {
    return put(key, std::string(static_cast<const char*>(value), len));
  }
  size_t getBytesLength(const char* key) {
    const std::string* v = find(key);
    return v ? v->size() : 0;
  }
  size_t getBytes(const char* key, void* buf, size_t maxLen) {
    const std::string* v = find(key);
    if (!v) return 0;
    const size_t n = v->size() < maxLen ? v->size() : maxLen;
    std::char_traits<char>::copy(static_cast<char*>(buf), v->data(), n);
    return n;
  }

 private:
  static std::map<std::string, std::string>& store() {
    static std::map<std::string, std::string> s;
    return s;
  }
  std::string fullKey(const char* key) const { return name_ + '/' + (key ? key : ""); }
  const std::string* find(const char* key) const {
    auto it = store().find(fullKey(key));
    return it == store().end() ? nullptr : &it->second;
  }
  size_t put(const char* key, const std::string& value) {
    if (readOnly_) return 0;
    store()[fullKey(key)] = value;
    return value.size();
  }

  std::string name_;
  bool readOnly_ = false;
};

#endif  // PREFERENCES_SHIM_H
