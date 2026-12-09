// Minimal JSON reader (objects, arrays, numbers, strings, true/false/null) for the phone link messages,
// and a tiny writer. Small enough for the ESP32; no exceptions.
#pragma once
#include <string>
#include <vector>

namespace weeder {

struct Json {
  enum Type { NUL, NUM, STR, BOOL, ARR, OBJ } type = NUL;
  double num = 0;
  bool b = false;
  std::string str;
  std::vector<Json> items;            // ARR elements or OBJ values
  std::vector<std::string> keys;      // OBJ keys

  const Json* get(const char* key) const;
  double number(const char* key, double def = 0) const;
  std::string string(const char* key, const char* def = "") const;
  bool boolean(const char* key, bool def = false) const;
  static bool parse(const char* text, Json& out);   // false on malformed input
};

class JsonWriter {
 public:
  JsonWriter& begin() { s_ = "{"; first_ = true; return *this; }
  JsonWriter& key(const char* k);
  JsonWriter& num(const char* k, double v, int decimals = 3);
  JsonWriter& integer(const char* k, long long v);
  JsonWriter& str(const char* k, const char* v);
  JsonWriter& boolean(const char* k, bool v);
  JsonWriter& arr(const char* k, const float* v, int n, int decimals = 3);
  JsonWriter& raw(const char* k, const std::string& json);
  std::string end() { return s_ + "}"; }

 private:
  void sep();
  std::string s_;
  bool first_ = true;
};

std::string fmt_num(double v, int decimals);

}  // namespace weeder
