#include "json.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace weeder {
namespace {
struct Parser {
  const char* p;
  int depth = 0;
  void ws() { while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') ++p; }
  bool value(Json& out) {
    ws();
    if (++depth > 16) return false;
    bool ok = false;
    if (*p == '{') ok = object(out);
    else if (*p == '[') ok = array(out);
    else if (*p == '"') { out.type = Json::STR; ok = string(out.str); }
    else if (!std::strncmp(p, "true", 4)) { out.type = Json::BOOL; out.b = true; p += 4; ok = true; }
    else if (!std::strncmp(p, "false", 5)) { out.type = Json::BOOL; out.b = false; p += 5; ok = true; }
    else if (!std::strncmp(p, "null", 4)) { out.type = Json::NUL; p += 4; ok = true; }
    else {
      char* end = nullptr;
      double v = std::strtod(p, &end);
      if (end != p) { out.type = Json::NUM; out.num = v; p = end; ok = true; }
    }
    --depth;
    return ok;
  }
  bool string(std::string& s) {
    if (*p != '"') return false;
    ++p;
    while (*p && *p != '"') {
      if (*p == '\\' && p[1]) { ++p; s += (*p == 'n') ? '\n' : *p; ++p; }
      else s += *p++;
    }
    if (*p != '"') return false;
    ++p;
    return true;
  }
  bool array(Json& out) {
    out.type = Json::ARR; ++p; ws();
    if (*p == ']') { ++p; return true; }
    while (true) {
      out.items.emplace_back();
      if (!value(out.items.back())) return false;
      ws();
      if (*p == ',') { ++p; continue; }
      if (*p == ']') { ++p; return true; }
      return false;
    }
  }
  bool object(Json& out) {
    out.type = Json::OBJ; ++p; ws();
    if (*p == '}') { ++p; return true; }
    while (true) {
      ws();
      std::string k;
      if (!string(k)) return false;
      ws();
      if (*p != ':') return false;
      ++p;
      out.keys.push_back(k);
      out.items.emplace_back();
      if (!value(out.items.back())) return false;
      ws();
      if (*p == ',') { ++p; continue; }
      if (*p == '}') { ++p; return true; }
      return false;
    }
  }
};
}  // namespace

bool Json::parse(const char* text, Json& out) {
  out = Json();
  Parser ps{text};
  if (!ps.value(out)) return false;
  ps.ws();
  return *ps.p == 0;
}

const Json* Json::get(const char* key) const {
  if (type != OBJ) return nullptr;
  for (size_t i = 0; i < keys.size(); ++i)
    if (keys[i] == key) return &items[i];
  return nullptr;
}
double Json::number(const char* key, double def) const {
  const Json* j = get(key);
  return (j && j->type == NUM) ? j->num : def;
}
std::string Json::string(const char* key, const char* def) const {
  const Json* j = get(key);
  return (j && j->type == STR) ? j->str : std::string(def);
}
bool Json::boolean(const char* key, bool def) const {
  const Json* j = get(key);
  return (j && j->type == BOOL) ? j->b : def;
}

std::string fmt_num(double v, int decimals) {
  if (!std::isfinite(v)) return "null";
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.*f", decimals, v);
  return buf;
}
void JsonWriter::sep() { if (!first_) s_ += ","; first_ = false; }
JsonWriter& JsonWriter::key(const char* k) { sep(); s_ += "\""; s_ += k; s_ += "\":"; return *this; }
JsonWriter& JsonWriter::num(const char* k, double v, int d) { key(k); s_ += fmt_num(v, d); return *this; }
JsonWriter& JsonWriter::integer(const char* k, long long v) { key(k); s_ += std::to_string(v); return *this; }
JsonWriter& JsonWriter::str(const char* k, const char* v) { key(k); s_ += "\""; s_ += v; s_ += "\""; return *this; }
JsonWriter& JsonWriter::boolean(const char* k, bool v) { key(k); s_ += v ? "true" : "false"; return *this; }
JsonWriter& JsonWriter::raw(const char* k, const std::string& j) { key(k); s_ += j; return *this; }
JsonWriter& JsonWriter::arr(const char* k, const float* v, int n, int d) {
  key(k); s_ += "[";
  for (int i = 0; i < n; ++i) { if (i) s_ += ","; s_ += fmt_num(v[i], d); }
  s_ += "]";
  return *this;
}

}  // namespace weeder
