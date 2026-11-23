#include "dynamics/dynamics.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double kTolerance = 1e-12;
constexpr double kSemigroupTolerance = 1e-11;

struct JsonValue {
  enum class Type { Null, Bool, Number, String, Array, Object };

  using Array = std::vector<JsonValue>;
  using Object = std::map<std::string, JsonValue>;

  Type type = Type::Null;
  bool bool_val = false;
  double number_val = 0.0;
  std::string string_val;
  Array array_val;
  Object object_val;
};

class JsonParser {
 public:
  explicit JsonParser(const std::string& input) : src_(input), pos_(0) {}

  JsonValue parse() {
    skip_ws();
    JsonValue val = parse_value(0);
    skip_ws();
    if (pos_ != src_.size()) {
      throw std::runtime_error("Unexpected trailing characters in JSON");
    }
    return val;
  }

 private:
  static constexpr std::size_t kMaxDepth = 256;

  const std::string& src_;
  std::size_t pos_;

  void skip_ws() {
    while (pos_ < src_.size()) {
      char c = src_[pos_];
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
        ++pos_;
      } else {
        break;
      }
    }
  }

  char peek() const {
    if (pos_ >= src_.size()) {
      throw std::runtime_error("Unexpected end of JSON input");
    }
    return src_[pos_];
  }

  char get() {
    char c = peek();
    ++pos_;
    return c;
  }

  static bool is_digit(char c) noexcept { return c >= '0' && c <= '9'; }

  static int hex_value(char c) noexcept {
    if (c >= '0' && c <= '9') {
      return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
      return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
      return 10 + (c - 'A');
    }
    return -1;
  }

  std::uint32_t parse_hex4() {
    std::uint32_t code = 0;
    for (int i = 0; i < 4; ++i) {
      int digit = hex_value(get());
      if (digit < 0) {
        throw std::runtime_error("Invalid unicode escape in JSON string");
      }
      code = (code << 4) | static_cast<std::uint32_t>(digit);
    }
    return code;
  }

  static void append_utf8(std::string& out, std::uint32_t cp) {
    if (cp <= 0x7Fu) {
      out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FFu) {
      out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
      out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0xFFFFu) {
      out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
      out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
      out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0x10FFFFu) {
      out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
      out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
      out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
      out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else {
      throw std::runtime_error("Unicode codepoint out of range");
    }
  }

  std::string parse_string() {
    if (get() != '"') {
      throw std::runtime_error("Expected opening quote in JSON string");
    }
    std::string out;
    while (true) {
      char c = get();
      if (c == '"') {
        return out;
      }
      if (static_cast<unsigned char>(c) < 0x20u) {
        throw std::runtime_error("Unescaped control character in JSON string");
      }
      if (c == '\\') {
        char esc = get();
        switch (esc) {
          case '"':
            out.push_back('"');
            break;
          case '\\':
            out.push_back('\\');
            break;
          case '/':
            out.push_back('/');
            break;
          case 'b':
            out.push_back('\b');
            break;
          case 'f':
            out.push_back('\f');
            break;
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          case 'u': {
            std::uint32_t cp = parse_hex4();
            if (cp >= 0xD800u && cp <= 0xDBFFu) {
              if (pos_ + 1 < src_.size() && src_[pos_] == '\\' &&
                  src_[pos_ + 1] == 'u') {
                pos_ += 2;
                std::uint32_t low = parse_hex4();
                if (low >= 0xDC00u && low <= 0xDFFFu) {
                  cp = 0x10000u + (((cp - 0xD800u) << 10) | (low - 0xDC00u));
                } else {
                  throw std::runtime_error("Invalid low surrogate in JSON");
                }
              } else {
                throw std::runtime_error("Unpaired high surrogate in JSON");
              }
            }
            append_utf8(out, cp);
            break;
          }
          default:
            throw std::runtime_error("Invalid escape sequence in JSON string");
        }
      } else {
        out.push_back(c);
      }
    }
  }

  JsonValue parse_number() {
    std::size_t start = pos_;
    if (src_[pos_] == '-') {
      ++pos_;
    }
    if (pos_ >= src_.size()) {
      throw std::runtime_error("Incomplete JSON number");
    }
    if (src_[pos_] == '0') {
      ++pos_;
      if (pos_ < src_.size() && is_digit(src_[pos_])) {
        throw std::runtime_error("Leading zero in JSON number");
      }
    } else if (is_digit(src_[pos_])) {
      while (pos_ < src_.size() && is_digit(src_[pos_])) {
        ++pos_;
      }
    } else {
      throw std::runtime_error("Invalid JSON number");
    }

    if (pos_ < src_.size() && src_[pos_] == '.') {
      ++pos_;
      if (pos_ >= src_.size() || !is_digit(src_[pos_])) {
        throw std::runtime_error("Expected digit after decimal point in JSON");
      }
      while (pos_ < src_.size() && is_digit(src_[pos_])) {
        ++pos_;
      }
    }

    if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) {
        ++pos_;
      }
      if (pos_ >= src_.size() || !is_digit(src_[pos_])) {
        throw std::runtime_error("Expected exponent digits in JSON number");
      }
      while (pos_ < src_.size() && is_digit(src_[pos_])) {
        ++pos_;
      }
    }

    std::string token = src_.substr(start, pos_ - start);
    char* end = nullptr;
    double parsed = std::strtod(token.c_str(), &end);
    if (end != token.c_str() + token.size() || !std::isfinite(parsed)) {
      throw std::runtime_error("Failed to parse finite double from JSON");
    }

    JsonValue v;
    v.type = JsonValue::Type::Number;
    v.number_val = parsed;
    return v;
  }

  void expect_literal(const char* lit) {
    std::size_t len = std::strlen(lit);
    if (pos_ + len > src_.size() || src_.compare(pos_, len, lit) != 0) {
      throw std::runtime_error("Invalid JSON literal");
    }
    pos_ += len;
  }

  JsonValue parse_value(std::size_t depth) {
    if (depth > kMaxDepth) {
      throw std::runtime_error("JSON nesting depth exceeded");
    }
    skip_ws();
    char c = peek();
    if (c == '{') {
      return parse_object(depth + 1);
    }
    if (c == '[') {
      return parse_array(depth + 1);
    }
    if (c == '"') {
      JsonValue v;
      v.type = JsonValue::Type::String;
      v.string_val = parse_string();
      return v;
    }
    if (c == 't') {
      expect_literal("true");
      JsonValue v;
      v.type = JsonValue::Type::Bool;
      v.bool_val = true;
      return v;
    }
    if (c == 'f') {
      expect_literal("false");
      JsonValue v;
      v.type = JsonValue::Type::Bool;
      v.bool_val = false;
      return v;
    }
    if (c == 'n') {
      expect_literal("null");
      return JsonValue{};
    }
    if (c == '-' || is_digit(c)) {
      return parse_number();
    }
    throw std::runtime_error("Unexpected token in JSON");
  }

  JsonValue parse_array(std::size_t depth) {
    get();
    JsonValue arr;
    arr.type = JsonValue::Type::Array;
    skip_ws();
    if (peek() == ']') {
      get();
      return arr;
    }
    while (true) {
      arr.array_val.push_back(parse_value(depth));
      skip_ws();
      char next = get();
      if (next == ']') {
        return arr;
      }
      if (next != ',') {
        throw std::runtime_error("Expected ',' or ']' in JSON array");
      }
    }
  }

  JsonValue parse_object(std::size_t depth) {
    get();
    JsonValue obj;
    obj.type = JsonValue::Type::Object;
    skip_ws();
    if (peek() == '}') {
      get();
      return obj;
    }
    while (true) {
      skip_ws();
      std::string key = parse_string();
      skip_ws();
      if (get() != ':') {
        throw std::runtime_error("Expected ':' after key in JSON object");
      }
      JsonValue val = parse_value(depth);
      obj.object_val[std::move(key)] = std::move(val);
      skip_ws();
      char next = get();
      if (next == '}') {
        return obj;
      }
      if (next != ',') {
        throw std::runtime_error("Expected ',' or '}' in JSON object");
      }
    }
  }
};

const JsonValue& require_field(const JsonValue& obj,
                               const std::string& key,
                               const std::string& context) {
  if (obj.type != JsonValue::Type::Object) {
    throw std::runtime_error(context + ": expected JSON object");
  }
  auto it = obj.object_val.find(key);
  if (it == obj.object_val.end()) {
    throw std::runtime_error(context + ": missing key '" + key + "'");
  }
  return it->second;
}

const JsonValue::Array& require_array(const JsonValue& val,
                                      const std::string& context) {
  if (val.type != JsonValue::Type::Array) {
    throw std::runtime_error(context + ": expected JSON array");
  }
  return val.array_val;
}

const JsonValue::Array& require_non_empty_array_field(
    const JsonValue& obj,
    const std::string& key,
    const std::string& context) {
  const JsonValue::Array& arr =
      require_array(require_field(obj, key, context), context + "." + key);
  if (arr.empty()) {
    throw std::runtime_error(context + "." + key + ": array must not be empty");
  }
  return arr;
}

std::string require_string(const JsonValue& obj,
                           const std::string& key,
                           const std::string& context) {
  const JsonValue& val = require_field(obj, key, context);
  if (val.type != JsonValue::Type::String) {
    throw std::runtime_error(context + "." + key + ": expected string");
  }
  return val.string_val;
}

bool require_bool(const JsonValue& obj,
                  const std::string& key,
                  const std::string& context) {
  const JsonValue& val = require_field(obj, key, context);
  if (val.type != JsonValue::Type::Bool) {
    throw std::runtime_error(context + "." + key + ": expected boolean");
  }
  return val.bool_val;
}

double require_number(const JsonValue& obj,
                      const std::string& key,
                      const std::string& context) {
  const JsonValue& val = require_field(obj, key, context);
  if (val.type != JsonValue::Type::Number) {
    throw std::runtime_error(context + "." + key + ": expected number");
  }
  return val.number_val;
}

dynamics::DynamicsDef parse_def(const JsonValue& obj,
                                const std::string& context) {
  return dynamics::DynamicsDef{
      require_number(obj, "frequency", context),
      require_number(obj, "damping", context),
      require_number(obj, "response", context)};
}

dynamics::DynamicsState parse_state(const JsonValue& obj,
                                    const std::string& context) {
  return dynamics::DynamicsState{
      require_number(obj, "value", context),
      require_number(obj, "velocity", context)};
}

dynamics::DynamicsPrecision parse_precision(const JsonValue& obj,
                                            const std::string& context) {
  return dynamics::DynamicsPrecision{
      require_number(obj, "maximum_error", context)};
}

bool is_readable_regular_file(const std::filesystem::path& p) {
  std::error_code ec;
  if (!std::filesystem::is_regular_file(p, ec) || ec) {
    return false;
  }
  std::ifstream in(p, std::ios::binary);
  return in.is_open() && in.good();
}

std::optional<std::filesystem::path> locate_vectors_file() {
#ifdef DYNAMICS_VECTORS_PATH
  {
    std::filesystem::path defined_path(DYNAMICS_VECTORS_PATH);
    if (!defined_path.empty() && is_readable_regular_file(defined_path)) {
      return defined_path;
    }
  }
#endif
  std::error_code ec;
  std::filesystem::path dir = std::filesystem::current_path(ec);
  if (ec) {
    return std::nullopt;
  }
  while (!dir.empty()) {
    std::filesystem::path candidate = dir / "vectors.json";
    if (is_readable_regular_file(candidate)) {
      return candidate;
    }
    std::filesystem::path parent = dir.parent_path();
    if (parent == dir) {
      break;
    }
    dir = parent;
  }
  return std::nullopt;
}

std::string read_text_file(const std::filesystem::path& p) {
  std::ifstream in(p, std::ios::binary);
  if (!in.is_open()) {
    throw std::runtime_error("Failed to open file: " + p.string());
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  if (in.bad()) {
    throw std::runtime_error("Failed while reading file: " + p.string());
  }
  return ss.str();
}

bool approx_equal_within(double actual, double expected, double tol) noexcept {
  return std::isfinite(actual) && std::isfinite(expected) &&
         std::abs(actual - expected) <= tol;
}

bool same_bits(double a, double b) noexcept {
  return std::memcmp(&a, &b, sizeof(double)) == 0;
}

bool same_state_bits(const dynamics::DynamicsState& a,
                     const dynamics::DynamicsState& b) noexcept {
  return same_bits(a.value, b.value) && same_bits(a.velocity, b.velocity);
}

struct Summary {
  std::size_t def_validity = 0;
  std::size_t precision_validity = 0;
  std::size_t kick = 0;
  std::size_t step = 0;
  std::size_t try_stop = 0;
  std::size_t trajectories = 0;
  std::size_t trajectory_steps = 0;
  std::size_t semigroup_checks = 0;
  std::size_t edge_checks = 0;
  std::size_t failures = 0;
};

void fail_case(Summary& summary,
               const std::string& label,
               const std::string& detail) {
  ++summary.failures;
  std::cerr << "FAIL [" << label << "]: " << detail << "\n";
}

void check_state_within(Summary& summary,
                        const std::string& label,
                        const dynamics::DynamicsState& actual,
                        const dynamics::DynamicsState& expected,
                        double tol) {
  if (!approx_equal_within(actual.value, expected.value, tol) ||
      !approx_equal_within(actual.velocity, expected.velocity, tol)) {
    std::ostringstream oss;
    oss << std::setprecision(17)
        << "actual=(" << actual.value << ", " << actual.velocity
        << "), expected=(" << expected.value << ", " << expected.velocity << ")";
    fail_case(summary, label, oss.str());
  }
}

void check_state_approx(Summary& summary,
                        const std::string& label,
                        const dynamics::DynamicsState& actual,
                        const dynamics::DynamicsState& expected) {
  check_state_within(summary, label, actual, expected, kTolerance);
}

void run_def_validity_cases(const JsonValue& root, Summary& summary) {
  const auto& cases =
      require_non_empty_array_field(root, "def_validity_cases", "root");
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const std::string ctx = "def_validity_cases[" + std::to_string(i) + "]";
    const std::string name = require_string(cases[i], "name", ctx);
    const auto def = parse_def(require_field(cases[i], "def", ctx), ctx + ".def");
    const bool expected_valid = require_bool(cases[i], "expected_valid", ctx);
    const bool actual_valid = def.is_valid();
    ++summary.def_validity;
    if (actual_valid != expected_valid) {
      fail_case(summary,
                "def_validity/" + name,
                std::string("actual=") + (actual_valid ? "true" : "false") +
                    ", expected=" + (expected_valid ? "true" : "false"));
    }
  }
}

void run_precision_validity_cases(const JsonValue& root, Summary& summary) {
  const auto& cases =
      require_non_empty_array_field(root, "precision_validity_cases", "root");
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const std::string ctx =
        "precision_validity_cases[" + std::to_string(i) + "]";
    const std::string name = require_string(cases[i], "name", ctx);
    const auto precision = parse_precision(
        require_field(cases[i], "precision", ctx), ctx + ".precision");
    const bool expected_valid = require_bool(cases[i], "expected_valid", ctx);
    const bool actual_valid = precision.is_valid();
    ++summary.precision_validity;
    if (actual_valid != expected_valid) {
      fail_case(summary,
                "precision_validity/" + name,
                std::string("actual=") + (actual_valid ? "true" : "false") +
                    ", expected=" + (expected_valid ? "true" : "false"));
    }
  }
}

void run_kick_cases(const JsonValue& root, Summary& summary) {
  const auto& cases =
      require_non_empty_array_field(root, "kick_cases", "root");
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const std::string ctx = "kick_cases[" + std::to_string(i) + "]";
    const std::string name = require_string(cases[i], "name", ctx);
    const auto state =
        parse_state(require_field(cases[i], "state", ctx), ctx + ".state");
    const double delta_target = require_number(cases[i], "delta_target", ctx);
    const auto def = parse_def(require_field(cases[i], "def", ctx), ctx + ".def");
    const auto expected =
        parse_state(require_field(cases[i], "expected", ctx), ctx + ".expected");

    const auto actual = dynamics::kick(state, delta_target, def);
    ++summary.kick;
    check_state_approx(summary, "kick/" + name, actual, expected);
  }
}

void run_step_cases(const JsonValue& root, Summary& summary) {
  const auto& cases = require_non_empty_array_field(root, "step_cases", "root");
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const std::string ctx = "step_cases[" + std::to_string(i) + "]";
    const std::string name = require_string(cases[i], "name", ctx);
    const auto input =
        parse_state(require_field(cases[i], "input", ctx), ctx + ".input");
    const auto state =
        parse_state(require_field(cases[i], "state", ctx), ctx + ".state");
    const auto def = parse_def(require_field(cases[i], "def", ctx), ctx + ".def");
    const double dt = require_number(cases[i], "dt", ctx);
    const auto expected =
        parse_state(require_field(cases[i], "expected", ctx), ctx + ".expected");

    const auto actual = dynamics::step(input, state, def, dt);
    ++summary.step;
    check_state_approx(summary, "step/" + name, actual, expected);
  }
}

void run_try_stop_cases(const JsonValue& root, Summary& summary) {
  const auto& cases =
      require_non_empty_array_field(root, "try_stop_cases", "root");
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const std::string ctx = "try_stop_cases[" + std::to_string(i) + "]";
    const std::string name = require_string(cases[i], "name", ctx);
    const auto state =
        parse_state(require_field(cases[i], "state", ctx), ctx + ".state");
    const double target = require_number(cases[i], "target", ctx);
    const auto def = parse_def(require_field(cases[i], "def", ctx), ctx + ".def");
    const auto precision = parse_precision(
        require_field(cases[i], "precision", ctx), ctx + ".precision");
    const bool expected_stopped =
        require_bool(cases[i], "expected_stopped", ctx);
    const auto expected_state = parse_state(
        require_field(cases[i], "expected_state", ctx), ctx + ".expected_state");

    const auto actual = dynamics::try_stop(state, target, def, precision);
    ++summary.try_stop;
    if (actual.stopped != expected_stopped) {
      fail_case(summary,
                "try_stop/" + name,
                std::string("stopped actual=") +
                    (actual.stopped ? "true" : "false") + ", expected=" +
                    (expected_stopped ? "true" : "false"));
    }
    check_state_approx(
        summary, "try_stop/" + name + ".state", actual.state, expected_state);
  }
}

void run_trajectory_cases(const JsonValue& root, Summary& summary) {
  const auto& cases =
      require_non_empty_array_field(root, "trajectory_cases", "root");
  for (std::size_t i = 0; i < cases.size(); ++i) {
    const std::string ctx = "trajectory_cases[" + std::to_string(i) + "]";
    const std::string name = require_string(cases[i], "name", ctx);
    const auto def = parse_def(require_field(cases[i], "def", ctx), ctx + ".def");
    dynamics::DynamicsState state = parse_state(
        require_field(cases[i], "initial_state", ctx), ctx + ".initial_state");
    const auto precision = parse_precision(
        require_field(cases[i], "precision", ctx), ctx + ".precision");
    const double stop_target = require_number(cases[i], "stop_target", ctx);
    const auto& steps = require_non_empty_array_field(cases[i], "steps", ctx);
    const bool expected_final_stopped =
        require_bool(cases[i], "expected_final_stopped", ctx);
    const auto expected_final_state =
        parse_state(require_field(cases[i], "expected_final_state", ctx),
                    ctx + ".expected_final_state");

    ++summary.trajectories;
    for (std::size_t s = 0; s < steps.size(); ++s) {
      const std::string sctx = ctx + ".steps[" + std::to_string(s) + "]";
      const double delta_target =
          require_number(steps[s], "delta_target", sctx);
      const auto input =
          parse_state(require_field(steps[s], "input", sctx), sctx + ".input");
      const double dt = require_number(steps[s], "dt", sctx);
      const auto expected_after_kick = parse_state(
          require_field(steps[s], "expected_after_kick", sctx),
          sctx + ".expected_after_kick");
      const auto expected_state = parse_state(
          require_field(steps[s], "expected_state", sctx),
          sctx + ".expected_state");
      const bool expected_stopped =
          require_bool(steps[s], "expected_stopped", sctx);

      const std::string label =
          "trajectory/" + name + "/step_" + std::to_string(s);

      state = dynamics::kick(state, delta_target, def);
      check_state_approx(summary, label + ".kick", state, expected_after_kick);

      state = dynamics::step(input, state, def, dt);
      const auto stop_res =
          dynamics::try_stop(state, stop_target, def, precision);
      ++summary.trajectory_steps;

      check_state_approx(summary, label + ".state", state, expected_state);
      if (stop_res.stopped != expected_stopped) {
        fail_case(summary,
                  label + ".stopped",
                  std::string("actual=") +
                      (stop_res.stopped ? "true" : "false") + ", expected=" +
                      (expected_stopped ? "true" : "false"));
      }
    }

    const auto final_res =
        dynamics::try_stop(state, stop_target, def, precision);
    if (final_res.stopped != expected_final_stopped) {
      fail_case(summary,
                "trajectory/" + name + ".final_stopped",
                std::string("actual=") +
                    (final_res.stopped ? "true" : "false") + ", expected=" +
                    (expected_final_stopped ? "true" : "false"));
    }
    check_state_approx(summary,
                       "trajectory/" + name + ".final_state",
                       final_res.state,
                       expected_final_state);
  }
}

void check_edge_bool(Summary& summary,
                     const std::string& label,
                     bool actual,
                     bool expected) {
  ++summary.edge_checks;
  if (actual != expected) {
    fail_case(summary,
              "edge/" + label,
              std::string("actual=") + (actual ? "true" : "false") +
                  ", expected=" + (expected ? "true" : "false"));
  }
}

void check_edge_state_bits(Summary& summary,
                           const std::string& label,
                           const dynamics::DynamicsState& actual,
                           const dynamics::DynamicsState& expected) {
  ++summary.edge_checks;
  if (!same_state_bits(actual, expected)) {
    std::ostringstream oss;
    oss << std::setprecision(17)
        << "bit-identity mismatch: actual=(" << actual.value << ", "
        << actual.velocity << "), expected=(" << expected.value << ", "
        << expected.velocity << ")";
    fail_case(summary, "edge/" + label, oss.str());
  }
}

void check_edge_try_stop_bits(Summary& summary,
                              const std::string& label,
                              const dynamics::TryStopResult& actual,
                              bool expected_stopped,
                              const dynamics::DynamicsState& expected_state) {
  ++summary.edge_checks;
  if (actual.stopped != expected_stopped ||
      !same_state_bits(actual.state, expected_state)) {
    std::ostringstream oss;
    oss << std::setprecision(17)
        << "actual=(stopped=" << (actual.stopped ? "true" : "false")
        << ", state=(" << actual.state.value << ", " << actual.state.velocity
        << ")), expected=(stopped=" << (expected_stopped ? "true" : "false")
        << ", state=(" << expected_state.value << ", "
        << expected_state.velocity << "))";
    fail_case(summary, "edge/" + label, oss.str());
  }
}

void run_edge_cases(Summary& summary) {
  const double kNaN = std::numeric_limits<double>::quiet_NaN();
  const double kInf = std::numeric_limits<double>::infinity();
  const double kNegInf = -std::numeric_limits<double>::infinity();
  const double kPosZero = 0.0;
  const double kNegZero = -0.0;

  ++summary.edge_checks;
  if (same_bits(kPosZero, kNegZero)) {
    fail_case(summary, "edge/signed_zero_representation", "+0.0 == -0.0 bits");
  }

  const double non_finite[3] = {kNaN, kInf, kNegInf};
  const char* nf_names[3] = {"nan", "inf", "neg_inf"};

  for (std::size_t i = 0; i < 3; ++i) {
    const double bad = non_finite[i];
    const std::string tag = nf_names[i];
    check_edge_bool(summary,
                    "def_valid_freq_" + tag,
                    dynamics::DynamicsDef{bad, 0.5, 0.0}.is_valid(),
                    false);
    check_edge_bool(summary,
                    "def_valid_damp_" + tag,
                    dynamics::DynamicsDef{2.0, bad, 0.0}.is_valid(),
                    false);
    check_edge_bool(summary,
                    "def_valid_resp_" + tag,
                    dynamics::DynamicsDef{2.0, 0.5, bad}.is_valid(),
                    false);
    check_edge_bool(summary,
                    "precision_valid_" + tag,
                    dynamics::DynamicsPrecision{bad}.is_valid(),
                    false);
  }

  check_edge_bool(summary,
                  "def_valid_neg_zero_freq",
                  dynamics::DynamicsDef{kNegZero, 0.5, 1.0}.is_valid(),
                  true);
  check_edge_bool(summary,
                  "def_valid_neg_zero_damp",
                  dynamics::DynamicsDef{2.0, kNegZero, 1.0}.is_valid(),
                  true);
  check_edge_bool(summary,
                  "def_valid_neg_zero_resp",
                  dynamics::DynamicsDef{2.0, 0.5, kNegZero}.is_valid(),
                  true);
  check_edge_bool(summary,
                  "def_valid_all_neg_zero",
                  dynamics::DynamicsDef{kNegZero, kNegZero, kNegZero}.is_valid(),
                  true);
  check_edge_bool(summary,
                  "precision_valid_neg_zero",
                  dynamics::DynamicsPrecision{kNegZero}.is_valid(),
                  false);

  const dynamics::DynamicsDef valid_def{2.0, 0.5, 1.0};
  const dynamics::DynamicsPrecision valid_prec{0.1};
  const dynamics::DynamicsState valid_input{5.0, 1.0};
  const double valid_dt = 0.016;
  const dynamics::DynamicsState probe_states[2] = {
      dynamics::DynamicsState{1.25, -3.5},
      dynamics::DynamicsState{kNegZero, kNegZero}};

  for (std::size_t s = 0; s < 2; ++s) {
    const auto st = probe_states[s];
    const std::string s_tag = s == 0 ? "finite" : "neg_zero";
    for (std::size_t i = 0; i < 3; ++i) {
      const double bad = non_finite[i];
      const std::string tag = s_tag + "_" + nf_names[i];

      check_edge_state_bits(
          summary, "kick_delta_" + tag, dynamics::kick(st, bad, valid_def), st);
      check_edge_state_bits(
          summary,
          "kick_def_freq_" + tag,
          dynamics::kick(st, 2.0, dynamics::DynamicsDef{bad, 0.5, 1.0}),
          st);
      check_edge_state_bits(
          summary,
          "kick_def_damp_" + tag,
          dynamics::kick(st, 2.0, dynamics::DynamicsDef{2.0, bad, 1.0}),
          st);
      check_edge_state_bits(
          summary,
          "kick_def_resp_" + tag,
          dynamics::kick(st, 2.0, dynamics::DynamicsDef{2.0, 0.5, bad}),
          st);

      check_edge_state_bits(
          summary,
          "step_dt_" + tag,
          dynamics::step(valid_input, st, valid_def, bad),
          st);
      check_edge_state_bits(
          summary,
          "step_def_freq_" + tag,
          dynamics::step(
              valid_input, st, dynamics::DynamicsDef{bad, 0.5, 1.0}, valid_dt),
          st);
      check_edge_state_bits(
          summary,
          "step_def_damp_" + tag,
          dynamics::step(
              valid_input, st, dynamics::DynamicsDef{2.0, bad, 1.0}, valid_dt),
          st);
      check_edge_state_bits(
          summary,
          "step_def_resp_" + tag,
          dynamics::step(
              valid_input, st, dynamics::DynamicsDef{2.0, 0.5, bad}, valid_dt),
          st);
      check_edge_state_bits(
          summary,
          "step_input_val_" + tag,
          dynamics::step(
              dynamics::DynamicsState{bad, 1.0}, st, valid_def, valid_dt),
          st);
      check_edge_state_bits(
          summary,
          "step_input_vel_" + tag,
          dynamics::step(
              dynamics::DynamicsState{5.0, bad}, st, valid_def, valid_dt),
          st);

      check_edge_try_stop_bits(
          summary,
          "try_stop_prec_" + tag,
          dynamics::try_stop(
              st, 0.0, valid_def, dynamics::DynamicsPrecision{bad}),
          false,
          st);
      check_edge_try_stop_bits(
          summary,
          "try_stop_def_freq_" + tag,
          dynamics::try_stop(
              st, 0.0, dynamics::DynamicsDef{bad, 0.5, 1.0}, valid_prec),
          false,
          st);
      check_edge_try_stop_bits(
          summary,
          "try_stop_def_damp_" + tag,
          dynamics::try_stop(
              st, 0.0, dynamics::DynamicsDef{2.0, bad, 1.0}, valid_prec),
          false,
          st);
      check_edge_try_stop_bits(
          summary,
          "try_stop_def_resp_" + tag,
          dynamics::try_stop(
              st, 0.0, dynamics::DynamicsDef{2.0, 0.5, bad}, valid_prec),
          false,
          st);
      check_edge_try_stop_bits(
          summary,
          "try_stop_target_" + tag,
          dynamics::try_stop(st, bad, valid_def, valid_prec),
          false,
          st);
    }

    check_edge_state_bits(
        summary,
        "kick_delta_neg_zero_" + s_tag,
        dynamics::kick(st, kNegZero, valid_def),
        st);
    check_edge_state_bits(
        summary,
        "kick_freq_neg_zero_" + s_tag,
        dynamics::kick(st, 2.0, dynamics::DynamicsDef{kNegZero, 0.5, 1.0}),
        st);
    check_edge_state_bits(
        summary,
        "kick_invalid_def_" + s_tag,
        dynamics::kick(st, 2.0, dynamics::DynamicsDef{-1.0, 0.5, 1.0}),
        st);
    check_edge_state_bits(
        summary,
        "step_dt_neg_zero_" + s_tag,
        dynamics::step(valid_input, st, valid_def, kNegZero),
        st);
    check_edge_state_bits(
        summary,
        "step_dt_neg_" + s_tag,
        dynamics::step(valid_input, st, valid_def, -0.016),
        st);
    check_edge_state_bits(
        summary,
        "step_invalid_def_" + s_tag,
        dynamics::step(
            valid_input, st, dynamics::DynamicsDef{2.0, -0.1, 1.0}, valid_dt),
        st);
    check_edge_try_stop_bits(
        summary,
        "try_stop_prec_neg_zero_" + s_tag,
        dynamics::try_stop(
            st, 0.0, valid_def, dynamics::DynamicsPrecision{kNegZero}),
        false,
        st);
  }

  const dynamics::DynamicsState bad_states[8] = {
      {kNaN, 1.5},
      {1.5, kNaN},
      {kInf, -2.0},
      {-2.0, kInf},
      {kNegInf, 0.5},
      {0.5, kNegInf},
      {kNaN, kNegZero},
      {kNegZero, kNegInf}};

  for (std::size_t i = 0; i < 8; ++i) {
    const auto st = bad_states[i];
    const std::string idx = std::to_string(i);
    check_edge_state_bits(
        summary, "kick_nonfinite_state_" + idx, dynamics::kick(st, 2.0, valid_def), st);
    check_edge_state_bits(
        summary,
        "step_nonfinite_state_" + idx,
        dynamics::step(valid_input, st, valid_def, valid_dt),
        st);
    check_edge_try_stop_bits(
        summary,
        "try_stop_nonfinite_state_" + idx,
        dynamics::try_stop(st, 0.0, valid_def, valid_prec),
        false,
        st);
  }

  check_edge_state_bits(
      summary,
      "step_zero_freq_neg_zero_state",
      dynamics::step(dynamics::DynamicsState{10.0, 5.0},
                     dynamics::DynamicsState{kNegZero, kNegZero},
                     dynamics::DynamicsDef{kNegZero, 0.5, 1.0},
                     valid_dt),
      dynamics::DynamicsState{kNegZero, kNegZero});

  check_edge_state_bits(
      summary,
      "step_zero_freq_neg_zero_velocity",
      dynamics::step(dynamics::DynamicsState{10.0, 5.0},
                     dynamics::DynamicsState{1.5, kNegZero},
                     dynamics::DynamicsDef{kNegZero, 0.5, 1.0},
                     0.25),
      dynamics::DynamicsState{1.5, kNegZero});

  check_edge_state_bits(
      summary,
      "step_equilibrium_zero_lag_neg_zero",
      dynamics::step(dynamics::DynamicsState{kNegZero, kNegZero},
                     dynamics::DynamicsState{kNegZero, kNegZero},
                     dynamics::DynamicsDef{2.0, 0.5, 2.0},
                     valid_dt),
      dynamics::DynamicsState{kNegZero, kNegZero});

  check_edge_state_bits(
      summary,
      "step_equilibrium_nonzero_value_neg_zero_velocity",
      dynamics::step(dynamics::DynamicsState{5.0, kNegZero},
                     dynamics::DynamicsState{5.0, kNegZero},
                     valid_def,
                     valid_dt),
      dynamics::DynamicsState{5.0, kNegZero});

  const auto kicked_neg_zero =
      dynamics::kick(dynamics::DynamicsState{kNegZero, 1.0}, 2.0, valid_def);
  ++summary.edge_checks;
  if (!same_bits(kicked_neg_zero.value, kNegZero)) {
    fail_case(summary,
              "edge/kick_preserves_neg_zero_value",
              "value did not preserve -0.0 bit pattern");
  }

  check_edge_try_stop_bits(
      summary,
      "try_stop_exact_neg_zero_target",
      dynamics::try_stop(dynamics::DynamicsState{kPosZero, kNegZero},
                         kNegZero,
                         valid_def,
                         valid_prec),
      true,
      dynamics::DynamicsState{kNegZero, kPosZero});

  check_edge_try_stop_bits(
      summary,
      "try_stop_exact_pos_zero_target_neg_zero_state",
      dynamics::try_stop(dynamics::DynamicsState{kNegZero, kNegZero},
                         kPosZero,
                         valid_def,
                         valid_prec),
      true,
      dynamics::DynamicsState{kPosZero, kPosZero});

  check_edge_try_stop_bits(
      summary,
      "try_stop_zero_freq_snap_neg_zero_target",
      dynamics::try_stop(dynamics::DynamicsState{0.05, kNegZero},
                         kNegZero,
                         dynamics::DynamicsDef{kNegZero, 0.5, 0.0},
                         valid_prec),
      true,
      dynamics::DynamicsState{kNegZero, kPosZero});

  check_edge_try_stop_bits(
      summary,
      "try_stop_zero_freq_miss_preserves_neg_zero_state",
      dynamics::try_stop(dynamics::DynamicsState{kNegZero, kNegZero},
                         1.0,
                         dynamics::DynamicsDef{kNegZero, 0.5, 0.0},
                         valid_prec),
      false,
      dynamics::DynamicsState{kNegZero, kNegZero});

  check_edge_try_stop_bits(
      summary,
      "try_stop_pos_freq_miss_preserves_neg_zero_state",
      dynamics::try_stop(dynamics::DynamicsState{kNegZero, kNegZero},
                         1.0,
                         valid_def,
                         valid_prec),
      false,
      dynamics::DynamicsState{kNegZero, kNegZero});

  check_edge_try_stop_bits(
      summary,
      "try_stop_pos_freq_snap_clears_neg_zero_velocity",
      dynamics::try_stop(dynamics::DynamicsState{0.05, kNegZero},
                         kPosZero,
                         valid_def,
                         valid_prec),
      true,
      dynamics::DynamicsState{kPosZero, kPosZero});
}

void run_semigroup_invariance(Summary& summary) {
  struct SemigroupCase {
    const char* name;
    dynamics::DynamicsDef def;
    dynamics::DynamicsState input;
    dynamics::DynamicsState state;
    double dt;
    std::size_t substeps;
  };

  const SemigroupCase cases[] = {
      {"undamped_ramp", {2.0, 0.0, 1.5}, {1.0, 4.0}, {-2.0, 3.0}, 0.4, 16},
      {"underdamped_step", {2.0, 0.5, 1.0}, {5.0, 0.0}, {-1.0, 2.0}, 0.5, 20},
      {"underdamped_ramp", {2.0, 0.5, 0.5}, {2.0, 3.0}, {0.5, -1.0}, 0.5, 20},
      {"near_critical_underdamped_small", {2.0, 1.0 - 1e-9, 1.0}, {10.0, 0.0}, {0.0, 0.0}, 0.1, 10},
      {"near_critical_underdamped_ramp", {2.0, 1.0 - 1e-9, 1.0}, {3.0, 1.5}, {-2.0, 0.5}, 0.8, 8},
      {"critical_step", {1.5, 1.0, 1.0}, {4.0, 0.0}, {-1.0, 2.0}, 0.5, 10},
      {"critical_ramp", {1.5, 1.0, 1.0}, {4.0, 2.5}, {1.0, 0.5}, 0.5, 10},
      {"near_critical_overdamped_small", {2.0, 1.0 + 1e-9, 1.0}, {10.0, 0.0}, {0.0, 0.0}, 0.1, 10},
      {"near_critical_overdamped_ramp", {2.0, 1.0 + 1e-9, 0.5}, {10.0, 2.0}, {-5.0, 3.0}, 0.8, 8},
      {"overdamped_step", {1.5, 2.0, 0.5}, {-2.0, 0.0}, {1.0, 0.75}, 0.5, 16},
      {"overdamped_ramp", {1.0, 2.0, 1.0}, {-2.0, -1.5}, {1.0, 0.75}, 0.5, 16},
      {"overdamped_thousand_ramp", {1.0, 1000.0, 1.0}, {5.0, 2.0}, {1.0, -1.0}, 5.0, 25},
      {"zero_lag_ramp", {2.0, 0.7, 2.0}, {-3.0, 6.0}, {0.0, 0.0}, 0.6, 12},
      {"predictive_lead_ramp", {2.0, 0.8, 3.0}, {1.0, -4.0}, {2.0, 1.0}, 0.5, 10},
      {"negative_response_ramp", {2.0, 0.7, -1.5}, {2.0, 3.0}, {-1.0, 0.5}, 0.5, 10},
  };

  for (const auto& c : cases) {
    const auto one_shot = dynamics::step(c.input, c.state, c.def, c.dt);
    const double sub_dt = c.dt / static_cast<double>(c.substeps);
    dynamics::DynamicsState cur_state = c.state;
    double cur_val = c.input.value;
    for (std::size_t i = 0; i < c.substeps; ++i) {
      cur_state = dynamics::step(
          dynamics::DynamicsState{cur_val, c.input.velocity},
          cur_state,
          c.def,
          sub_dt);
      cur_val += c.input.velocity * sub_dt;
    }
    ++summary.semigroup_checks;
    check_state_within(summary,
                       std::string("semigroup/") + c.name,
                       cur_state,
                       one_shot,
                       kSemigroupTolerance);
  }
}

}

int main() {
  try {
    const auto vectors_path = locate_vectors_file();
    if (!vectors_path.has_value()) {
      std::cerr << "FAIL: Could not locate vectors.json\n";
      return 1;
    }

    const std::string content = read_text_file(*vectors_path);
    JsonParser parser(content);
    const JsonValue root = parser.parse();
    if (root.type != JsonValue::Type::Object) {
      std::cerr << "FAIL: vectors.json root must be a JSON object\n";
      return 1;
    }

    Summary summary;
    run_def_validity_cases(root, summary);
    run_precision_validity_cases(root, summary);
    run_kick_cases(root, summary);
    run_step_cases(root, summary);
    run_try_stop_cases(root, summary);
    run_trajectory_cases(root, summary);
    run_semigroup_invariance(summary);
    run_edge_cases(summary);

    const std::size_t total_checks = summary.def_validity +
                                     summary.precision_validity +
                                     summary.kick + summary.step +
                                     summary.try_stop +
                                     summary.trajectory_steps +
                                     summary.semigroup_checks +
                                     summary.edge_checks;

    std::cout << "vectors_path=" << vectors_path->string() << "\n"
              << "def_validity_cases=" << summary.def_validity << "\n"
              << "precision_validity_cases=" << summary.precision_validity
              << "\n"
              << "kick_cases=" << summary.kick << "\n"
              << "step_cases=" << summary.step << "\n"
              << "try_stop_cases=" << summary.try_stop << "\n"
              << "trajectory_cases=" << summary.trajectories
              << " (steps=" << summary.trajectory_steps << ")\n"
              << "semigroup_checks=" << summary.semigroup_checks << "\n"
              << "edge_checks=" << summary.edge_checks << "\n"
              << "total_checks=" << total_checks << "\n"
              << "failures=" << summary.failures << "\n";

    return summary.failures == 0 ? 0 : 1;
  } catch (const std::exception& ex) {
    std::cerr << "FAIL: " << ex.what() << "\n";
    return 1;
  }
}
