#include "shidou_sdk/json.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

namespace shidou::sdk {
namespace {

[[noreturn]] void fail(const std::string& message, std::size_t offset) {
  throw JsonError("JSON parse error at offset " + std::to_string(offset) + ": " + message);
}

void append_utf8(std::string& out, std::uint32_t codepoint) {
  if (codepoint <= 0x7F) {
    out.push_back(static_cast<char>(codepoint));
  } else if (codepoint <= 0x7FF) {
    out.push_back(static_cast<char>(0xC0 | (codepoint >> 6)));
    out.push_back(static_cast<char>(0x80 | (codepoint & 0x3F)));
  } else if (codepoint <= 0xFFFF) {
    out.push_back(static_cast<char>(0xE0 | (codepoint >> 12)));
    out.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3F)));
    out.push_back(static_cast<char>(0x80 | (codepoint & 0x3F)));
  } else {
    out.push_back(static_cast<char>(0xF0 | (codepoint >> 18)));
    out.push_back(static_cast<char>(0x80 | ((codepoint >> 12) & 0x3F)));
    out.push_back(static_cast<char>(0x80 | ((codepoint >> 6) & 0x3F)));
    out.push_back(static_cast<char>(0x80 | (codepoint & 0x3F)));
  }
}

void append_escaped(std::string& out, std::string_view text) {
  out.push_back('"');
  for (unsigned char ch : text) {
    switch (ch) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (ch < 0x20) {
          char buffer[7];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", static_cast<unsigned>(ch));
          out += buffer;
        } else {
          out.push_back(static_cast<char>(ch));
        }
        break;
    }
  }
  out.push_back('"');
}

std::string format_double(double value) {
  if (!std::isfinite(value)) {
    return "null";
  }
  char buffer[64];
  auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc()) {
    std::ostringstream stream;
    stream.precision(17);
    stream << value;
    return stream.str();
  }
  std::string text(buffer, result.ptr);
  if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
      text.find('E') == std::string::npos) {
    text += ".0";
  }
  return text;
}

void dump_value(const Json& value, std::string& out, int indent, int depth) {
  const auto newline = [&](int level) {
    if (indent <= 0) {
      return;
    }
    out.push_back('\n');
    out.append(static_cast<std::size_t>(indent * level), ' ');
  };
  if (value.is_null()) {
    out += "null";
  } else if (value.is_bool()) {
    out += value.as_bool() ? "true" : "false";
  } else if (value.storage().index() == 2) {
    out += std::to_string(std::get<std::int64_t>(value.storage()));
  } else if (value.storage().index() == 3) {
    out += std::to_string(std::get<std::uint64_t>(value.storage()));
  } else if (value.storage().index() == 4) {
    out += format_double(std::get<double>(value.storage()));
  } else if (value.is_string()) {
    append_escaped(out, value.as_string());
  } else if (value.is_array()) {
    const auto& array = value.as_array();
    if (array.empty()) {
      out += "[]";
      return;
    }
    out.push_back('[');
    for (std::size_t index = 0; index < array.size(); ++index) {
      if (index != 0) {
        out.push_back(',');
      }
      newline(depth + 1);
      dump_value(array[index], out, indent, depth + 1);
    }
    newline(depth);
    out.push_back(']');
  } else {
    const auto& object = value.as_object();
    if (object.empty()) {
      out += "{}";
      return;
    }
    out.push_back('{');
    bool first = true;
    for (const auto& [key, item] : object) {
      if (!first) {
        out.push_back(',');
      }
      first = false;
      newline(depth + 1);
      append_escaped(out, key);
      out += indent > 0 ? ": " : ":";
      dump_value(item, out, indent, depth + 1);
    }
    newline(depth);
    out.push_back('}');
  }
}

class Parser {
 public:
  explicit Parser(std::string_view text) : text_(text) {}

  Json parse() {
    skip_ws();
    Json value = parse_value(0);
    skip_ws();
    if (pos_ != text_.size()) {
      fail("unexpected trailing data", pos_);
    }
    return value;
  }

 private:
  void skip_ws() {
    while (pos_ < text_.size()) {
      char ch = text_[pos_];
      if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') {
        ++pos_;
      } else {
        break;
      }
    }
  }

  char peek() const { return pos_ < text_.size() ? text_[pos_] : '\0'; }

  bool consume(char expected) {
    if (pos_ < text_.size() && text_[pos_] == expected) {
      ++pos_;
      return true;
    }
    return false;
  }

  void expect_literal(std::string_view literal) {
    if (text_.substr(pos_, literal.size()) != literal) {
      fail("invalid literal", pos_);
    }
    pos_ += literal.size();
  }

  Json parse_value(int depth) {
    if (depth > 128) {
      fail("nesting too deep", pos_);
    }
    skip_ws();
    if (pos_ >= text_.size()) {
      fail("unexpected end of input", pos_);
    }
    char ch = text_[pos_];
    switch (ch) {
      case 'n':
        expect_literal("null");
        return Json(nullptr);
      case 't':
        expect_literal("true");
        return Json(true);
      case 'f':
        expect_literal("false");
        return Json(false);
      case '"':
        return Json(parse_string());
      case '[':
        return parse_array(depth);
      case '{':
        return parse_object(depth);
      default:
        if (ch == '-' || (ch >= '0' && ch <= '9')) {
          return parse_number();
        }
        fail("unexpected character", pos_);
    }
  }

  Json parse_array(int depth) {
    ++pos_;  // [
    Json::Array array;
    skip_ws();
    if (consume(']')) {
      return Json(std::move(array));
    }
    while (true) {
      array.push_back(parse_value(depth + 1));
      skip_ws();
      if (consume(']')) {
        break;
      }
      if (!consume(',')) {
        fail("expected ',' or ']'", pos_);
      }
    }
    return Json(std::move(array));
  }

  Json parse_object(int depth) {
    ++pos_;  // {
    Json::Object object;
    skip_ws();
    if (consume('}')) {
      return Json(std::move(object));
    }
    while (true) {
      skip_ws();
      if (peek() != '"') {
        fail("expected object key", pos_);
      }
      std::string key = parse_string();
      skip_ws();
      if (!consume(':')) {
        fail("expected ':'", pos_);
      }
      object[std::move(key)] = parse_value(depth + 1);
      skip_ws();
      if (consume('}')) {
        break;
      }
      if (!consume(',')) {
        fail("expected ',' or '}'", pos_);
      }
    }
    return Json(std::move(object));
  }

  std::uint32_t parse_hex4() {
    if (pos_ + 4 > text_.size()) {
      fail("incomplete \\u escape", pos_);
    }
    std::uint32_t value = 0;
    for (int i = 0; i < 4; ++i) {
      char ch = text_[pos_++];
      value <<= 4;
      if (ch >= '0' && ch <= '9') {
        value |= static_cast<std::uint32_t>(ch - '0');
      } else if (ch >= 'a' && ch <= 'f') {
        value |= static_cast<std::uint32_t>(ch - 'a' + 10);
      } else if (ch >= 'A' && ch <= 'F') {
        value |= static_cast<std::uint32_t>(ch - 'A' + 10);
      } else {
        fail("invalid hex digit in \\u escape", pos_ - 1);
      }
    }
    return value;
  }

  std::string parse_string() {
    ++pos_;  // opening quote
    std::string out;
    while (true) {
      if (pos_ >= text_.size()) {
        fail("unterminated string", pos_);
      }
      unsigned char ch = static_cast<unsigned char>(text_[pos_++]);
      if (ch == '"') {
        return out;
      }
      if (ch < 0x20) {
        fail("unescaped control character in string", pos_ - 1);
      }
      if (ch != '\\') {
        out.push_back(static_cast<char>(ch));
        continue;
      }
      if (pos_ >= text_.size()) {
        fail("unterminated escape", pos_);
      }
      char escape = text_[pos_++];
      switch (escape) {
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
          std::uint32_t codepoint = parse_hex4();
          if (codepoint >= 0xD800 && codepoint <= 0xDBFF) {
            if (pos_ + 2 <= text_.size() && text_[pos_] == '\\' && text_[pos_ + 1] == 'u') {
              pos_ += 2;
              std::uint32_t low = parse_hex4();
              if (low >= 0xDC00 && low <= 0xDFFF) {
                codepoint = 0x10000 + ((codepoint - 0xD800) << 10) + (low - 0xDC00);
              } else {
                fail("invalid surrogate pair", pos_);
              }
            } else {
              fail("missing low surrogate", pos_);
            }
          }
          append_utf8(out, codepoint);
          break;
        }
        default:
          fail("invalid escape sequence", pos_ - 1);
      }
    }
  }

  Json parse_number() {
    const std::size_t start = pos_;
    if (peek() == '-') {
      ++pos_;
    }
    if (pos_ >= text_.size()) {
      fail("incomplete number", pos_);
    }
    if (peek() == '0') {
      ++pos_;
      if (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
        fail("leading zeros are not allowed", pos_);
      }
    } else if (peek() >= '1' && peek() <= '9') {
      while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
        ++pos_;
      }
    } else {
      fail("invalid number", pos_);
    }
    bool is_integer = true;
    if (consume('.')) {
      is_integer = false;
      if (pos_ >= text_.size() || text_[pos_] < '0' || text_[pos_] > '9') {
        fail("expected digits after decimal point", pos_);
      }
      while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
        ++pos_;
      }
    }
    if (pos_ < text_.size() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
      is_integer = false;
      ++pos_;
      if (pos_ < text_.size() && (text_[pos_] == '+' || text_[pos_] == '-')) {
        ++pos_;
      }
      if (pos_ >= text_.size() || text_[pos_] < '0' || text_[pos_] > '9') {
        fail("expected exponent digits", pos_);
      }
      while (pos_ < text_.size() && text_[pos_] >= '0' && text_[pos_] <= '9') {
        ++pos_;
      }
    }
    std::string_view token = text_.substr(start, pos_ - start);
    if (is_integer) {
      if (!token.empty() && token.front() == '-') {
        std::int64_t value = 0;
        auto result = std::from_chars(token.data(), token.data() + token.size(), value);
        if (result.ec == std::errc() && result.ptr == token.data() + token.size()) {
          return Json(value);
        }
      } else {
        std::uint64_t value = 0;
        auto result = std::from_chars(token.data(), token.data() + token.size(), value);
        if (result.ec == std::errc() && result.ptr == token.data() + token.size()) {
          return Json(value);
        }
      }
    }
    double value = 0.0;
    auto result = std::from_chars(token.data(), token.data() + token.size(), value);
    if (result.ec != std::errc() || result.ptr != token.data() + token.size()) {
      fail("invalid number", start);
    }
    return Json(value);
  }

  std::string_view text_;
  std::size_t pos_ = 0;
};

}  // namespace

Json Json::parse(std::string_view text) { return Parser(text).parse(); }

bool Json::as_bool() const {
  if (auto* value = std::get_if<bool>(&value_)) {
    return *value;
  }
  throw JsonError("JSON value is not a bool");
}

double Json::as_double() const {
  if (auto* value = std::get_if<double>(&value_)) {
    return *value;
  }
  if (auto* value = std::get_if<std::int64_t>(&value_)) {
    return static_cast<double>(*value);
  }
  if (auto* value = std::get_if<std::uint64_t>(&value_)) {
    return static_cast<double>(*value);
  }
  throw JsonError("JSON value is not a number");
}

std::int64_t Json::as_int64() const {
  if (auto* value = std::get_if<std::int64_t>(&value_)) {
    return *value;
  }
  if (auto* value = std::get_if<std::uint64_t>(&value_)) {
    if (*value > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      throw JsonError("JSON number does not fit in int64");
    }
    return static_cast<std::int64_t>(*value);
  }
  if (auto* value = std::get_if<double>(&value_)) {
    return static_cast<std::int64_t>(*value);
  }
  throw JsonError("JSON value is not a number");
}

std::uint64_t Json::as_uint64() const {
  if (auto* value = std::get_if<std::uint64_t>(&value_)) {
    return *value;
  }
  if (auto* value = std::get_if<std::int64_t>(&value_)) {
    if (*value < 0) {
      throw JsonError("JSON number is negative");
    }
    return static_cast<std::uint64_t>(*value);
  }
  if (auto* value = std::get_if<double>(&value_)) {
    if (*value < 0.0) {
      throw JsonError("JSON number is negative");
    }
    return static_cast<std::uint64_t>(*value);
  }
  throw JsonError("JSON value is not a number");
}

const std::string& Json::as_string() const {
  if (auto* value = std::get_if<std::string>(&value_)) {
    return *value;
  }
  throw JsonError("JSON value is not a string");
}

std::string Json::as_string_or(const std::string& fallback) const {
  if (auto* value = std::get_if<std::string>(&value_)) {
    return *value;
  }
  return fallback;
}

const Json::Array& Json::as_array() const {
  if (auto* value = std::get_if<Array>(&value_)) {
    return *value;
  }
  throw JsonError("JSON value is not an array");
}

Json::Array& Json::as_array() {
  if (auto* value = std::get_if<Array>(&value_)) {
    return *value;
  }
  throw JsonError("JSON value is not an array");
}

const Json::Object& Json::as_object() const {
  if (auto* value = std::get_if<Object>(&value_)) {
    return *value;
  }
  throw JsonError("JSON value is not an object");
}

Json::Object& Json::as_object() {
  if (auto* value = std::get_if<Object>(&value_)) {
    return *value;
  }
  throw JsonError("JSON value is not an object");
}

bool Json::contains(const std::string& key) const {
  auto* object = std::get_if<Object>(&value_);
  return object != nullptr && object->find(key) != object->end();
}

const Json& Json::at(const std::string& key) const {
  auto* object = std::get_if<Object>(&value_);
  if (object == nullptr) {
    throw JsonError("JSON value is not an object");
  }
  auto it = object->find(key);
  if (it == object->end()) {
    throw JsonError("missing JSON object key: " + key);
  }
  return it->second;
}

Json& Json::operator[](const std::string& key) {
  if (is_null()) {
    value_ = Object{};
  }
  auto* object = std::get_if<Object>(&value_);
  if (object == nullptr) {
    throw JsonError("JSON value is not an object");
  }
  return (*object)[key];
}

const Json& Json::at(std::size_t index) const {
  const auto& array = as_array();
  if (index >= array.size()) {
    throw JsonError("JSON array index out of range");
  }
  return array[index];
}

Json& Json::operator[](std::size_t index) {
  auto& array = as_array();
  if (index >= array.size()) {
    throw JsonError("JSON array index out of range");
  }
  return array[index];
}

void Json::push_back(Json value) {
  if (is_null()) {
    value_ = Array{};
  }
  as_array().push_back(std::move(value));
}

std::size_t Json::size() const {
  if (auto* array = std::get_if<Array>(&value_)) {
    return array->size();
  }
  if (auto* object = std::get_if<Object>(&value_)) {
    return object->size();
  }
  if (auto* text = std::get_if<std::string>(&value_)) {
    return text->size();
  }
  return 0;
}

bool Json::empty() const { return size() == 0; }

std::string Json::dump() const {
  std::string out;
  dump_value(*this, out, 0, 0);
  return out;
}

std::string Json::dump_pretty(int indent) const {
  std::string out;
  dump_value(*this, out, indent, 0);
  return out;
}

static constexpr char kBase64Alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::string base64_encode(const std::string& bytes) {
  std::string out;
  out.reserve(((bytes.size() + 2) / 3) * 4);
  std::size_t index = 0;
  while (index + 2 < bytes.size()) {
    unsigned int triple = (static_cast<unsigned char>(bytes[index]) << 16) |
                          (static_cast<unsigned char>(bytes[index + 1]) << 8) |
                          static_cast<unsigned char>(bytes[index + 2]);
    out.push_back(kBase64Alphabet[(triple >> 18) & 0x3F]);
    out.push_back(kBase64Alphabet[(triple >> 12) & 0x3F]);
    out.push_back(kBase64Alphabet[(triple >> 6) & 0x3F]);
    out.push_back(kBase64Alphabet[triple & 0x3F]);
    index += 3;
  }
  if (index < bytes.size()) {
    unsigned int triple = static_cast<unsigned char>(bytes[index]) << 16;
    if (index + 1 < bytes.size()) {
      triple |= static_cast<unsigned char>(bytes[index + 1]) << 8;
    }
    out.push_back(kBase64Alphabet[(triple >> 18) & 0x3F]);
    out.push_back(kBase64Alphabet[(triple >> 12) & 0x3F]);
    out.push_back(index + 1 < bytes.size() ? kBase64Alphabet[(triple >> 6) & 0x3F] : '=');
    out.push_back('=');
  }
  return out;
}

std::string base64_decode(const std::string& text) {
  auto decode_char = [](char ch) -> int {
    if (ch >= 'A' && ch <= 'Z') return ch - 'A';
    if (ch >= 'a' && ch <= 'z') return ch - 'a' + 26;
    if (ch >= '0' && ch <= '9') return ch - '0' + 52;
    if (ch == '+') return 62;
    if (ch == '/') return 63;
    return -1;
  };
  std::string out;
  int accumulator = 0;
  int bits = 0;
  for (char ch : text) {
    if (ch == '=' || ch == '\n' || ch == '\r' || ch == ' ') {
      continue;
    }
    int value = decode_char(ch);
    if (value < 0) {
      throw JsonError("invalid base64 character");
    }
    accumulator = (accumulator << 6) | value;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back(static_cast<char>((accumulator >> bits) & 0xFF));
    }
  }
  return out;
}

}  // namespace shidou::sdk
