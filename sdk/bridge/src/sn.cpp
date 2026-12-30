#include "shidou_bridge/sn.hpp"

#include <algorithm>
#include <cctype>
#include <string>

namespace shidou::bridge {
namespace {

constexpr std::string_view kAlphabet = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";

int alphabet_index(char c) {
  const std::size_t pos = kAlphabet.find(c);
  return pos == std::string_view::npos ? -1 : static_cast<int>(pos);
}

char check_char_for_body(std::string_view body) {
  if (body.size() != 9 && body.size() != 11) {
    throw SnError("serial body must be 9 (v2) or 11 (v1) characters");
  }
  unsigned int sum = 0;
  for (std::size_t i = 0; i < body.size(); ++i) {
    const int index = alphabet_index(body[i]);
    if (index < 0) {
      throw SnError(std::string("character '") + body[i] +
                    "' is outside the Crockford Base32 alphabet");
    }
    const unsigned int weight = (i % 2 == 0) ? 1U : 3U;
    sum += static_cast<unsigned int>(index) * weight;
  }
  return kAlphabet[sum % 32U];
}

std::string trim_ascii(std::string_view input) {
  std::size_t begin = 0;
  std::size_t end = input.size();
  while (begin < end && std::isspace(static_cast<unsigned char>(input[begin])) != 0) {
    ++begin;
  }
  while (end > begin && std::isspace(static_cast<unsigned char>(input[end - 1])) != 0) {
    --end;
  }
  return std::string(input.substr(begin, end - begin));
}

std::string uppercase_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'a' && c <= 'z') {
      c = static_cast<char>(c - 'a' + 'A');
    }
  }
  return text;
}

std::string canonical_v2_from_compact(std::string_view body_and_check) {
  // body_and_check: <R4><R4><R1><CHK1> (10 characters)
  return "SD-" + std::string(body_and_check.substr(0, 4)) + "-" +
         std::string(body_and_check.substr(4, 4)) + "-" +
         std::string(body_and_check.substr(8, 2));
}

std::string canonical_from_compact(std::string_view body_and_check) {
  // body_and_check: <MODEL2><CFG1><YYMM4><SEQ4><CHK1> (12 characters)
  return "SD-" + std::string(body_and_check.substr(0, 3)) + "-" +
         std::string(body_and_check.substr(3, 4)) + "-" +
         std::string(body_and_check.substr(7, 5));
}

}  // namespace

bool is_valid_sn(std::string_view candidate) {
  if (candidate.size() == kCanonicalSnV2Length) {
    if (candidate.substr(0, 2) != "SD" || candidate[2] != '-' || candidate[7] != '-' ||
        candidate[12] != '-') {
      return false;
    }
    const std::string body = std::string(candidate.substr(3, 4)) +
                             std::string(candidate.substr(8, 4)) +
                             std::string(candidate.substr(13, 1));
    const char check = candidate[14];
    for (char c : body) {
      if (alphabet_index(c) < 0) {
        return false;
      }
    }
    if (alphabet_index(check) < 0) {
      return false;
    }
    try {
      return check_char_for_body(body) == check;
    } catch (const SnError&) {
      return false;
    }
  }
  if (candidate.size() != kCanonicalSnV1Length) {
    return false;
  }
  if (candidate.substr(0, 2) != "SD" || candidate[2] != '-' || candidate[6] != '-' ||
      candidate[11] != '-') {
    return false;
  }
  const std::string_view model = candidate.substr(3, 2);
  const std::string_view cfg = candidate.substr(5, 1);
  const std::string_view yymm = candidate.substr(7, 4);
  const std::string_view sequence = candidate.substr(12, 4);
  const char check = candidate[16];
  for (char c : model) {
    if (alphabet_index(c) < 0) {
      return false;
    }
  }
  if (alphabet_index(cfg[0]) < 0) {
    return false;
  }
  for (char c : yymm) {
    if (c < '0' || c > '9') {
      return false;
    }
  }
  for (char c : sequence) {
    if (alphabet_index(c) < 0) {
      return false;
    }
  }
  if (alphabet_index(check) < 0) {
    return false;
  }
  const std::string body = std::string(model) + std::string(cfg) + std::string(yymm) +
                           std::string(sequence);
  try {
    return check_char_for_body(body) == check;
  } catch (const SnError&) {
    return false;
  }
}

std::string normalize_sn(std::string_view input) {
  std::string candidate = uppercase_ascii(trim_ascii(input));
  if (candidate.empty()) {
    throw SnError("serial number is empty");
  }
  if (candidate.size() == kCanonicalSnV2Length && candidate.rfind("SD-", 0) == 0 &&
      candidate[2] == '-' && candidate[7] == '-' && candidate[12] == '-') {
    if (!is_valid_sn(candidate)) {
      throw SnError("invalid serial number '" + std::string(input) +
                    "': expected SHIDOU-SN-v2 SD-<R4>-<R4>-<R1><CHK1>");
    }
    return candidate;
  }
  if (candidate.size() == kCanonicalSnV1Length && candidate.rfind("SD-", 0) == 0 &&
      candidate[2] == '-' && candidate[6] == '-' && candidate[11] == '-') {
    if (!is_valid_sn(candidate)) {
      throw SnError("invalid serial number '" + std::string(input) +
                    "': expected SHIDOU-SN-v1 SD-<MODEL2><CFG1>-<YYMM4>-<SEQ4><CHK1>");
    }
    return candidate;
  }
  std::string compact;
  compact.reserve(candidate.size());
  for (char c : candidate) {
    if (c != '-') {
      compact.push_back(c);
    }
  }
  if (compact.size() == 10) {
    const std::string canonical = canonical_v2_from_compact(compact);
    if (!is_valid_sn(canonical)) {
      throw SnError("invalid serial number '" + std::string(input) +
                    "': checksum or character set mismatch");
    }
    return canonical;
  }
  if (compact.size() == 12) {
    const std::string v2_candidate =
        (compact.rfind("SD", 0) == 0) ? canonical_v2_from_compact(compact.substr(2)) : std::string{};
    const bool v2_ok = !v2_candidate.empty() && is_valid_sn(v2_candidate);
    const std::string v1_candidate = canonical_from_compact(compact);
    const bool v1_ok = is_valid_sn(v1_candidate);
    if (v2_ok && v1_ok) {
      throw SnError("ambiguous 12-character compact serial number '" + std::string(input) +
                    "': valid as both SHIDOU-SN-v2 and SHIDOU-SN-v1; use canonical dashed form");
    }
    if (v2_ok) {
      return v2_candidate;
    }
    if (v1_ok) {
      return v1_candidate;
    }
    throw SnError("invalid serial number '" + std::string(input) +
                  "': checksum or character set mismatch");
  }
  if (compact.size() == 14 && compact.rfind("SD", 0) == 0) {
    const std::string canonical = canonical_from_compact(compact.substr(2));
    if (!is_valid_sn(canonical)) {
      throw SnError("invalid serial number '" + std::string(input) +
                    "': checksum or character set mismatch");
    }
    return canonical;
  }
  throw SnError("invalid serial number '" + std::string(input) +
                "': expected 15-character SHIDOU-SN-v2 or 17-character SHIDOU-SN-v1 form");
}

std::string sn_to_snake(std::string_view canonical_sn) {
  std::string result;
  result.reserve(canonical_sn.size());
  for (char c : canonical_sn) {
    if (c == '-') {
      result.push_back('_');
    } else if (c >= 'A' && c <= 'Z') {
      result.push_back(static_cast<char>(c - 'A' + 'a'));
    } else {
      result.push_back(c);
    }
  }
  return result;
}

std::string ros2_namespace(std::string_view canonical_sn) {
  return "/" + sn_to_snake(canonical_sn);
}

std::string default_zenoh_prefix(std::string_view canonical_sn) {
  return sn_to_snake(canonical_sn);
}

std::string normalize_zenoh_prefix(std::string_view prefix) {
  std::string text = trim_ascii(prefix);
  while (!text.empty() && text.front() == '/') {
    text.erase(text.begin());
  }
  while (!text.empty() && text.back() == '/') {
    text.pop_back();
  }
  if (text.empty()) {
    throw SnError("zenoh key expression prefix is empty");
  }
  std::size_t start = 0;
  while (start <= text.size()) {
    const std::size_t slash = text.find('/', start);
    const std::size_t end = slash == std::string::npos ? text.size() : slash;
    if (end == start) {
      throw SnError("zenoh key expression prefix contains an empty segment");
    }
    for (std::size_t i = start; i < end; ++i) {
      const unsigned char c = static_cast<unsigned char>(text[i]);
      const bool allowed = std::isalnum(c) != 0 || c == '_' || c == '-' || c == '.';
      if (!allowed) {
        throw SnError("zenoh key expression prefix contains unsupported character '" +
                      std::string(1, text[i]) + "'");
      }
    }
    if (slash == std::string::npos) {
      break;
    }
    start = slash + 1;
  }
  return text;
}

}  // namespace shidou::bridge
