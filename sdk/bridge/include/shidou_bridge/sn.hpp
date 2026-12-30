#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>

namespace shidou::bridge {

// Raised when a serial number or namespace input violates SHIDOU-SN-v2/v1.
class SnError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

inline constexpr std::size_t kCanonicalSnV2Length = 15;
inline constexpr std::size_t kCanonicalSnV1Length = 17;
// Legacy alias for SHIDOU-SN-v1; prefer kCanonicalSnV2Length or kCanonicalSnV1Length.
inline constexpr std::size_t kCanonicalSnLength = kCanonicalSnV1Length;

// Strict validation of a canonical SHIDOU-SN-v2 (15-char) or SHIDOU-SN-v1 (17-char) serial number.
bool is_valid_sn(std::string_view candidate);

// Trims surrounding whitespace, upper-cases ASCII input, accepts canonical
// dashed or compact forms for SHIDOU-SN-v2 and legacy SHIDOU-SN-v1, and verifies
// the Crockford Base32 check character.
std::string normalize_sn(std::string_view input);

// Lower-case canonical serial with '-' replaced by '_' (ROS 2 name safe).
std::string sn_to_snake(std::string_view canonical_sn);

// Default ROS 2 namespace prefix: "/<sn_snake>".
std::string ros2_namespace(std::string_view canonical_sn);

// Default external Zenoh key expression prefix: "<sn_snake>".
std::string default_zenoh_prefix(std::string_view canonical_sn);

// Validates and normalizes a configured external Zenoh key expression prefix.
// Leading/trailing '/' and surrounding whitespace are stripped; empty segments
// and wildcard characters are rejected.
std::string normalize_zenoh_prefix(std::string_view prefix);

}  // namespace shidou::bridge
