#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>

#include "shidou_sdk/json.hpp"

namespace shidou::sdk {

class SdkError : public std::runtime_error {
 public:
  explicit SdkError(const std::string& message) : std::runtime_error(message) {}
};

class ConnectionClosedError : public SdkError {
 public:
  explicit ConnectionClosedError(const std::string& message = "connection closed")
      : SdkError(message) {}
};

class TlsPinError : public SdkError {
 public:
  explicit TlsPinError(const std::string& message) : SdkError(message) {}
};

class TimeoutError : public SdkError {
 public:
  explicit TimeoutError(const std::string& message = "operation timed out") : SdkError(message) {}
};

class HandshakeError : public SdkError {
 public:
  HandshakeError(const std::string& message, std::int64_t code, std::string name,
                 std::uint32_t expected_protocol_major, std::string expected_schema_hash)
      : SdkError(message),
        code_(code),
        name_(std::move(name)),
        expected_protocol_major_(expected_protocol_major),
        expected_schema_hash_(std::move(expected_schema_hash)) {}

  std::int64_t code() const { return code_; }
  const std::string& name() const { return name_; }
  std::uint32_t expected_protocol_major() const { return expected_protocol_major_; }
  const std::string& expected_schema_hash() const { return expected_schema_hash_; }

 private:
  std::int64_t code_;
  std::string name_;
  std::uint32_t expected_protocol_major_;
  std::string expected_schema_hash_;
};

class ProtocolMismatchError : public HandshakeError {
 public:
  using HandshakeError::HandshakeError;
};

class StatusError : public SdkError {
 public:
  StatusError(std::int64_t code, std::string name, const std::string& message, bool retryable,
              std::int64_t fault_code, std::string fault_short_code, Json payload,
              std::string method);

  std::int64_t code() const { return code_; }
  const std::string& name() const { return name_; }
  bool retryable() const { return retryable_; }
  std::int64_t fault_code() const { return fault_code_; }
  const std::string& fault_short_code() const { return fault_short_code_; }
  const Json& payload() const { return payload_; }
  const std::string& method() const { return method_; }

 private:
  std::int64_t code_;
  std::string name_;
  bool retryable_;
  std::int64_t fault_code_;
  std::string fault_short_code_;
  Json payload_;
  std::string method_;
};

class AssetError : public SdkError {
 public:
  explicit AssetError(const std::string& message) : SdkError(message) {}
};

}  // namespace shidou::sdk
