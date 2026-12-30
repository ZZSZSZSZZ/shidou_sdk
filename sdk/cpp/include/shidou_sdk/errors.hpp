#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>

#include "shidou_sdk/json.hpp"

namespace shidou::sdk {

/// 所有 SDK 异常的基类。
class SdkError : public std::runtime_error {
 public:
  explicit SdkError(const std::string& message) : std::runtime_error(message) {}
};

/// 控制连接已关闭或不可用。
class ConnectionClosedError : public SdkError {
 public:
  explicit ConnectionClosedError(const std::string& message = "connection closed")
      : SdkError(message) {}
};

/// TLS 证书钉扎、CA 链或 TOFU 指纹校验失败。
class TlsPinError : public SdkError {
 public:
  explicit TlsPinError(const std::string& message) : SdkError(message) {}
};

/// 握手或 RPC 等待超时。
class TimeoutError : public SdkError {
 public:
  explicit TimeoutError(const std::string& message = "operation timed out") : SdkError(message) {}
};

/// 握手阶段被网关拒绝或未完成。
class HandshakeError : public SdkError {
 public:
  HandshakeError(const std::string& message, std::int64_t code, std::string name,
                 std::uint32_t expected_protocol_major, std::string expected_schema_hash)
      : SdkError(message),
        code_(code),
        name_(std::move(name)),
        expected_protocol_major_(expected_protocol_major),
        expected_schema_hash_(std::move(expected_schema_hash)) {}

  /// 握手错误状态码。
  std::int64_t code() const { return code_; }
  /// 握手错误名称。
  const std::string& name() const { return name_; }
  /// 网关期望的协议主版本号。
  std::uint32_t expected_protocol_major() const { return expected_protocol_major_; }
  /// 网关期望的接口契约哈希 schema_hash。
  const std::string& expected_schema_hash() const { return expected_schema_hash_; }

 private:
  std::int64_t code_;
  std::string name_;
  std::uint32_t expected_protocol_major_;
  std::string expected_schema_hash_;
};

/// 协议主版本或 schema_hash 与网关不一致。
class ProtocolMismatchError : public HandshakeError {
 public:
  using HandshakeError::HandshakeError;
};

/// 网关 RPC 返回非零业务状态码。
class StatusError : public SdkError {
 public:
  StatusError(std::int64_t code, std::string name, const std::string& message, bool retryable,
              std::int64_t fault_code, std::string fault_short_code, Json payload,
              std::string method);

  /// 网关返回的非零业务状态码。
  std::int64_t code() const { return code_; }
  /// 业务状态码名称。
  const std::string& name() const { return name_; }
  /// 该错误是否建议重试。
  bool retryable() const { return retryable_; }
  /// 关联的底层故障码（无故障时为 0）。
  std::int64_t fault_code() const { return fault_code_; }
  /// 关联的故障简码字符串。
  const std::string& fault_short_code() const { return fault_short_code_; }
  /// 错误响应附带的原始载荷 JSON。
  const Json& payload() const { return payload_; }
  /// 触发该错误的 RPC 方法或主题名。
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

/// 未配置 cache_dir 或模型资产下载/校验失败。
class AssetError : public SdkError {
 public:
  explicit AssetError(const std::string& message) : SdkError(message) {}
};

}  // namespace shidou::sdk
