#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"

namespace shidou::sdk {

class TlsConnection;
struct OpenConnectionResult;

class EventListener {
 public:
  virtual ~EventListener() = default;
  virtual std::uint64_t listener_id() const = 0;
  virtual void push_frame(const Json& frame) = 0;
  virtual void request_stop() = 0;
};

struct SubscribeInfo {
  std::int64_t subscription_id = 0;
  std::string key_expr;
  std::string local_key_expr;
  std::string topic;
};

struct ConnectionTrustOptions {
  std::string cert_path;
  std::string cert_fingerprint;
  std::string device_ca_path;
  bool tofu = false;
  bool allow_dev_tofu = false;
  std::string tofu_store;
  std::string cache_dir;
};

class FrameConnection {
 public:
  static constexpr std::size_t kMaxFrameBytes = 4 * 1024 * 1024;

  ~FrameConnection();
  FrameConnection(const FrameConnection&) = delete;
  FrameConnection& operator=(const FrameConnection&) = delete;

  bool closed() const;
  std::string last_error() const;

  Json request(Json frame, double timeout_s = 5.0);
  Json ping(double timeout_s = 5.0);
  Json rpc_frame(const std::string& method, const Json& params, const Json* lease,
                 double timeout_s = 5.0);
  Json publish_frame(const std::string& key_expr, const Json& payload, const Json* lease,
                     double timeout_s = 5.0);
  void publish_frame_nowait(const std::string& key_expr, const Json& payload, const Json* lease);
  SubscribeInfo subscribe_listener(const std::string& key_expr,
                                   const std::shared_ptr<EventListener>& listener);
  void unsubscribe_listener(std::int64_t subscription_id, std::uint64_t listener_id);
  void close(double timeout_s = 1.5);

 private:
  friend OpenConnectionResult open_connection(const std::string& host, std::uint16_t port,
                                              const std::string& cert_path,
                                              const std::string& cert_fingerprint,
                                              const std::string& mode, double timeout_s,
                                              std::optional<std::uint32_t> protocol_major,
                                              std::optional<std::string> schema_hash);
  friend OpenConnectionResult open_connection(const std::string& host, std::uint16_t port,
                                              const ConnectionTrustOptions& trust,
                                              const std::string& mode, double timeout_s,
                                              std::optional<std::uint32_t> protocol_major,
                                              std::optional<std::string> schema_hash);
  explicit FrameConnection(std::unique_ptr<TlsConnection> tls);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

struct OpenConnectionResult {
  std::shared_ptr<FrameConnection> connection;
  Json hello_ack;
};

OpenConnectionResult open_connection(const std::string& host, std::uint16_t port,
                                     const std::string& cert_path, const std::string& cert_fingerprint,
                                     const std::string& mode, double timeout_s,
                                     std::optional<std::uint32_t> protocol_major,
                                     std::optional<std::string> schema_hash);
OpenConnectionResult open_connection(const std::string& host, std::uint16_t port,
                                     const ConnectionTrustOptions& trust,
                                     const std::string& mode, double timeout_s,
                                     std::optional<std::uint32_t> protocol_major,
                                     std::optional<std::string> schema_hash);

void throw_status_error(const Json& status, const Json& payload, const std::string& method);
Json payload_or_empty(const Json& frame);

}  // namespace shidou::sdk
