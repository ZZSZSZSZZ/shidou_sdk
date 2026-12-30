#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "shidou_bridge/bridge.hpp"

namespace shidou::bridge {

struct LoopbackRequest {
  std::string connection_id;
  std::uint64_t id = 0;
  bool has_id = false;
  std::string op;
  sdk::Json body = sdk::Json::object();
};

using LoopbackHandler = std::function<sdk::Json(const LoopbackRequest&)>;

// Segment-aware external topic matching. '*' matches exactly one segment and a
// trailing '**' matches one or more remaining segments. A '**' segment in any
// other position never matches.
bool topic_matches(const std::string& pattern, const std::string& topic);

// Deterministic local TCP JSON-lines transport used by the simulator backend of
// Ros2Adapter and ZenohExtAdapter. It carries external frames only; robot
// traffic always flows through shidou_sdk.
class LoopbackServer {
 public:
  LoopbackServer(std::string bind_host, std::uint16_t bind_port);
  ~LoopbackServer();

  LoopbackServer(const LoopbackServer&) = delete;
  LoopbackServer& operator=(const LoopbackServer&) = delete;

  void set_handler(LoopbackHandler handler);
  void start();
  void stop();
  bool running() const;

  const std::string& host() const;
  std::uint16_t port() const;

  void subscribe(const std::string& connection_id, const std::string& pattern);
  void unsubscribe(const std::string& connection_id, const std::string& pattern);
  void broadcast(const std::string& topic, const sdk::Json& payload);

  struct Stats {
    std::uint64_t connections_total = 0;
    std::uint64_t connections_active = 0;
    std::uint64_t frames_received = 0;
    std::uint64_t broadcasts = 0;
    std::uint64_t dropped = 0;
  };
  Stats stats() const;

  struct Impl;

 private:
  std::unique_ptr<Impl> impl_;
};

}  // namespace shidou::bridge
