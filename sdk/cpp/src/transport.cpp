#include "shidou_sdk/transport.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "shidou/spec/schema_hash.hpp"
#include "tls.hpp"

namespace shidou::sdk {
namespace {

constexpr std::size_t kMaxOutboxFrames = 4096;
constexpr std::size_t kEarlyEventLimit = 64;
constexpr std::int64_t kProtocolMismatchCode = 1005;

std::string encode_frame_bytes(const Json& frame) {
  std::string payload = frame.dump();
  if (payload.size() > FrameConnection::kMaxFrameBytes) {
    throw SdkError("frame payload of " + std::to_string(payload.size()) + " bytes exceeds " +
                   std::to_string(FrameConnection::kMaxFrameBytes));
  }
  const auto length = static_cast<std::uint32_t>(payload.size());
  std::string out(4, '\0');
  out[0] = static_cast<char>((length >> 24) & 0xFF);
  out[1] = static_cast<char>((length >> 16) & 0xFF);
  out[2] = static_cast<char>((length >> 8) & 0xFF);
  out[3] = static_cast<char>(length & 0xFF);
  out += payload;
  return out;
}

std::uint32_t read_u32_be(const char* bytes) {
  return (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[0])) << 24) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[1])) << 16) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[2])) << 8) |
         static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[3]));
}

std::string string_field(const Json& object, const char* key, const std::string& fallback = "") {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const Json& value = object.at(key);
  return value.is_string() ? value.as_string() : fallback;
}

std::int64_t int_field(const Json& object, const char* key, std::int64_t fallback = -1) {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const Json& value = object.at(key);
  if (!value.is_number()) {
    return fallback;
  }
  try {
    return value.as_int64();
  } catch (const std::exception&) {
    return fallback;
  }
}

std::int64_t status_code(const Json& status) { return int_field(status, "code", -1); }

Json object_copy(const Json& object) { return object.is_object() ? object : Json::object(); }

}  // namespace

void throw_status_error(const Json& status, const Json& payload, const std::string& method) {
  const Json& info = status.is_object() ? status : Json::object();
  throw StatusError(int_field(info, "code", -1), string_field(info, "name"),
                    string_field(info, "message"), int_field(info, "retryable", 0) != 0,
                    int_field(info, "fault_code", 0), string_field(info, "fault_short_code"),
                    payload, method);
}

Json payload_or_empty(const Json& frame) {
  if (frame.is_object() && frame.contains("payload") && !frame.at("payload").is_null()) {
    return frame.at("payload");
  }
  return Json::object();
}

struct FrameConnection::Impl {
  struct Pending {
    std::mutex mutex;
    std::condition_variable cv;
    bool done = false;
    bool closed = false;
    Json frame;
  };

  struct ListenerEntry {
    std::uint64_t listener_id = 0;
    std::weak_ptr<EventListener> listener;
  };

  struct Channel {
    std::int64_t sub_id = 0;
    std::string key_expr;
    std::string local_key_expr;
    std::string topic;
    std::vector<ListenerEntry> listeners;
  };

  explicit Impl(std::unique_ptr<TlsConnection> tls) : tls(std::move(tls)) {
    io_thread = std::thread([this] { io_loop(); });
  }

  ~Impl() {
    close();
    if (io_thread.joinable()) {
      io_thread.join();
    }
  }

  std::unique_ptr<TlsConnection> tls;
  std::thread io_thread;

  std::atomic<bool> closing{false};
  std::atomic<bool> closed{false};
  std::atomic<std::int64_t> next_id{1};

  std::mutex outbox_mutex;
  std::deque<std::string> outbox;
  std::string current_out;
  std::size_t current_out_offset = 0;
  bool closing_since_set = false;
  std::chrono::steady_clock::time_point closing_since{};

  std::mutex pending_mutex;
  std::map<std::int64_t, std::shared_ptr<Pending>> pending;

  std::mutex subs_mutex;
  std::map<std::int64_t, Channel> channels;
  std::map<std::int64_t, std::deque<Json>> early_events;

  mutable std::mutex error_mutex;
  std::string last_error;

  std::mutex shutdown_mutex;
  bool shutdown_done = false;

  std::string recv_buffer;

  void set_error(const std::string& message) {
    std::lock_guard<std::mutex> lock(error_mutex);
    if (last_error.empty()) {
      last_error = message;
    }
  }

  std::string error_text() const {
    std::lock_guard<std::mutex> lock(error_mutex);
    return last_error;
  }

  void send_frame_bytes(const std::string& data) {
    std::lock_guard<std::mutex> lock(outbox_mutex);
    if (closed.load() || closing.load()) {
      throw ConnectionClosedError("gateway connection is closed");
    }
    if (outbox.size() >= kMaxOutboxFrames) {
      throw SdkError("outbound frame queue is full; gateway is not draining");
    }
    outbox.push_back(data);
  }

  Json request(Json frame, double timeout_s) {
    const std::int64_t id = next_id.fetch_add(1);
    frame["id"] = id;
    auto pending_entry = std::make_shared<Pending>();
    {
      std::lock_guard<std::mutex> lock(pending_mutex);
      if (closed.load()) {
        throw ConnectionClosedError("gateway connection is closed");
      }
      pending[id] = pending_entry;
    }
    try {
      send_frame_bytes(encode_frame_bytes(frame));
    } catch (...) {
      std::lock_guard<std::mutex> lock(pending_mutex);
      pending.erase(id);
      throw;
    }
    {
      std::unique_lock<std::mutex> lock(pending_entry->mutex);
      const auto wait_time = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(std::max(0.0, timeout_s)));
      if (!pending_entry->cv.wait_for(lock, wait_time, [&] { return pending_entry->done; })) {
        std::lock_guard<std::mutex> map_lock(pending_mutex);
        pending.erase(id);
        throw TimeoutError("gateway request timed out after " + std::to_string(timeout_s) + "s");
      }
      if (pending_entry->closed) {
        throw ConnectionClosedError("gateway connection closed before a reply arrived");
      }
      return pending_entry->frame;
    }
  }

  void route_frame(const Json& frame) {
    const std::string frame_type = string_field(frame, "type");
    if (frame_type == "event") {
      std::int64_t sub_id = int_field(frame, "subscription", -1);
      if (sub_id < 0) {
        return;
      }
      std::vector<std::shared_ptr<EventListener>> listeners;
      {
        std::lock_guard<std::mutex> lock(subs_mutex);
        auto channel_it = channels.find(sub_id);
        if (channel_it == channels.end()) {
          auto& early = early_events[sub_id];
          if (early.size() >= kEarlyEventLimit) {
            early.pop_front();
          }
          early.push_back(frame);
          return;
        }
        for (const auto& entry : channel_it->second.listeners) {
          if (auto listener = entry.listener.lock()) {
            listeners.push_back(std::move(listener));
          }
        }
      }
      for (const auto& listener : listeners) {
        listener->push_frame(frame);
      }
      return;
    }
    if (frame.contains("id") && frame.at("id").is_number()) {
      std::int64_t id = 0;
      try {
        id = frame.at("id").as_int64();
      } catch (const std::exception&) {
        return;
      }
      std::shared_ptr<Pending> pending_entry;
      {
        std::lock_guard<std::mutex> lock(pending_mutex);
        auto it = pending.find(id);
        if (it != pending.end()) {
          pending_entry = it->second;
          pending.erase(it);
        }
      }
      if (pending_entry) {
        {
          std::lock_guard<std::mutex> lock(pending_entry->mutex);
          pending_entry->frame = frame;
          pending_entry->done = true;
        }
        pending_entry->cv.notify_one();
      }
    }
  }

  bool parse_frames() {
    while (recv_buffer.size() >= 4) {
      const std::uint32_t length = read_u32_be(recv_buffer.data());
      if (length == 0 || length > FrameConnection::kMaxFrameBytes) {
        set_error("gateway sent an invalid frame length " + std::to_string(length));
        return false;
      }
      const std::size_t total = 4 + static_cast<std::size_t>(length);
      if (recv_buffer.size() < total) {
        return true;
      }
      std::string payload = recv_buffer.substr(4, length);
      recv_buffer.erase(0, total);
      Json frame;
      try {
        frame = Json::parse(payload);
      } catch (const std::exception& exc) {
        set_error(std::string("gateway sent invalid JSON: ") + exc.what());
        return false;
      }
      if (!frame.is_object()) {
        set_error("gateway frame must be a JSON object");
        return false;
      }
      route_frame(frame);
    }
    return true;
  }

  void pump_reads() {
    char buffer[65536];
    while (true) {
      std::size_t read = 0;
      std::string error;
      auto status = tls->read_some(buffer, sizeof(buffer), read, error);
      if (status == TlsConnection::IoStatus::Ok) {
        recv_buffer.append(buffer, read);
        if (!parse_frames()) {
          return;
        }
        continue;
      }
      if (status == TlsConnection::IoStatus::WantRead ||
          status == TlsConnection::IoStatus::WantWrite) {
        return;
      }
      if (status == TlsConnection::IoStatus::Eof) {
        set_error("gateway closed the connection");
        return;
      }
      set_error(error.empty() ? "TLS read failed" : error);
      return;
    }
  }

  void pump_writes() {
    while (true) {
      if (current_out.empty()) {
        std::lock_guard<std::mutex> lock(outbox_mutex);
        if (outbox.empty()) {
          return;
        }
        current_out = std::move(outbox.front());
        outbox.pop_front();
        current_out_offset = 0;
      }
      std::size_t written = 0;
      std::string error;
      auto status = tls->write_some(current_out.data() + current_out_offset,
                                    current_out.size() - current_out_offset, written, error);
      if (status == TlsConnection::IoStatus::Ok) {
        current_out_offset += written;
        if (current_out_offset >= current_out.size()) {
          current_out.clear();
          current_out_offset = 0;
        }
        continue;
      }
      if (status == TlsConnection::IoStatus::WantRead ||
          status == TlsConnection::IoStatus::WantWrite) {
        return;
      }
      if (status == TlsConnection::IoStatus::Eof) {
        set_error("gateway closed the connection while writing");
        return;
      }
      set_error(error.empty() ? "TLS write failed" : error);
      return;
    }
  }

  bool has_pending_output() {
    if (!current_out.empty()) {
      return true;
    }
    std::lock_guard<std::mutex> lock(outbox_mutex);
    return !outbox.empty();
  }

  void io_loop() {
    try {
      while (true) {
        const bool closing_now = closing.load();
        if (closing_now) {
          bool deadline_expired = false;
          {
            std::lock_guard<std::mutex> lock(outbox_mutex);
            if (!closing_since_set) {
              closing_since_set = true;
              closing_since = std::chrono::steady_clock::now();
            } else if (std::chrono::steady_clock::now() - closing_since >
                       std::chrono::milliseconds(1000)) {
              deadline_expired = true;
            }
          }
          if (deadline_expired || !has_pending_output()) {
            break;
          }
        }
        pump_writes();
        if (!error_text().empty()) {
          break;
        }
        pump_reads();
        if (!error_text().empty()) {
          break;
        }
        if (closing.load() && !has_pending_output()) {
          break;
        }
        tls->wait_readable(2);
      }
    } catch (const std::exception& exc) {
      set_error(std::string("transport I/O failure: ") + exc.what());
    } catch (...) {
      set_error("transport I/O failure");
    }
    shutdown_io();
  }

  void shutdown_io() {
    {
      std::lock_guard<std::mutex> lock(shutdown_mutex);
      if (shutdown_done) {
        return;
      }
      shutdown_done = true;
    }
    closed.store(true);
    std::vector<Channel> stopped_channels;
    {
      std::lock_guard<std::mutex> lock(subs_mutex);
      for (auto& [id, channel] : channels) {
        (void)id;
        stopped_channels.push_back(std::move(channel));
      }
      channels.clear();
      early_events.clear();
    }
    for (const auto& channel : stopped_channels) {
      for (const auto& entry : channel.listeners) {
        if (auto listener = entry.listener.lock()) {
          listener->request_stop();
        }
      }
    }
    std::vector<std::shared_ptr<Pending>> pending_entries;
    {
      std::lock_guard<std::mutex> lock(pending_mutex);
      for (auto& [id, entry] : pending) {
        (void)id;
        pending_entries.push_back(entry);
      }
      pending.clear();
    }
    for (const auto& entry : pending_entries) {
      {
        std::lock_guard<std::mutex> lock(entry->mutex);
        entry->closed = true;
        entry->done = true;
      }
      entry->cv.notify_one();
    }
    {
      std::lock_guard<std::mutex> lock(outbox_mutex);
      outbox.clear();
    }
    if (tls) {
      tls->close();
    }
  }

  void close() {
    {
      std::lock_guard<std::mutex> lock(outbox_mutex);
      if (!closing.exchange(true)) {
        if (outbox.size() < kMaxOutboxFrames) {
          try {
            Json bye = Json::object();
            bye["type"] = "bye";
            bye["id"] = 0;
            outbox.push_back(encode_frame_bytes(bye));
          } catch (...) {
          }
        }
      }
    }
    if (io_thread.joinable()) {
      if (io_thread.get_id() == std::this_thread::get_id()) {
        io_thread.detach();
      } else {
        io_thread.join();
      }
    }
    shutdown_io();
  }

  Json rpc_frame(const std::string& method, const Json& params, const Json* lease,
                 double timeout_s) {
    Json frame = Json::object();
    frame["type"] = "rpc";
    frame["method"] = method;
    frame["params"] = params.is_object() ? params : Json::object();
    if (lease != nullptr) {
      frame["lease"] = *lease;
    }
    return request(std::move(frame), timeout_s);
  }

  Json publish_frame(const std::string& key_expr, const Json& payload, const Json* lease,
                     double timeout_s) {
    Json frame = Json::object();
    frame["type"] = "publish";
    frame["key_expr"] = key_expr;
    frame["payload"] = payload.is_object() ? payload : Json::object();
    if (lease != nullptr) {
      frame["lease"] = *lease;
    }
    return request(std::move(frame), timeout_s);
  }

  void publish_frame_nowait(const std::string& key_expr, const Json& payload, const Json* lease) {
    Json frame = Json::object();
    frame["type"] = "publish";
    frame["id"] = next_id.fetch_add(1);
    frame["key_expr"] = key_expr;
    frame["no_ack"] = true;
    frame["payload"] = payload.is_object() ? payload : Json::object();
    if (lease != nullptr) {
      frame["lease"] = *lease;
    }
    send_frame_bytes(encode_frame_bytes(frame));
  }

  SubscribeInfo subscribe_listener(const std::string& key_expr,
                                   const std::shared_ptr<EventListener>& listener) {
    Json frame = Json::object();
    frame["type"] = "subscribe";
    frame["key_expr"] = key_expr;
    Json reply = request(std::move(frame), 5.0);
    const std::string method = "subscribe " + key_expr;
    const std::string reply_type = string_field(reply, "type");
    if (reply_type == "error") {
      throw_status_error(object_copy(reply.contains("status") ? reply.at("status") : Json()),
                         reply, method);
    }
    if (reply_type != "subscribe_result") {
      throw SdkError("unexpected subscribe reply type " + reply_type);
    }
    const Json status = reply.contains("status") && reply.at("status").is_object()
                            ? reply.at("status")
                            : Json::object();
    if (status_code(status) != 0) {
      throw_status_error(status, reply, method);
    }
    if (!reply.contains("subscription") || !reply.at("subscription").is_number()) {
      throw SdkError("gateway subscribe_result is missing a numeric subscription id");
    }
    const std::int64_t sub_id = reply.at("subscription").as_int64();
    SubscribeInfo info;
    info.subscription_id = sub_id;
    std::deque<Json> early;
    {
      std::lock_guard<std::mutex> lock(subs_mutex);
      auto it = channels.find(sub_id);
      if (it == channels.end()) {
        Channel channel;
        channel.sub_id = sub_id;
        channel.key_expr = string_field(reply, "key_expr", key_expr);
        channel.local_key_expr = string_field(reply, "local_key_expr");
        channel.topic = string_field(reply, "topic");
        it = channels.emplace(sub_id, std::move(channel)).first;
        auto early_it = early_events.find(sub_id);
        if (early_it != early_events.end()) {
          early = std::move(early_it->second);
          early_events.erase(early_it);
        }
      }
      auto& channel = it->second;
      channel.listeners.erase(
          std::remove_if(channel.listeners.begin(), channel.listeners.end(),
                         [](const ListenerEntry& entry) { return entry.listener.expired(); }),
          channel.listeners.end());
      channel.listeners.push_back(ListenerEntry{listener->listener_id(), listener});
      info.key_expr = channel.key_expr;
      info.local_key_expr = channel.local_key_expr;
      info.topic = channel.topic;
    }
    for (const auto& early_frame : early) {
      listener->push_frame(early_frame);
    }
    return info;
  }

  void unsubscribe_listener(std::int64_t subscription_id, std::uint64_t listener_id) {
    bool send_unsubscribe = false;
    {
      std::lock_guard<std::mutex> lock(subs_mutex);
      auto it = channels.find(subscription_id);
      if (it != channels.end()) {
        auto& listeners = it->second.listeners;
        listeners.erase(
            std::remove_if(listeners.begin(), listeners.end(),
                           [&](const ListenerEntry& entry) {
                             return entry.listener.expired() || entry.listener_id == listener_id;
                           }),
            listeners.end());
        if (listeners.empty()) {
          channels.erase(it);
          send_unsubscribe = true;
        }
      }
    }
    if (send_unsubscribe && !closed.load()) {
      try {
        Json frame = Json::object();
        frame["type"] = "unsubscribe";
        frame["subscription"] = subscription_id;
        request(std::move(frame), 2.0);
      } catch (const std::exception&) {
      }
    }
  }
};

FrameConnection::FrameConnection(std::unique_ptr<TlsConnection> tls)
    : impl_(std::make_unique<Impl>(std::move(tls))) {}

FrameConnection::~FrameConnection() {
  if (impl_) {
    impl_->close();
  }
}

bool FrameConnection::closed() const { return impl_->closed.load(); }

std::string FrameConnection::last_error() const { return impl_->error_text(); }

Json FrameConnection::request(Json frame, double timeout_s) {
  return impl_->request(std::move(frame), timeout_s);
}

Json FrameConnection::ping(double timeout_s) {
  Json frame = Json::object();
  frame["type"] = "ping";
  return impl_->request(std::move(frame), timeout_s);
}

Json FrameConnection::rpc_frame(const std::string& method, const Json& params, const Json* lease,
                                double timeout_s) {
  return impl_->rpc_frame(method, params, lease, timeout_s);
}

Json FrameConnection::publish_frame(const std::string& key_expr, const Json& payload,
                                    const Json* lease, double timeout_s) {
  return impl_->publish_frame(key_expr, payload, lease, timeout_s);
}

void FrameConnection::publish_frame_nowait(const std::string& key_expr, const Json& payload,
                                           const Json* lease) {
  impl_->publish_frame_nowait(key_expr, payload, lease);
}

SubscribeInfo FrameConnection::subscribe_listener(const std::string& key_expr,
                                                  const std::shared_ptr<EventListener>& listener) {
  return impl_->subscribe_listener(key_expr, listener);
}

void FrameConnection::unsubscribe_listener(std::int64_t subscription_id,
                                           std::uint64_t listener_id) {
  impl_->unsubscribe_listener(subscription_id, listener_id);
}

void FrameConnection::close(double /*timeout_s*/) { impl_->close(); }

namespace {

[[noreturn]] void throw_nack_error(const Json& frame, bool allow_protocol_mismatch) {
  const Json status = frame.contains("status") && frame.at("status").is_object()
                          ? frame.at("status")
                          : Json::object();
  const std::int64_t code = int_field(status, "code", -1);
  const std::string name = string_field(status, "name");
  std::string message = string_field(status, "message");
  if (message.empty()) {
    message = "handshake rejected";
  }
  const std::uint32_t expected_protocol = static_cast<std::uint32_t>(
      std::max<std::int64_t>(0, int_field(frame, "expected_protocol_major", 0)));
  const std::string expected_schema = string_field(frame, "expected_schema_hash");
  if (allow_protocol_mismatch &&
      (code == kProtocolMismatchCode || name == "RPC_ERR_PROTOCOL_MISMATCH")) {
    throw ProtocolMismatchError(message, code, name, expected_protocol, expected_schema);
  }
  throw HandshakeError(message, code, name, expected_protocol, expected_schema);
}

}  // namespace

OpenConnectionResult open_connection(const std::string& host, std::uint16_t port,
                                     const std::string& cert_path,
                                     const std::string& cert_fingerprint, const std::string& mode,
                                     double timeout_s,
                                     std::optional<std::uint32_t> protocol_major,
                                     std::optional<std::string> schema_hash) {
  ConnectionTrustOptions trust;
  trust.cert_path = cert_path;
  trust.cert_fingerprint = cert_fingerprint;
  return open_connection(host, port, trust, mode, timeout_s, protocol_major, schema_hash);
}

OpenConnectionResult open_connection(const std::string& host, std::uint16_t port,
                                     const ConnectionTrustOptions& trust, const std::string& mode,
                                     double timeout_s,
                                     std::optional<std::uint32_t> protocol_major,
                                     std::optional<std::string> schema_hash) {
  TlsClientOptions tls_options;
  tls_options.cert_path = trust.cert_path;
  tls_options.cert_fingerprint = trust.cert_fingerprint;
  tls_options.device_ca_path = trust.device_ca_path;
  tls_options.tofu = trust.tofu;
  tls_options.allow_dev_tofu = trust.allow_dev_tofu;
  tls_options.tofu_store = trust.tofu_store;
  tls_options.cache_dir = trust.cache_dir;
  auto tls = TlsConnection::connect_with_options(host, port, tls_options, timeout_s);
  const std::uint32_t expected_protocol =
      static_cast<std::uint32_t>(shidou::v1::kProtocolMajor);
  const std::string expected_schema(shidou::v1::kSchemaHash);
  const std::uint32_t hello_protocol = protocol_major.value_or(expected_protocol);
  const std::string hello_schema = schema_hash.value_or(expected_schema);

  Json hello = Json::object();
  hello["type"] = "hello";
  hello["protocol_major"] = hello_protocol;
  hello["schema_hash"] = hello_schema;
  hello["mode"] = mode;

  try {
    tls->write_all(encode_frame_bytes(hello), timeout_s);
    char header[4];
    if (tls->read_exact(header, sizeof(header), timeout_s) != sizeof(header)) {
      throw ConnectionClosedError("gateway closed the connection during the handshake");
    }
    const std::uint32_t length = read_u32_be(header);
    if (length == 0 || length > FrameConnection::kMaxFrameBytes) {
      throw HandshakeError("gateway sent an invalid frame length " + std::to_string(length), -1,
                           "", 0, "");
    }
    std::string payload(length, '\0');
    if (tls->read_exact(payload.data(), payload.size(), timeout_s) != payload.size()) {
      throw ConnectionClosedError("gateway closed the connection during the handshake");
    }
    Json frame;
    try {
      frame = Json::parse(payload);
    } catch (const std::exception& exc) {
      throw HandshakeError(std::string("gateway handshake frame is not valid JSON: ") + exc.what(),
                           -1, "", 0, "");
    }
    if (!frame.is_object()) {
      throw HandshakeError("gateway handshake frame must be a JSON object", -1, "", 0, "");
    }
    const std::string frame_type = string_field(frame, "type");
    if (frame_type == "hello_nack") {
      throw_nack_error(frame, true);
    }
    if (frame_type == "error") {
      throw_nack_error(frame, false);
    }
    if (frame_type != "hello_ack") {
      throw HandshakeError("unexpected handshake frame type " + frame_type, -1, "", 0, "");
    }
    const std::int64_t ack_protocol = int_field(frame, "protocol_major", -1);
    const std::string ack_schema = string_field(frame, "schema_hash");
    if (ack_protocol != static_cast<std::int64_t>(expected_protocol) ||
        ack_schema != expected_schema) {
      throw ProtocolMismatchError(
          "gateway protocol identity does not match this SDK: protocol_major=" +
              std::to_string(ack_protocol) + " schema_hash=" + ack_schema +
              ", expected protocol_major=" + std::to_string(expected_protocol) +
              " schema_hash=" + expected_schema,
          kProtocolMismatchCode, "RPC_ERR_PROTOCOL_MISMATCH", expected_protocol, expected_schema);
    }
    tls->verify_handshake_identity(string_field(frame, "sn"), string_field(frame, "profile"));
    OpenConnectionResult result;
    result.connection = std::shared_ptr<FrameConnection>(new FrameConnection(std::move(tls)));
    result.hello_ack = std::move(frame);
    return result;
  } catch (...) {
    if (tls) {
      tls->close();
    }
    throw;
  }
}

}  // namespace shidou::sdk
