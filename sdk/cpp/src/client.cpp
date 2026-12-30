#include "shidou_sdk/client.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "assets_internal.hpp"
#include "mapping.hpp"
#include "shidou/spec/schema_hash.hpp"

namespace shidou::sdk {
namespace {

std::string trim_copy(const std::string& text) {
  std::size_t begin = 0;
  std::size_t end = text.size();
  auto is_space = [](char ch) {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
  };
  while (begin < end && is_space(text[begin])) {
    ++begin;
  }
  while (end > begin && is_space(text[end - 1])) {
    --end;
  }
  return text.substr(begin, end - begin);
}

std::string env_non_empty(const char* name) {
  const char* value = std::getenv(name);
  if (value == nullptr) {
    return "";
  }
  return trim_copy(value);
}

bool env_flag(const char* name) {
  std::string value = env_non_empty(name);
  for (char& ch : value) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  return value == "1" || value == "true" || value == "yes" || value == "on";
}

std::string normalize_group_name(const std::string& group) {
  std::string key = trim_copy(group);
  for (char& ch : key) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  return key;
}

std::string string_field(const Json& object, const char* key, const std::string& fallback = "") {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const Json& value = object.at(key);
  return value.is_string() ? value.as_string() : fallback;
}

Json frame_payload(const Json& frame) {
  if (frame.is_object() && frame.contains("payload")) {
    return frame.at("payload");
  }
  return Json();
}

std::int64_t status_code(const Json& status) {
  if (!status.is_object() || !status.contains("code")) {
    return -1;
  }
  const Json& code = status.at("code");
  if (!code.is_number()) {
    return -1;
  }
  try {
    return code.as_int64();
  } catch (const std::exception&) {
    return -1;
  }
}

Json rpc_frame_or_throw(const std::shared_ptr<FrameConnection>& connection, const std::string& method,
                        const Json& params, const Json* token, double timeout_s) {
  Json actual_params = params.is_object() ? params : Json::object();
  Json frame = connection->rpc_frame(method, actual_params, token, timeout_s);
  const std::string frame_type = string_field(frame, "type");
  if (frame_type == "error") {
    throw_status_error(frame.contains("status") ? frame.at("status") : Json::object(), frame, method);
  }
  if (frame_type != "rpc_result") {
    throw SdkError(method + ": unexpected reply type '" + frame_type + "'");
  }
  const Json status = frame.contains("status") ? frame.at("status") : Json::object();
  if (status_code(status) != 0) {
    throw_status_error(status, frame_payload(frame), method);
  }
  return frame;
}

Json rpc_payload_with_token(const std::shared_ptr<FrameConnection>& connection,
                            const std::string& method, const Json& params, const Json* token,
                            double timeout_s) {
  Json frame = rpc_frame_or_throw(connection, method, params, token, timeout_s);
  return payload_or_empty(frame);
}

Json publish_with_token(const std::shared_ptr<FrameConnection>& connection,
                        const std::string& key_expr, const Json& payload, const Json* token,
                        double timeout_s) {
  Json frame = connection->publish_frame(key_expr, payload, token, timeout_s);
  const std::string method = "publish " + key_expr;
  const std::string frame_type = string_field(frame, "type");
  if (frame_type == "error") {
    throw_status_error(frame.contains("status") ? frame.at("status") : Json::object(), frame, method);
  }
  if (frame_type != "publish_result") {
    throw SdkError(method + ": unexpected reply type '" + frame_type + "'");
  }
  const Json status = frame.contains("status") ? frame.at("status") : Json::object();
  if (status_code(status) != 0) {
    throw_status_error(status, frame_payload(frame), method);
  }
  return payload_or_empty(frame);
}

Json publish_nowait_with_token(const std::shared_ptr<FrameConnection>& connection,
                               const std::string& key_expr, const Json& payload,
                               const Json* token) {
  connection->publish_frame_nowait(key_expr, payload, token);
  Json out = Json::object();
  out["queued"] = true;
  out["no_ack"] = true;
  return out;
}

struct LeaseStopSignal {
  std::mutex mutex;
  std::condition_variable cv;
  bool stopped = false;

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopped = true;
    }
    cv.notify_all();
  }

  bool wait_for_stop(double seconds) {
    std::unique_lock<std::mutex> lock(mutex);
    return cv.wait_for(lock, std::chrono::duration<double>(seconds),
                       [this] { return stopped; });
  }
};

}  // namespace

struct LeaseState : std::enable_shared_from_this<LeaseState> {
  std::weak_ptr<FrameConnection> connection;
  std::shared_ptr<LeaseStopSignal> stop_signal = std::make_shared<LeaseStopSignal>();
  mutable std::mutex mutex;
  Json token = Json::object();
  std::uint32_t group_mask = 0;
  std::uint64_t requested_ttl_ms = 1000;
  std::uint64_t granted_ttl_ms = 1000;
  Json acquire_params = Json::object();
  bool stop_before_release = false;
  double renew_interval_s = 0.3;
  bool released = false;
  std::uint64_t renewals = 0;
  std::uint64_t renew_errors = 0;
  std::uint64_t reacquisitions = 0;
  std::uint64_t last_remaining_ms = 0;
  std::string last_renew_error;
  std::thread renewal_thread;

  ~LeaseState() {
    try {
      release();
    } catch (...) {
    }
  }

  void start() {
    std::weak_ptr<LeaseState> weak_self = shared_from_this();
    std::shared_ptr<LeaseStopSignal> stop = stop_signal;
    const double interval = renew_interval_s;
    renewal_thread = std::thread([weak_self, stop, interval] {
      while (true) {
        if (stop->wait_for_stop(interval)) {
          return;
        }
        std::shared_ptr<LeaseState> self = weak_self.lock();
        if (!self) {
          return;
        }
        try {
          self->renew_once(true);
        } catch (const std::exception& exc) {
          std::lock_guard<std::mutex> lock(self->mutex);
          if (!self->released) {
            self->renew_errors += 1;
            self->last_renew_error = exc.what();
          }
        } catch (...) {
          std::lock_guard<std::mutex> lock(self->mutex);
          if (!self->released) {
            self->renew_errors += 1;
            self->last_renew_error = "unknown lease renewal error";
          }
        }
      }
    });
  }

  bool active() const {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (released) {
        return false;
      }
    }
    std::shared_ptr<FrameConnection> conn = connection.lock();
    return conn && !conn->closed();
  }

  Json token_copy() const {
    std::lock_guard<std::mutex> lock(mutex);
    return token;
  }

  std::string lease_id() const {
    std::lock_guard<std::mutex> lock(mutex);
    return token.is_object() ? string_field(token, "lease_id") : "";
  }

  std::uint64_t epoch() const {
    std::lock_guard<std::mutex> lock(mutex);
    if (!token.is_object() || !token.contains("epoch")) {
      return 0;
    }
    const Json& value = token.at("epoch");
    if (!value.is_number()) {
      return 0;
    }
    try {
      std::int64_t parsed = value.as_int64();
      return parsed < 0 ? 0 : static_cast<std::uint64_t>(parsed);
    } catch (const std::exception&) {
      return 0;
    }
  }

  static constexpr int kInvalidStateCode = 3002;

  void renew_once(bool background = false) {
    Json current_token;
    std::uint64_t ttl = 0;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (released) {
        return;
      }
      current_token = token;
      ttl = requested_ttl_ms;
    }
    std::shared_ptr<FrameConnection> conn = connection.lock();
    if (!conn || conn->closed()) {
      throw ConnectionClosedError("connection closed");
    }
    Json params = Json::object();
    params["ttl_ms"] = ttl;
    Json payload;
    try {
      payload =
          rpc_payload_with_token(conn, "shidou/rpc/lease/renew_lease", params, &current_token, 2.0);
    } catch (const StatusError& exc) {
      if (exc.code() == 2003 || exc.code() == 2004) {
        reacquire(background);
        return;
      }
      throw;
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (released) {
      return;
    }
    renewals += 1;
    last_remaining_ms = 0;
    if (payload.is_object() && payload.contains("remaining_ms")) {
      const Json& remaining = payload.at("remaining_ms");
      if (remaining.is_number()) {
        try {
          std::int64_t parsed = remaining.as_int64();
          last_remaining_ms = parsed < 0 ? 0 : static_cast<std::uint64_t>(parsed);
        } catch (const std::exception&) {
          last_remaining_ms = 0;
        }
      }
    }
    last_renew_error.clear();
  }

  void reacquire(bool allow_transient_invalid_state = false) {
    const int attempts = allow_transient_invalid_state ? 2 : 1;
    Json response;
    bool got_response = false;
    for (int attempt = 0; attempt < attempts; ++attempt) {
      Json params;
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (released) {
          return;
        }
        params = acquire_params;
      }
      std::shared_ptr<FrameConnection> conn = connection.lock();
      if (!conn || conn->closed()) {
        throw ConnectionClosedError("connection closed");
      }
      try {
        response =
            rpc_payload_with_token(conn, "shidou/rpc/lease/acquire_lease", params, nullptr, 2.0);
        got_response = true;
        break;
      } catch (const StatusError& exc) {
        if (allow_transient_invalid_state && exc.code() == kInvalidStateCode) {
          if (attempt == 0) {
            if (stop_signal && stop_signal->wait_for_stop(0.1)) {
              return;
            }
            continue;
          }
          return;
        }
        throw;
      }
    }
    if (!got_response) {
      return;
    }
    if (!response.is_object() || !response.contains("token") || !response.at("token").is_object()) {
      throw SdkError("acquire_lease reply is missing token");
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (released) {
      return;
    }
    token = response.at("token");
    if (response.contains("granted_ttl_ms") && response.at("granted_ttl_ms").is_number()) {
      try {
        std::int64_t parsed = response.at("granted_ttl_ms").as_int64();
        if (parsed > 0) {
          granted_ttl_ms = static_cast<std::uint64_t>(parsed);
        }
      } catch (const std::exception&) {
      }
    }
    reacquisitions += 1;
    last_renew_error.clear();
  }

  std::uint64_t refresh() {
    renew_once(false);
    std::lock_guard<std::mutex> lock(mutex);
    return last_remaining_ms;
  }

  void stop_groups_for_lease(std::shared_ptr<FrameConnection>& conn, const Json& lease_token,
                             std::uint32_t mask) {
    for (const std::string& group : mapping::group_names_from_mask(mask)) {
      Json params = Json::object();
      params["planning_group"] = group;
      rpc_payload_with_token(conn, "shidou/rpc/control/stop", params, &lease_token, 1.0);
    }
  }

  void release() {
    Json token_snapshot;
    std::uint32_t mask = 0;
    bool stop_first = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (released) {
        return;
      }
      released = true;
      token_snapshot = token;
      mask = group_mask;
      stop_first = stop_before_release;
    }
    stop_signal->stop();
    if (renewal_thread.joinable()) {
      if (renewal_thread.get_id() == std::this_thread::get_id()) {
        renewal_thread.detach();
      } else {
        renewal_thread.join();
      }
    }
    std::shared_ptr<FrameConnection> conn = connection.lock();
    if (conn && !conn->closed()) {
      if (stop_first) {
        try {
          stop_groups_for_lease(conn, token_snapshot, mask);
        } catch (...) {
        }
      }
      try {
        rpc_payload_with_token(conn, "shidou/rpc/lease/release_lease", Json::object(),
                               &token_snapshot, 2.0);
      } catch (...) {
      }
    }
  }
};

struct LeaseAccess {
  static std::shared_ptr<LeaseState> state(const LeaseGuard& lease) { return lease.state_; }
};

namespace {

struct LeaseUse {
  Json token;
};

LeaseUse lease_any(const LeaseGuard& lease) {
  std::shared_ptr<LeaseState> state = LeaseAccess::state(lease);
  if (!state) {
    throw SdkError("lease has been released");
  }
  std::lock_guard<std::mutex> lock(state->mutex);
  if (state->released) {
    throw SdkError("lease has been released");
  }
  return LeaseUse{state->token};
}

void drop_zero_scale(Json& object, const char* key) {
  if (!object.is_object() || !object.contains(key)) {
    return;
  }
  const Json& value = object.at(key);
  if (value.is_number() && value.as_double() == 0.0) {
    object.as_object().erase(key);
  }
}

LeaseUse lease_for_group(const LeaseGuard& lease, std::uint32_t required_mask) {
  std::shared_ptr<LeaseState> state = LeaseAccess::state(lease);
  if (!state) {
    throw SdkError("lease has been released");
  }
  std::lock_guard<std::mutex> lock(state->mutex);
  if (state->released) {
    throw SdkError("lease has been released");
  }
  if (required_mask != 0 && (state->group_mask & required_mask) != required_mask) {
    throw SdkError("lease group_mask " + std::to_string(state->group_mask) +
                   " does not cover required group mask " + std::to_string(required_mask));
  }
  return LeaseUse{state->token};
}

}  // namespace

struct RobotClient::Impl {
  ConnectOptions options;
  std::shared_ptr<FrameConnection> connection;
  Json hello_ack = Json::object();
  std::atomic<bool> closed{false};
  std::mutex lease_mutex;
  std::vector<std::weak_ptr<LeaseState>> leases;
  std::mutex sequence_mutex;
  std::map<std::string, std::uint64_t> sequences;

  std::uint64_t next_sequence(const std::string& key) {
    std::lock_guard<std::mutex> lock(sequence_mutex);
    std::uint64_t& value = sequences[key];
    value += 1;
    return value;
  }

  Json rpc_payload(const std::string& method, const Json& params, const Json* token,
                   double timeout_s) {
    return rpc_payload_with_token(connection, method, params, token, timeout_s);
  }

  void remember_lease(const std::shared_ptr<LeaseState>& state) {
    std::lock_guard<std::mutex> lock(lease_mutex);
    leases.erase(std::remove_if(leases.begin(), leases.end(),
                                [](const std::weak_ptr<LeaseState>& entry) {
                                  return entry.expired();
                                }),
                 leases.end());
    leases.push_back(state);
  }
};

LeaseGuard::LeaseGuard(std::shared_ptr<LeaseState> state) : state_(std::move(state)) {}

LeaseGuard::~LeaseGuard() {
  if (state_) {
    try {
      state_->release();
    } catch (...) {
    }
  }
}

std::string LeaseGuard::lease_id() const { return state_ ? state_->lease_id() : std::string(); }

std::uint64_t LeaseGuard::epoch() const { return state_ ? state_->epoch() : 0; }

std::uint32_t LeaseGuard::group_mask() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->group_mask;
}

std::uint64_t LeaseGuard::requested_ttl_ms() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->requested_ttl_ms;
}

std::uint64_t LeaseGuard::granted_ttl_ms() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->granted_ttl_ms;
}

bool LeaseGuard::is_released() const {
  if (!state_) {
    return true;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->released;
}

bool LeaseGuard::is_active() const { return state_ ? state_->active() : false; }

Json LeaseGuard::token() const { return state_ ? state_->token_copy() : Json::object(); }

std::uint64_t LeaseGuard::renewals() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->renewals;
}

std::uint64_t LeaseGuard::renew_errors() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->renew_errors;
}

std::uint64_t LeaseGuard::reacquisitions() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->reacquisitions;
}

std::uint64_t LeaseGuard::last_remaining_ms() const {
  if (!state_) {
    return 0;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->last_remaining_ms;
}

std::string LeaseGuard::last_renew_error() const {
  if (!state_) {
    return "";
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return state_->last_renew_error;
}

std::uint64_t LeaseGuard::refresh() { return state_ ? state_->refresh() : 0; }

void LeaseGuard::release() {
  if (state_) {
    state_->release();
  }
}

RobotClient::RobotClient(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

RobotClient::~RobotClient() {
  try {
    close();
  } catch (...) {
  }
}

std::unique_ptr<RobotClient> RobotClient::connect(const ConnectOptions& options) {
  ConnectOptions effective = options;
  auto trimmed_optional = [](const std::optional<std::string>& value) -> std::string {
    return value.has_value() ? trim_copy(*value) : "";
  };
  std::string cert_path = trimmed_optional(effective.cert_path);
  if (cert_path.empty() && trim_copy(effective.cert_fingerprint).empty()) {
    const char* env_cert = std::getenv("SHIDOU_GATEWAY_CERT_PATH");
    if (env_cert != nullptr) {
      std::string value = trim_copy(env_cert);
      if (!value.empty()) {
        effective.cert_path = value;
        cert_path = value;
      }
    }
  }
  std::string device_ca = trimmed_optional(effective.device_ca);
  if (device_ca.empty()) {
    device_ca = trimmed_optional(effective.ca_cert);
  }
  if (device_ca.empty()) {
    device_ca = env_non_empty("SHIDOU_DEVICE_CA");
  }
  if (device_ca.empty()) {
    device_ca = env_non_empty("SHIDOU_CA_CERT");
  }
  if (device_ca.empty()) {
    device_ca = env_non_empty("SHIDOU_DEVICE_CA_CERT");
  }
  const bool tofu = effective.tofu || effective.trust_on_first_use || env_flag("SHIDOU_TLS_TOFU");
  std::string tofu_store = trimmed_optional(effective.tofu_store);
  if (tofu_store.empty()) {
    tofu_store = env_non_empty("SHIDOU_TOFU_STORE");
  }
  if (tofu_store.empty()) {
    tofu_store = env_non_empty("SHIDOU_KNOWN_HOSTS");
  }
  ConnectionTrustOptions trust;
  trust.cert_path = cert_path;
  trust.cert_fingerprint = trim_copy(effective.cert_fingerprint);
  trust.device_ca_path = device_ca;
  trust.tofu = tofu;
  trust.allow_dev_tofu = effective.allow_dev_tofu || env_flag("SHIDOU_TLS_ALLOW_DEV_TOFU");
  trust.tofu_store = tofu_store;
  trust.cache_dir = trimmed_optional(effective.cache_dir);
  const std::string mode = effective.read_only ? "viewer" : "admin";
  OpenConnectionResult opened = open_connection(
      effective.host, effective.port, trust, mode, effective.timeout_s,
      effective.protocol_major, effective.schema_hash);
  auto impl = std::make_unique<Impl>();
  impl->options = std::move(effective);
  impl->connection = std::move(opened.connection);
  impl->hello_ack = std::move(opened.hello_ack);
  return std::unique_ptr<RobotClient>(new RobotClient(std::move(impl)));
}

std::unique_ptr<RobotClient> RobotClient::connect(const std::string& host) {
  ConnectOptions options;
  options.host = host;
  return connect(options);
}

std::vector<Json> RobotClient::discover(int /*timeout_ms*/) { return {}; }

bool RobotClient::is_connected() const {
  if (!impl_ || impl_->closed.load()) {
    return false;
  }
  return impl_->connection && !impl_->connection->closed();
}

std::string RobotClient::role() const {
  if (!impl_) {
    return "";
  }
  const Json& hello = impl_->hello_ack;
  const std::string role = string_field(hello, "role");
  if (!role.empty()) {
    return role;
  }
  const std::string mode = string_field(hello, "mode");
  return mode.empty() ? "admin" : mode;
}

std::string RobotClient::sn() const {
  return impl_ ? string_field(impl_->hello_ack, "sn") : "";
}

std::string RobotClient::session_id() const {
  return impl_ ? string_field(impl_->hello_ack, "session_id") : "";
}

std::uint32_t RobotClient::protocol_major() const {
  if (impl_) {
    const Json& hello = impl_->hello_ack;
    if (hello.is_object() && hello.contains("protocol_major") &&
        hello.at("protocol_major").is_number()) {
      try {
        const std::int64_t value = hello.at("protocol_major").as_int64();
        if (value >= 0) {
          return static_cast<std::uint32_t>(value);
        }
      } catch (const std::exception&) {
      }
    }
  }
  return static_cast<std::uint32_t>(shidou::v1::kProtocolMajor);
}

std::string RobotClient::schema_hash() const {
  if (impl_) {
    const std::string value = string_field(impl_->hello_ack, "schema_hash");
    if (!value.empty()) {
      return value;
    }
  }
  return std::string(shidou::v1::kSchemaHash);
}

std::string RobotClient::spec_semver() const {
  if (impl_) {
    const std::string value = string_field(impl_->hello_ack, "spec_semver");
    if (!value.empty()) {
      return value;
    }
  }
  return std::string(shidou::v1::kSpecSemver);
}

const Json& RobotClient::hello_ack() const {
  static const Json kEmpty = Json::object();
  return impl_ ? impl_->hello_ack : kEmpty;
}

const ConnectOptions& RobotClient::options() const {
  static const ConnectOptions kDefaults{};
  return impl_ ? impl_->options : kDefaults;
}

void RobotClient::close() {
  if (!impl_) {
    return;
  }
  if (impl_->closed.exchange(true)) {
    return;
  }
  std::vector<std::shared_ptr<LeaseState>> states;
  {
    std::lock_guard<std::mutex> lock(impl_->lease_mutex);
    for (const std::weak_ptr<LeaseState>& entry : impl_->leases) {
      if (std::shared_ptr<LeaseState> state = entry.lock()) {
        states.push_back(std::move(state));
      }
    }
    impl_->leases.clear();
  }
  for (const std::shared_ptr<LeaseState>& state : states) {
    try {
      state->release();
    } catch (...) {
    }
  }
  try {
    if (impl_->connection) {
      impl_->connection->close();
    }
  } catch (...) {
  }
}

Json RobotClient::ping(double timeout_s) { return impl_->connection->ping(timeout_s); }

Json RobotClient::call_rpc(const std::string& method, const Json& params, const LeaseGuard* lease,
                           double timeout_s) {
  Json token;
  const Json* token_ptr = nullptr;
  if (lease != nullptr) {
    token = lease_any(*lease).token;
    token_ptr = &token;
  }
  return impl_->rpc_payload(method, params, token_ptr, timeout_s);
}

std::shared_ptr<Subscription<Json>> RobotClient::on_topic(const std::string& key_expr,
                                                          std::function<void(Json)> callback,
                                                          std::size_t queue_size) {
  const std::size_t effective_queue = queue_size == 0 ? impl_->options.queue_size : queue_size;
  auto sub = std::make_shared<Subscription<Json>>(
      key_expr, [](const Json& payload, const Json&) { return payload; }, std::move(callback),
      effective_queue);
  sub->attach(impl_->connection);
  return sub;
}

std::shared_ptr<Subscription<shidou::v1::RobotGlobalState>> RobotClient::on_global_state(
    std::function<void(shidou::v1::RobotGlobalState)> callback, std::size_t queue_size) {
  const std::size_t effective_queue = queue_size == 0 ? impl_->options.queue_size : queue_size;
  const Json hello = impl_->hello_ack;
  auto sub = std::make_shared<Subscription<shidou::v1::RobotGlobalState>>(
      "shidou/telemetry/snapshot",
      [hello](const Json& payload, const Json& frame) {
        return mapping::global_state_from_payload(payload, &hello, &frame);
      },
      std::move(callback), effective_queue);
  sub->attach(impl_->connection);
  return sub;
}

std::shared_ptr<Subscription<shidou::v1::MotionSummary>> RobotClient::on_motion_summary(
    std::function<void(shidou::v1::MotionSummary)> callback, std::size_t queue_size) {
  const std::size_t effective_queue = queue_size == 0 ? impl_->options.queue_size : queue_size;
  const Json hello = impl_->hello_ack;
  auto sub = std::make_shared<Subscription<shidou::v1::MotionSummary>>(
      "shidou/telemetry/motion",
      [hello](const Json& payload, const Json& frame) {
        return mapping::motion_summary_from_payload(payload, &hello, &frame);
      },
      std::move(callback), effective_queue);
  sub->attach(impl_->connection);
  return sub;
}

std::shared_ptr<Subscription<shidou::v1::ActuatorFeedback>> RobotClient::on_motion_feedback(
    std::function<void(shidou::v1::ActuatorFeedback)> callback, std::size_t queue_size) {
  const std::size_t effective_queue = queue_size == 0 ? impl_->options.queue_size : queue_size;
  const Json hello = impl_->hello_ack;
  auto sub = std::make_shared<Subscription<shidou::v1::ActuatorFeedback>>(
      "shidou/telemetry/motion",
      [hello](const Json& payload, const Json& frame) {
        return mapping::actuator_feedback_from_payload(payload, &hello, &frame);
      },
      std::move(callback), effective_queue);
  sub->attach(impl_->connection);
  return sub;
}

std::shared_ptr<Subscription<shidou::v1::NavPoseState>> RobotClient::on_nav_pose(
    std::function<void(shidou::v1::NavPoseState)> callback, std::size_t queue_size) {
  const std::size_t effective_queue = queue_size == 0 ? impl_->options.queue_size : queue_size;
  const Json hello = impl_->hello_ack;
  auto sub = std::make_shared<Subscription<shidou::v1::NavPoseState>>(
      "shidou/nav/pose",
      [hello](const Json& payload, const Json& frame) {
        return mapping::nav_pose_from_payload(payload, &hello, &frame);
      },
      std::move(callback), effective_queue);
  sub->attach(impl_->connection);
  return sub;
}

std::shared_ptr<Subscription<Json>> RobotClient::on_fault(
    std::function<void(Json)> callback, std::size_t queue_size) {
  return on_topic("shidou/safety/fault", std::move(callback), queue_size);
}

std::unique_ptr<LeaseGuard> RobotClient::acquire_control(const LeaseOptions& options) {
  std::uint32_t mask = 0;
  std::vector<std::string> names;
  if (options.group_mask == 0) {
    if (options.groups.empty()) {
      throw SdkError("group_mask, groups, or group is required");
    }
    names = options.groups;
    for (const std::string& name : names) {
      mask |= mapping::group_mask_from_name(name);
    }
  } else {
    mask = options.group_mask;
    if ((mask & ~kGroupWholeBody) != 0) {
      throw SdkError("group_mask must be a non-zero subset of ActuatorGroupBit");
    }
    names = mapping::group_names_from_mask(mask);
  }
  const std::string delegate = options.delegate_to.has_value()
                                   ? *options.delegate_to
                                   : (options.delegated ? "shidou_control" : "");
  Json params = Json::object();
  params["group_mask"] = mask;
  Json groups = Json::array();
  for (const std::string& name : names) {
    groups.push_back(Json(name));
  }
  params["groups"] = groups;
  params["ttl_ms"] = options.ttl_ms;
  params["requested_mode"] = static_cast<std::int64_t>(mapping::control_mode_value(options.mode));
  params["display_name"] = options.display_name.value_or(impl_->options.client_name);
  if (!delegate.empty()) {
    params["delegate_to"] = delegate;
  }
  Json response = impl_->rpc_payload("shidou/rpc/lease/acquire_lease", params, nullptr, 5.0);
  if (!response.is_object() || !response.contains("token") || !response.at("token").is_object()) {
    throw SdkError("acquire_lease reply is missing token");
  }
  auto state = std::make_shared<LeaseState>();
  state->connection = impl_->connection;
  state->token = response.at("token");
  state->group_mask = mask;
  state->requested_ttl_ms = options.ttl_ms;
  state->granted_ttl_ms = options.ttl_ms;
  if (response.contains("granted_ttl_ms") && response.at("granted_ttl_ms").is_number()) {
    try {
      const std::int64_t parsed = response.at("granted_ttl_ms").as_int64();
      if (parsed > 0) {
        state->granted_ttl_ms = static_cast<std::uint64_t>(parsed);
      }
    } catch (const std::exception&) {
    }
  }
  state->acquire_params = params;
  state->stop_before_release = options.stop_before_release;
  state->renew_interval_s = options.renew_interval_s > 0.0 ? options.renew_interval_s : 0.3;
  impl_->remember_lease(state);
  state->start();
  return std::unique_ptr<LeaseGuard>(new LeaseGuard(std::move(state)));
}

std::unique_ptr<LeaseGuard> RobotClient::acquire_control_group(const std::string& group,
                                                               std::uint64_t ttl_ms) {
  LeaseOptions options;
  options.groups.push_back(group);
  options.ttl_ms = ttl_ms;
  return acquire_control(options);
}

std::unique_ptr<LeaseGuard> RobotClient::acquire_control_mask(std::uint32_t group_mask,
                                                              std::uint64_t ttl_ms) {
  LeaseOptions options;
  options.group_mask = group_mask;
  options.ttl_ms = ttl_ms;
  return acquire_control(options);
}

Json RobotClient::enable_motion(const LeaseGuard& lease, double timeout_s) {
  return enable_motion(lease, std::string(), timeout_s);
}

Json RobotClient::enable_motion(const LeaseGuard& lease, const std::string& mode,
                                double timeout_s) {
  Json token = lease_any(lease).token;
  Json params = Json::object();
  params["group_mask"] = lease.group_mask();
  if (!mode.empty()) {
    params["initial_mode"] = static_cast<std::int64_t>(mapping::control_mode_value(mode));
  }
  return impl_->rpc_payload("shidou/rpc/motion/enable", params, &token, timeout_s);
}

Json RobotClient::disable_motion(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/motion/disable", Json::object(), nullptr, timeout_s);
}

Json RobotClient::disable_motion_group(const std::string& group, bool immediate, double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  return disable_motion_mask(mask, immediate, timeout_s);
}

Json RobotClient::disable_motion_mask(std::uint32_t group_mask, bool immediate, double timeout_s) {
  if ((group_mask & ~kGroupWholeBody) != 0) {
    throw SdkError("group_mask must be a subset of ActuatorGroupBit");
  }
  Json params = Json::object();
  if (group_mask != 0) {
    params["group_mask"] = group_mask;
  }
  if (immediate) {
    params["immediate"] = true;
  }
  return impl_->rpc_payload("shidou/rpc/motion/disable", params, nullptr, timeout_s);
}

Json RobotClient::clear_fault(const std::string& reason, double timeout_s) {
  Json params = Json::object();
  params["reason"] = reason;
  return impl_->rpc_payload("shidou/rpc/motion/clear_fault", params, nullptr, timeout_s);
}

Json RobotClient::clear_group_fault(const std::string& group, const std::string& reason,
                                    double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  return clear_group_fault_mask(mask, reason, timeout_s);
}

Json RobotClient::clear_group_fault_mask(std::uint32_t group_mask, const std::string& reason,
                                         double timeout_s) {
  if (group_mask == 0 || (group_mask & ~kGroupWholeBody) != 0) {
    throw SdkError("group_mask must be a non-zero subset of ActuatorGroupBit");
  }
  Json params = Json::object();
  params["group_mask"] = group_mask;
  params["reason"] = reason;
  return impl_->rpc_payload("shidou/rpc/motion/clear_group_fault", params, nullptr, timeout_s);
}

Json RobotClient::switch_mode(const LeaseGuard& lease, const std::string& group,
                              const std::string& mode, double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  return switch_mode_mask(lease, mapping::group_mask_from_name(group_name), mode, timeout_s);
}

Json RobotClient::switch_mode_mask(const LeaseGuard& lease, std::uint32_t group_mask,
                                   const std::string& mode, double timeout_s) {
  if (group_mask == 0 || (group_mask & ~kGroupWholeBody) != 0) {
    throw SdkError("group_mask must be a non-zero subset of ActuatorGroupBit");
  }
  Json token = lease_for_group(lease, group_mask).token;
  Json params = Json::object();
  params["group_mask"] = group_mask;
  params["target_mode"] = static_cast<std::int64_t>(mapping::control_mode_value(mode));
  return impl_->rpc_payload("shidou/rpc/motion/switch_mode", params, &token, timeout_s);
}

Json RobotClient::stop_group(const LeaseGuard& lease, const std::string& group,
                             double timeout_s) {
  std::string group_name;
  std::uint32_t required = 0;
  if (!group.empty()) {
    group_name = normalize_group_name(group);
    required = mapping::group_mask_from_name(group_name);
  }
  Json token = lease_for_group(lease, required).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  return impl_->rpc_payload("shidou/rpc/control/stop", params, &token, timeout_s);
}

Json RobotClient::enter_damping(const LeaseGuard& lease, const std::string& group, double kd,
                                double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["enable"] = true;
  params["kd"] = kd;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/damping_enter", params, &token, timeout_s);
}

Json RobotClient::exit_damping(const LeaseGuard& lease, const std::string& group,
                               double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["enable"] = false;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/damping_exit", params, &token, timeout_s);
}

Json RobotClient::enter_policy(const LeaseGuard& lease, const std::string& group,
                               const std::string& app_id, double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["app_id"] = app_id;
  params["enable"] = true;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/policy_activate", params, &token, timeout_s);
}

Json RobotClient::exit_policy(const LeaseGuard& lease, const std::string& group,
                              const std::string& app_id, double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["app_id"] = app_id;
  params["enable"] = false;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/policy_activate", params, &token, timeout_s);
}

Json RobotClient::enter_maintenance(const std::string& submode, const std::string& reason,
                                    double timeout_s) {
  std::string key = trim_copy(submode);
  for (char& ch : key) {
    if (ch >= 'a' && ch <= 'z') {
      ch = static_cast<char>(ch - 'a' + 'A');
    }
  }
  Json params = Json::object();
  params["submode"] = key;
  params["reason"] = reason;
  return impl_->rpc_payload("shidou/rpc/motion/enter_maintenance", params, nullptr, timeout_s);
}

Json RobotClient::exit_maintenance(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/motion/exit_maintenance", Json::object(), nullptr,
                            timeout_s);
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::mit(
    std::uint32_t motor_id, double pos, double kp, double kd, double vel, double tau_ff,
    std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "MIT", pos, vel, tau_ff, kp, kd, std::move(limits)};
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::csp(
    std::uint32_t motor_id, double pos, double vel_ff, double tau_ff,
    std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "CSP", pos, vel_ff, tau_ff, 0.0, 0.0, std::move(limits)};
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::pp(
    std::uint32_t motor_id, double pos, std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "PP", pos, 0.0, 0.0, 0.0, 0.0, std::move(limits)};
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::vel(
    std::uint32_t motor_id, double vel, double tau_ff, std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "VEL", 0.0, vel, tau_ff, 0.0, 0.0, std::move(limits)};
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::torque(
    std::uint32_t motor_id, double tau, std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "MIT", 0.0, 0.0, tau, 0.0, 0.0, std::move(limits)};
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::damping(
    std::uint32_t motor_id, double kd, std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "DAMPING", 0.0, 0.0, 0.0, 0.0, kd, std::move(limits)};
}

RobotClient::ActuatorTarget RobotClient::ActuatorTarget::zero_torque(
    std::uint32_t motor_id, std::optional<MotionLimits> limits) {
  return ActuatorTarget{motor_id, "ZERO_TORQUE", 0.0, 0.0, 0.0, 0.0, 0.0, std::move(limits)};
}

std::optional<RobotClient::GroupCapability> RobotClient::Capabilities::group(
    const std::string& name) const {
  const std::string key = normalize_group_name(name);
  for (const auto& entry : groups) {
    if (normalize_group_name(entry.group_name) == key) {
      return entry;
    }
  }
  if (key == "dual_arm") {
    const auto left = group("left_arm");
    const auto right = group("right_arm");
    if (!left.has_value() || !right.has_value()) {
      return std::nullopt;
    }
    auto intersect = [](const std::vector<std::string>& a, const std::vector<std::string>& b) {
      std::vector<std::string> out;
      for (const std::string& item : a) {
        if (std::find(b.begin(), b.end(), item) != b.end()) {
          out.push_back(item);
        }
      }
      return out;
    };
    GroupCapability synth;
    synth.group_bit = kGroupDualArm;
    synth.group_name = "dual_arm";
    synth.supported_modes = intersect(left->supported_modes, right->supported_modes);
    synth.bumpless_modes = intersect(left->bumpless_modes, right->bumpless_modes);
    auto has_mode = [&](const std::string& mode) {
      return std::find(synth.supported_modes.begin(), synth.supported_modes.end(), mode) !=
             synth.supported_modes.end();
    };
    if (has_mode(left->default_mode)) {
      synth.default_mode = left->default_mode;
    } else if (has_mode(right->default_mode)) {
      synth.default_mode = right->default_mode;
    } else if (!synth.supported_modes.empty()) {
      synth.default_mode = synth.supported_modes.front();
    } else {
      synth.default_mode = "UNSPECIFIED";
    }
    synth.has_brake = left->has_brake && right->has_brake;
    synth.joints = left->joints;
    synth.joints.insert(synth.joints.end(), right->joints.begin(), right->joints.end());
    return synth;
  }
  return std::nullopt;
}

RobotClient::Capabilities RobotClient::get_capabilities(double timeout_s) {
  const Json payload =
      impl_->rpc_payload("shidou/rpc/motion/capabilities", Json::object(), nullptr, timeout_s);
  auto mode_name = [](const Json& v) -> std::string {
    if (v.is_string()) {
      return v.as_string();
    }
    const std::int32_t code = mapping::control_mode_value(v);
    switch (code) {
      case 1: return "MIT";
      case 2: return "CSP";
      case 3: return "PP";
      case 4: return "VEL";
      case 5: return "ZERO_TORQUE";
      case 6: return "DAMPING";
      default: return "UNSPECIFIED";
    }
  };
  Capabilities caps;
  if (!payload.is_object()) {
    return caps;
  }
  if (payload.contains("model_code")) {
    caps.model_code = payload.at("model_code").as_string_or("");
  }
  if (payload.contains("variant")) {
    caps.variant = payload.at("variant").as_string_or("");
  }
  if (payload.contains("groups") && payload.at("groups").is_array()) {
    for (const Json& g : payload.at("groups").as_array()) {
      if (!g.is_object()) continue;
      GroupCapability gc;
      if (g.contains("group_bit") && g.at("group_bit").is_number()) {
        gc.group_bit = static_cast<std::uint32_t>(std::max<std::int64_t>(0, g.at("group_bit").as_int64()));
      }
      if (g.contains("group_name")) gc.group_name = g.at("group_name").as_string_or("");
      if (g.contains("default_mode")) gc.default_mode = mode_name(g.at("default_mode"));
      if (g.contains("has_brake") && g.at("has_brake").is_bool()) gc.has_brake = g.at("has_brake").as_bool();
      if (g.contains("supported_modes") && g.at("supported_modes").is_array()) {
        for (const Json& m : g.at("supported_modes").as_array()) gc.supported_modes.push_back(mode_name(m));
      }
      if (g.contains("bumpless_modes") && g.at("bumpless_modes").is_array()) {
        for (const Json& m : g.at("bumpless_modes").as_array()) gc.bumpless_modes.push_back(mode_name(m));
      }
      if (g.contains("joints") && g.at("joints").is_array()) {
        for (const Json& j : g.at("joints").as_array()) {
          if (!j.is_object()) continue;
          JointCapability jc;
          if (j.contains("motor_id") && j.at("motor_id").is_number()) {
            jc.motor_id = static_cast<std::uint32_t>(std::max<std::int64_t>(0, j.at("motor_id").as_int64()));
          }
          if (j.contains("joint_name")) jc.joint_name = j.at("joint_name").as_string_or("");
          if (j.contains("group_name")) jc.group_name = j.at("group_name").as_string_or("");
          if (j.contains("driver")) jc.driver = j.at("driver").as_string_or("");
          if (j.contains("has_brake") && j.at("has_brake").is_bool()) jc.has_brake = j.at("has_brake").as_bool();
          if (j.contains("continuous") && j.at("continuous").is_bool()) jc.continuous = j.at("continuous").as_bool();
          auto rd = [&](const char* k) -> double {
            return (j.contains(k) && j.at(k).is_number()) ? j.at(k).as_double() : 0.0;
          };
          jc.soft_lower = rd("soft_lower");
          jc.soft_upper = rd("soft_upper");
          jc.max_vel = rd("max_vel");
          jc.max_torque = rd("max_torque");
          jc.default_accel = rd("default_accel");
          jc.default_mit_kp = rd("default_mit_kp");
          jc.default_mit_kd = rd("default_mit_kd");
          jc.mit_kp_max = rd("mit_kp_max");
          jc.mit_kd_max = rd("mit_kd_max");
          gc.joints.push_back(std::move(jc));
        }
      }
      caps.groups.push_back(std::move(gc));
    }
  }
  return caps;
}

Json RobotClient::send_actuators(const LeaseGuard& lease, const std::string& group,
                                 const std::vector<ActuatorTarget>& items, std::uint64_t sequence,
                                 double timeout_s) {
  if (items.empty()) {
    throw SdkError("items must not be empty");
  }
  const std::string group_name = normalize_group_name(group);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json wire_items = Json::array();
  for (const ActuatorTarget& item : items) {
    Json obj = Json::object();
    obj["motor_id"] = static_cast<std::int64_t>(item.motor_id);
    obj["mode"] = item.mode;
    obj["target_pos"] = item.target_pos;
    obj["target_vel"] = item.target_vel;
    obj["target_tau"] = item.target_tau;
    obj["kp"] = item.kp;
    obj["kd"] = item.kd;
    double max_accel = 0.0;
    if (item.limits.has_value()) {
      Json lim = Json::object();
      if (item.limits->max_vel.has_value()) lim["max_vel"] = *item.limits->max_vel;
      if (item.limits->max_accel.has_value()) {
        lim["max_accel"] = *item.limits->max_accel;
        max_accel = *item.limits->max_accel;
      }
      if (item.limits->max_decel.has_value()) lim["max_decel"] = *item.limits->max_decel;
      if (item.limits->max_jerk.has_value()) lim["max_jerk"] = *item.limits->max_jerk;
      if (item.limits->max_torque.has_value()) lim["max_torque"] = *item.limits->max_torque;
      if (!lim.as_object().empty()) {
        obj["limits"] = std::move(lim);
      }
    }
    obj["max_accel"] = max_accel;
    wire_items.push_back(std::move(obj));
  }
  const std::uint64_t seq = sequence != 0 ? sequence : impl_->next_sequence("act:" + group_name);
  Json payload = Json::object();
  payload["sequence"] = seq;
  payload["sender_mono_ns"] = mapping::monotonic_now_ns();
  payload["group_mask"] = mask;
  payload["items"] = std::move(wire_items);
  return publish_with_token(impl_->connection, "shidou/motion/command/" + group_name, payload,
                            &token, timeout_s);
}

Json RobotClient::send_actuators_nowait(const LeaseGuard& lease, const std::string& group,
                                        const std::vector<ActuatorTarget>& items,
                                        std::uint64_t sequence) {
  if (items.empty()) {
    throw SdkError("items must not be empty");
  }
  const std::string group_name = normalize_group_name(group);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json wire_items = Json::array();
  for (const ActuatorTarget& item : items) {
    Json obj = Json::object();
    obj["motor_id"] = static_cast<std::int64_t>(item.motor_id);
    obj["mode"] = item.mode;
    obj["target_pos"] = item.target_pos;
    obj["target_vel"] = item.target_vel;
    obj["target_tau"] = item.target_tau;
    obj["kp"] = item.kp;
    obj["kd"] = item.kd;
    double max_accel = 0.0;
    if (item.limits.has_value()) {
      Json lim = Json::object();
      if (item.limits->max_vel.has_value()) lim["max_vel"] = *item.limits->max_vel;
      if (item.limits->max_accel.has_value()) {
        lim["max_accel"] = *item.limits->max_accel;
        max_accel = *item.limits->max_accel;
      }
      if (item.limits->max_decel.has_value()) lim["max_decel"] = *item.limits->max_decel;
      if (item.limits->max_jerk.has_value()) lim["max_jerk"] = *item.limits->max_jerk;
      if (item.limits->max_torque.has_value()) lim["max_torque"] = *item.limits->max_torque;
      if (!lim.as_object().empty()) {
        obj["limits"] = std::move(lim);
      }
    }
    obj["max_accel"] = max_accel;
    wire_items.push_back(std::move(obj));
  }
  const std::uint64_t seq = sequence != 0 ? sequence : impl_->next_sequence("act:" + group_name);
  Json payload = Json::object();
  payload["sequence"] = seq;
  payload["sender_mono_ns"] = mapping::monotonic_now_ns();
  payload["group_mask"] = mask;
  payload["items"] = std::move(wire_items);
  return publish_nowait_with_token(impl_->connection, "shidou/motion/command/" + group_name,
                                   payload, &token);
}

Json RobotClient::stream_joints(const LeaseGuard& lease,
                                const shidou::v1::JointAngleTarget& target,
                                const std::string& group, double timeout_s) {
  std::string group_name = group.empty() ? target.planning_group : group;
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  group_name = normalize_group_name(group_name);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  std::uint64_t sequence = target.sequence;
  if (sequence == 0) {
    sequence = impl_->next_sequence("joint:" + group_name);
  }
  const std::uint64_t sender =
      target.sender_mono_ns != 0 ? target.sender_mono_ns : mapping::monotonic_now_ns();
  Json payload = mapping::joint_angle_target_to_json(target, sequence, sender);
  if (!payload.contains("planning_group") || payload.at("planning_group").as_string_or("").empty()) {
    payload["planning_group"] = group_name;
  }
  return publish_with_token(impl_->connection, "shidou/control/joint/target/" + group_name, payload,
                            &token, timeout_s);
}

Json RobotClient::stream_joints_nowait(const LeaseGuard& lease,
                                       const shidou::v1::JointAngleTarget& target,
                                       const std::string& group) {
  std::string group_name = group.empty() ? target.planning_group : group;
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  group_name = normalize_group_name(group_name);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  std::uint64_t sequence = target.sequence;
  if (sequence == 0) {
    sequence = impl_->next_sequence("joint:" + group_name);
  }
  const std::uint64_t sender =
      target.sender_mono_ns != 0 ? target.sender_mono_ns : mapping::monotonic_now_ns();
  Json payload = mapping::joint_angle_target_to_json(target, sequence, sender);
  if (!payload.contains("planning_group") || payload.at("planning_group").as_string_or("").empty()) {
    payload["planning_group"] = group_name;
  }
  return publish_nowait_with_token(impl_->connection, "shidou/control/joint/target/" + group_name,
                                   payload, &token);
}

Json RobotClient::move_joints(const LeaseGuard& lease,
                              const shidou::v1::JointAngleTarget& target,
                              const std::string& group, double timeout_s) {
  std::string group_name = group.empty() ? target.planning_group : group;
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  group_name = normalize_group_name(group_name);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  std::uint64_t sequence = target.sequence;
  if (sequence == 0) {
    sequence = impl_->next_sequence("joint_rpc:" + group_name);
  }
  const std::uint64_t sender =
      target.sender_mono_ns != 0 ? target.sender_mono_ns : mapping::monotonic_now_ns();
  Json params = mapping::joint_angle_target_to_json(target, sequence, sender);
  if (!params.contains("planning_group") || params.at("planning_group").as_string_or("").empty()) {
    params["planning_group"] = group_name;
  }
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/set_joint_angles", params, &token, timeout_s);
}

Json RobotClient::stream_pose(const LeaseGuard& lease,
                              const shidou::v1::CartesianTarget& target,
                              const std::string& group, double timeout_s) {
  std::string group_name = group.empty() ? target.planning_group : group;
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  group_name = normalize_group_name(group_name);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  std::uint64_t sequence = target.sequence;
  if (sequence == 0) {
    sequence = impl_->next_sequence("cartesian:" + group_name);
  }
  const std::uint64_t sender =
      target.sender_mono_ns != 0 ? target.sender_mono_ns : mapping::monotonic_now_ns();
  Json payload = mapping::cartesian_target_to_json(target, sequence, sender);
  if (!payload.contains("planning_group") || payload.at("planning_group").as_string_or("").empty()) {
    payload["planning_group"] = group_name;
  }
  return publish_with_token(impl_->connection, "shidou/control/cartesian/target/" + group_name,
                            payload, &token, timeout_s);
}

Json RobotClient::stream_pose_nowait(const LeaseGuard& lease,
                                     const shidou::v1::CartesianTarget& target,
                                     const std::string& group) {
  std::string group_name = group.empty() ? target.planning_group : group;
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  group_name = normalize_group_name(group_name);
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  std::uint64_t sequence = target.sequence;
  if (sequence == 0) {
    sequence = impl_->next_sequence("cartesian:" + group_name);
  }
  const std::uint64_t sender =
      target.sender_mono_ns != 0 ? target.sender_mono_ns : mapping::monotonic_now_ns();
  Json payload = mapping::cartesian_target_to_json(target, sequence, sender);
  if (!payload.contains("planning_group") || payload.at("planning_group").as_string_or("").empty()) {
    payload["planning_group"] = group_name;
  }
  return publish_nowait_with_token(impl_->connection,
                                   "shidou/control/cartesian/target/" + group_name, payload,
                                   &token);
}

Json RobotClient::enter_teach(const LeaseGuard& lease, const std::string& group,
                              double damping_scale, double timeout_s) {
  std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["enable"] = true;
  params["damping_scale"] = damping_scale;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/teach_enter", params, &token, timeout_s);
}

Json RobotClient::exit_teach(const LeaseGuard& lease, const std::string& group, double timeout_s) {
  std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["enable"] = false;
  params["damping_scale"] = 1.0;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/teach_exit", params, &token, timeout_s);
}

Json RobotClient::enter_servo(const LeaseGuard& lease, const std::string& group,
                              const std::string& ee_frame, double max_linear_vel,
                              double max_angular_vel, double timeout_s) {
  std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["ee_frame"] = ee_frame;
  params["enable"] = true;
  params["max_linear_vel"] = max_linear_vel;
  params["max_angular_vel"] = max_angular_vel;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/cartesian_servo_enter", params, &token, timeout_s);
}

Json RobotClient::exit_servo(const LeaseGuard& lease, const std::string& group,
                             const std::string& ee_frame, double timeout_s) {
  std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["ee_frame"] = ee_frame;
  params["enable"] = false;
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/cartesian_servo_exit", params, &token, timeout_s);
}

Json RobotClient::get_action_status(const std::string& action_id, double timeout_s) {
  Json params = Json::object();
  params["action_id"] = action_id;
  return impl_->rpc_payload("shidou/rpc/action/status", params, nullptr, timeout_s);
}

Json RobotClient::cancel_action(const std::string& action_id, double timeout_s) {
  Json params = Json::object();
  params["action_id"] = action_id;
  return impl_->rpc_payload("shidou/rpc/action/cancel", params, nullptr, timeout_s);
}

Json RobotClient::list_active_actions(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/action/list_active", Json::object(), nullptr, timeout_s);
}

Json RobotClient::get_tcp_pose(const std::string& group, const std::string& base_frame,
                               const std::string& ee_frame, double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  (void)mapping::group_mask_from_name(group_name);
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["base_frame"] = base_frame;
  params["ee_frame"] = ee_frame;
  return impl_->rpc_payload("shidou/rpc/control/get_tcp_pose", params, nullptr, timeout_s);
}

Json RobotClient::compute_fk(const std::string& group, const std::vector<double>& positions,
                             const std::string& base_frame, const std::string& ee_frame,
                             double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  (void)mapping::group_mask_from_name(group_name);
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["base_frame"] = base_frame;
  params["ee_frame"] = ee_frame;
  Json pos = Json::array();
  for (double v : positions) {
    pos.push_back(v);
  }
  params["positions"] = std::move(pos);
  return impl_->rpc_payload("shidou/rpc/control/compute_fk", params, nullptr, timeout_s);
}

Json RobotClient::compute_ik(const std::string& group, const shidou::v1::Pose& target_pose,
                             const std::vector<double>& seed_positions,
                             const std::string& base_frame, const std::string& ee_frame,
                             double timeout_s) {
  const std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  (void)mapping::group_mask_from_name(group_name);
  Json params = Json::object();
  params["planning_group"] = group_name;
  params["base_frame"] = base_frame;
  params["ee_frame"] = ee_frame;
  Json pose_json = Json::object();
  Json pos_json = Json::object();
  if (target_pose.position.has_value()) {
    pos_json["x"] = target_pose.position->x;
    pos_json["y"] = target_pose.position->y;
    pos_json["z"] = target_pose.position->z;
  } else {
    pos_json["x"] = 0.0;
    pos_json["y"] = 0.0;
    pos_json["z"] = 0.0;
  }
  Json ori_json = Json::object();
  if (target_pose.orientation.has_value()) {
    ori_json["x"] = target_pose.orientation->x;
    ori_json["y"] = target_pose.orientation->y;
    ori_json["z"] = target_pose.orientation->z;
    ori_json["w"] = target_pose.orientation->w;
  } else {
    ori_json["x"] = 0.0;
    ori_json["y"] = 0.0;
    ori_json["z"] = 0.0;
    ori_json["w"] = 1.0;
  }
  pose_json["position"] = std::move(pos_json);
  pose_json["orientation"] = std::move(ori_json);
  params["target_pose"] = std::move(pose_json);
  if (!seed_positions.empty()) {
    Json seed = Json::array();
    for (double v : seed_positions) {
      seed.push_back(v);
    }
    params["seed_positions"] = std::move(seed);
  }
  return impl_->rpc_payload("shidou/rpc/control/compute_ik", params, nullptr, timeout_s);
}

Json RobotClient::move_preset(const LeaseGuard& lease, const std::string& group,
                              const std::string& preset, double vel_scale, double timeout_s) {
  std::string group_name = normalize_group_name(group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  shidou::v1::MovePresetRequest request;
  request.planning_group = group_name;
  request.preset_name = preset;
  request.velocity_scale = vel_scale;
  Json params = mapping::move_preset_to_json(request);
  params["group_mask"] = mask;
  return impl_->rpc_payload("shidou/rpc/control/move_preset", params, &token, timeout_s);
}

Json RobotClient::set_gripper(const LeaseGuard& lease,
                              const shidou::v1::SetGripperRequest& request, double timeout_s) {
  Json token = lease_for_group(lease, kGroupGrippers).token;
  Json params = mapping::set_gripper_to_json(request);
  params["group_mask"] = kGroupGrippers;
  return impl_->rpc_payload("shidou/rpc/control/set_gripper", params, &token, timeout_s);
}

Json RobotClient::set_lift(const LeaseGuard& lease, double height_m, double max_vel_mps,
                           double timeout_s) {
  Json token = lease_for_group(lease, kGroupLift).token;
  Json params = Json::object();
  params["height_m"] = height_m;
  params["max_vel_mps"] = max_vel_mps;
  params["group_mask"] = kGroupLift;
  return impl_->rpc_payload("shidou/rpc/control/set_lift", params, &token, timeout_s);
}

Json RobotClient::stream_chassis_velocity(const LeaseGuard& lease, double vx, double wz,
                                          std::uint32_t hold_ms, double timeout_s) {
  Json token = lease_for_group(lease, kGroupChassis).token;
  Json payload = Json::object();
  payload["sequence"] = impl_->next_sequence("chassis");
  payload["sender_mono_ns"] = mapping::monotonic_now_ns();
  payload["linear_x_mps"] = vx;
  payload["angular_z_rps"] = wz;
  payload["hold_ms"] = hold_ms;
  return publish_with_token(impl_->connection, "shidou/control/chassis/vel", payload, &token,
                            timeout_s);
}

Json RobotClient::stream_chassis_velocity_nowait(const LeaseGuard& lease, double vx, double wz,
                                                 std::uint32_t hold_ms) {
  Json token = lease_for_group(lease, kGroupChassis).token;
  Json payload = Json::object();
  payload["sequence"] = impl_->next_sequence("chassis");
  payload["sender_mono_ns"] = mapping::monotonic_now_ns();
  payload["linear_x_mps"] = vx;
  payload["angular_z_rps"] = wz;
  payload["hold_ms"] = hold_ms;
  return publish_nowait_with_token(impl_->connection, "shidou/control/chassis/vel", payload,
                                   &token);
}

Json RobotClient::move_pose(const LeaseGuard& lease,
                            const shidou::v1::CartesianMoveSingleRequest& request,
                            double timeout_s) {
  std::string group_name = normalize_group_name(request.planning_group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = mapping::cartesian_move_single_to_json(request);
  if (!params.contains("planning_group") || params.at("planning_group").as_string_or("").empty()) {
    params["planning_group"] = group_name;
  }
  params["group_mask"] = mask;
  drop_zero_scale(params, "velocity_scale");
  drop_zero_scale(params, "accel_scale");
  return impl_->rpc_payload("shidou/rpc/control/cartesian_move_single", params, &token, timeout_s);
}

Json RobotClient::move_waypoints(const LeaseGuard& lease,
                                 const shidou::v1::CartesianMoveMultiRequest& request,
                                 double timeout_s) {
  std::string group_name = normalize_group_name(request.planning_group);
  if (group_name.empty()) {
    throw SdkError("an actuator group name is required");
  }
  const std::uint32_t mask = mapping::group_mask_from_name(group_name);
  Json token = lease_for_group(lease, mask).token;
  Json params = mapping::cartesian_move_multi_to_json(request);
  if (!params.contains("planning_group") || params.at("planning_group").as_string_or("").empty()) {
    params["planning_group"] = group_name;
  }
  params["group_mask"] = mask;
  drop_zero_scale(params, "accel_scale");
  drop_zero_scale(params, "jerk_scale");
  if (params.contains("waypoints") && params.at("waypoints").is_array()) {
    for (Json& waypoint : params["waypoints"].as_array()) {
      drop_zero_scale(waypoint, "velocity_scale");
    }
  }
  return impl_->rpc_payload("shidou/rpc/control/cartesian_move_multi", params, &token, timeout_s);
}

Json RobotClient::estop(const std::string& reason, double timeout_s) {
  Json payload = Json::object();
  payload["reason"] = reason;
  payload["source"] = impl_->options.client_name;
  return publish_with_token(impl_->connection, "shidou/safety/estop", payload, nullptr, timeout_s);
}

Json RobotClient::get_snapshot(double timeout_s) {
  return mapping::snapshot_payload(impl_->rpc_payload("shidou/rpc/telemetry/get_snapshot",
                                                      Json::object(), nullptr, timeout_s));
}

shidou::v1::RobotGlobalState RobotClient::get_global_state(double timeout_s) {
  Json payload = get_snapshot(timeout_s);
  return mapping::global_state_from_payload(payload, &impl_->hello_ack, nullptr);
}

Json RobotClient::get_fault_history(std::uint32_t limit, double timeout_s) {
  Json params = Json::object();
  params["limit"] = limit;
  return impl_->rpc_payload("shidou/rpc/telemetry/get_fault_history", params, nullptr, timeout_s);
}

Json RobotClient::get_diagnostics(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/telemetry/get_diagnostics", Json::object(), nullptr,
                            timeout_s);
}

Json RobotClient::list_sensors(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/sensor/list_sensors", Json::object(), nullptr, timeout_s);
}

Json RobotClient::list_controllers(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/control/list_controllers", Json::object(), nullptr,
                            timeout_s);
}

Json RobotClient::get_identity(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/identity/get", Json::object(), nullptr, timeout_s);
}

Json RobotClient::get_ownership(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/lease/get_ownership", Json::object(), nullptr, timeout_s);
}

Json RobotClient::get_gateway_status(double timeout_s) {
  return impl_->rpc_payload("shidou/rpc/gateway/status", Json::object(), nullptr, timeout_s);
}

Json RobotClient::get_forwarded_commands(std::uint32_t limit, double timeout_s) {
  Json params = Json::object();
  params["limit"] = limit;
  return impl_->rpc_payload("shidou/rpc/gateway/forwarded_commands", params, nullptr, timeout_s);
}

AssetSyncResult RobotClient::sync_assets(std::optional<std::uint16_t> https_port,
                                            double timeout_s) {
  if (!impl_->options.cache_dir.has_value() || impl_->options.cache_dir->empty()) {
    throw AssetError("cache_dir is required to cache model assets");
  }
  const std::uint16_t port = https_port.value_or(impl_->options.https_port);
  TlsClientOptions tls;
  tls.cert_path = impl_->options.cert_path.value_or("");
  tls.cert_fingerprint = impl_->options.cert_fingerprint;
  tls.device_ca_path = impl_->options.device_ca.value_or("");
  if (tls.device_ca_path.empty()) {
    tls.device_ca_path = impl_->options.ca_cert.value_or("");
  }
  if (tls.device_ca_path.empty()) {
    tls.device_ca_path = env_non_empty("SHIDOU_DEVICE_CA");
  }
  if (tls.device_ca_path.empty()) {
    tls.device_ca_path = env_non_empty("SHIDOU_CA_CERT");
  }
  if (tls.device_ca_path.empty()) {
    tls.device_ca_path = env_non_empty("SHIDOU_DEVICE_CA_CERT");
  }
  tls.tofu = impl_->options.tofu || impl_->options.trust_on_first_use || env_flag("SHIDOU_TLS_TOFU");
  tls.allow_dev_tofu = impl_->options.allow_dev_tofu || env_flag("SHIDOU_TLS_ALLOW_DEV_TOFU");
  tls.tofu_store = impl_->options.tofu_store.value_or("");
  if (tls.tofu_store.empty()) {
    tls.tofu_store = env_non_empty("SHIDOU_TOFU_STORE");
  }
  if (tls.tofu_store.empty()) {
    tls.tofu_store = env_non_empty("SHIDOU_KNOWN_HOSTS");
  }
  tls.cache_dir = *impl_->options.cache_dir;
  return assets_detail::sync_model_assets(impl_->options.host, port, tls,
                                          *impl_->options.cache_dir, timeout_s,
                                          string_field(impl_->hello_ack, "sn"));
}

}  // namespace shidou::sdk
