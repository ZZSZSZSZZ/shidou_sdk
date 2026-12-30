#include "shidou_bridge/sim_loopback.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace shidou::bridge {
namespace {

using sdk::Json;

#ifdef _WIN32
using socket_t = SOCKET;
constexpr socket_t kInvalidSocket = INVALID_SOCKET;
#else
using socket_t = int;
constexpr socket_t kInvalidSocket = -1;
#endif

constexpr std::size_t kMaxLineBytes = 8U * 1024U * 1024U;

void ensure_sockets_ready() {
#ifdef _WIN32
  static std::once_flag once;
  std::call_once(once, [] {
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
      throw BridgeError("WSAStartup failed for loopback transport");
    }
  });
#endif
}

std::string last_socket_error_text() {
#ifdef _WIN32
  return "winsock error " + std::to_string(static_cast<int>(WSAGetLastError()));
#else
  return std::strerror(errno);
#endif
}

void close_socket(socket_t sock) {
  if (sock == kInvalidSocket) {
    return;
  }
#ifdef _WIN32
  ::closesocket(sock);
#else
  ::close(sock);
#endif
}

void shutdown_socket(socket_t sock) {
  if (sock == kInvalidSocket) {
    return;
  }
#ifdef _WIN32
  ::shutdown(sock, SD_BOTH);
#else
  ::shutdown(sock, SHUT_RDWR);
#endif
}

int send_flags() {
#ifdef MSG_NOSIGNAL
  return MSG_NOSIGNAL;
#else
  return 0;
#endif
}

std::string line_of(const Json& frame) { return frame.dump() + "\n"; }

Json ok_frame(bool has_id, std::uint64_t id, const Json& data) {
  Json frame = Json::object();
  frame["type"] = "ok";
  frame["id"] = has_id ? Json(id) : Json(nullptr);
  frame["data"] = data;
  return frame;
}

Json error_frame(bool has_id, std::uint64_t id, const std::string& code,
                 const std::string& message) {
  Json frame = Json::object();
  frame["type"] = "error";
  frame["id"] = has_id ? Json(id) : Json(nullptr);
  frame["code"] = code;
  frame["message"] = message;
  return frame;
}

std::vector<std::string> split_segments(const std::string& text) {
  std::vector<std::string> segments;
  std::size_t start = 0;
  while (true) {
    const std::size_t slash = text.find('/', start);
    if (slash == std::string::npos) {
      segments.push_back(text.substr(start));
      break;
    }
    segments.push_back(text.substr(start, slash - start));
    start = slash + 1;
  }
  return segments;
}

}  // namespace

bool topic_matches(const std::string& pattern, const std::string& topic) {
  if (pattern.empty() || topic.empty()) {
    return false;
  }
  const std::vector<std::string> pattern_segments = split_segments(pattern);
  const std::vector<std::string> topic_segments = split_segments(topic);
  const bool has_glob = !pattern_segments.empty() && pattern_segments.back() == "**";
  const std::size_t fixed_count = has_glob ? pattern_segments.size() - 1 : pattern_segments.size();
  if (has_glob) {
    if (topic_segments.size() <= fixed_count) {
      return false;
    }
  } else if (topic_segments.size() != fixed_count) {
    return false;
  }
  for (std::size_t i = 0; i < fixed_count; ++i) {
    const std::string& part = pattern_segments[i];
    if (part == "**") {
      return false;
    }
    if (part == "*") {
      if (topic_segments[i].empty()) {
        return false;
      }
      continue;
    }
    if (part != topic_segments[i]) {
      return false;
    }
  }
  return true;
}

struct LoopbackServer::Impl {
  struct Connection {
    std::string id;
    socket_t socket = kInvalidSocket;
    std::mutex write_mutex;
    std::mutex sub_mutex;
    std::set<std::string> subscriptions;
    std::atomic<bool> closed{false};
    std::thread reader;
  };

  std::string bind_host;
  std::uint16_t requested_port = 0;
  std::string actual_host;
  std::uint16_t actual_port = 0;
  socket_t listen_socket = kInvalidSocket;
  std::atomic<bool> running{false};
  std::atomic<bool> ever_started{false};
  std::thread accept_thread;

  mutable std::mutex handler_mutex;
  LoopbackHandler handler;

  mutable std::mutex connections_mutex;
  std::map<std::string, std::shared_ptr<Connection>> connections;
  std::vector<std::shared_ptr<Connection>> all_connections;
  std::uint64_t next_connection_seq = 0;

  std::atomic<std::uint64_t> connections_total{0};
  std::atomic<std::uint64_t> frames_received{0};
  std::atomic<std::uint64_t> broadcasts{0};
  std::atomic<std::uint64_t> dropped{0};

  Impl(std::string host, std::uint16_t port)
      : bind_host(std::move(host)), requested_port(port), actual_host(bind_host) {}

  bool send_line(const std::shared_ptr<Connection>& conn, const std::string& payload) {
    std::lock_guard<std::mutex> lock(conn->write_mutex);
    if (conn->closed.load() || conn->socket == kInvalidSocket) {
      return false;
    }
    const char* data = payload.data();
    std::size_t remaining = payload.size();
    while (remaining > 0) {
      const int chunk = static_cast<int>(std::min<std::size_t>(remaining, 65536U));
      const int sent = ::send(conn->socket, data, chunk, send_flags());
      if (sent <= 0) {
        conn->closed.store(true);
        shutdown_socket(conn->socket);
        return false;
      }
      data += sent;
      remaining -= static_cast<std::size_t>(sent);
    }
    return true;
  }

  void cleanup_connection(const std::shared_ptr<Connection>& conn) {
    {
      std::lock_guard<std::mutex> lock(conn->write_mutex);
      if (!conn->closed.load()) {
        conn->closed.store(true);
        shutdown_socket(conn->socket);
      }
      if (conn->socket != kInvalidSocket) {
        close_socket(conn->socket);
        conn->socket = kInvalidSocket;
      }
    }
    std::lock_guard<std::mutex> lock(connections_mutex);
    connections.erase(conn->id);
  }

  void handle_line(const std::shared_ptr<Connection>& conn, const std::string& line) {
    frames_received.fetch_add(1, std::memory_order_relaxed);
    Json parsed;
    try {
      parsed = Json::parse(line);
    } catch (const std::exception& exc) {
      send_line(conn, line_of(error_frame(false, 0, "invalid_json", exc.what())));
      return;
    }
    if (!parsed.is_object()) {
      send_line(conn, line_of(error_frame(false, 0, "invalid_request",
                                           "request frame must be a JSON object")));
      return;
    }
    LoopbackRequest request;
    request.connection_id = conn->id;
    request.body = parsed;
    if (parsed.contains("id") && parsed.at("id").is_number()) {
      try {
        if (parsed.at("id").storage().index() == 3) {
          request.id = parsed.at("id").as_uint64();
        } else {
          const std::int64_t signed_id = parsed.at("id").as_int64();
          if (signed_id >= 0) {
            request.id = static_cast<std::uint64_t>(signed_id);
            request.has_id = true;
          }
        }
        if (parsed.at("id").storage().index() == 3) {
          request.has_id = true;
        }
      } catch (const std::exception&) {
        request.has_id = false;
      }
    }
    if (parsed.contains("op") && parsed.at("op").is_string()) {
      request.op = parsed.at("op").as_string();
    }
    if (request.op.empty()) {
      send_line(conn, line_of(error_frame(request.has_id, request.id, "invalid_request",
                                           "request requires a string op")));
      return;
    }
    LoopbackHandler current;
    {
      std::lock_guard<std::mutex> lock(handler_mutex);
      current = handler;
    }
    if (!current) {
      send_line(conn, line_of(error_frame(request.has_id, request.id, "internal_error",
                                           "loopback handler is not installed")));
      return;
    }
    try {
      const Json data = current(request);
      send_line(conn, line_of(ok_frame(request.has_id, request.id,
                                       data.is_null() ? Json::object() : data)));
    } catch (const AdapterError& exc) {
      send_line(conn, line_of(error_frame(request.has_id, request.id, exc.code(), exc.what())));
    } catch (const std::exception& exc) {
      send_line(conn, line_of(error_frame(request.has_id, request.id, "internal_error",
                                           exc.what())));
    }
  }

  void reader_loop(const std::shared_ptr<Connection>& conn) {
    std::string buffer;
    std::vector<char> chunk(4096);
    while (!conn->closed.load()) {
      fd_set read_fds;
      FD_ZERO(&read_fds);
      FD_SET(conn->socket, &read_fds);
      timeval timeout{};
      timeout.tv_sec = 0;
      timeout.tv_usec = 100000;
      const int ready =
          ::select(static_cast<int>(conn->socket + 1), &read_fds, nullptr, nullptr, &timeout);
      if (ready < 0) {
        break;
      }
      if (ready == 0) {
        continue;
      }
      const int received = ::recv(conn->socket, chunk.data(), static_cast<int>(chunk.size()), 0);
      if (received <= 0) {
        break;
      }
      buffer.append(chunk.data(), static_cast<std::size_t>(received));
      if (buffer.size() > kMaxLineBytes) {
        send_line(conn, line_of(error_frame(false, 0, "frame_too_large",
                                             "request frame exceeds size limit")));
        break;
      }
      std::size_t newline = std::string::npos;
      while ((newline = buffer.find('\n')) != std::string::npos) {
        std::string line = buffer.substr(0, newline);
        buffer.erase(0, newline + 1);
        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }
        if (line.empty()) {
          continue;
        }
        handle_line(conn, line);
        if (conn->closed.load()) {
          break;
        }
      }
    }
    cleanup_connection(conn);
  }

  void accept_loop() {
    while (running.load()) {
      fd_set read_fds;
      FD_ZERO(&read_fds);
      FD_SET(listen_socket, &read_fds);
      timeval timeout{};
      timeout.tv_sec = 0;
      timeout.tv_usec = 100000;
      const int ready =
          ::select(static_cast<int>(listen_socket + 1), &read_fds, nullptr, nullptr, &timeout);
      if (ready <= 0) {
        continue;
      }
      sockaddr_storage address{};
      socklen_t length = sizeof(address);
      const socket_t client =
          ::accept(listen_socket, reinterpret_cast<sockaddr*>(&address), &length);
      if (client == kInvalidSocket) {
        if (!running.load()) {
          break;
        }
        continue;
      }
      auto conn = std::make_shared<Connection>();
      conn->socket = client;
      {
        std::lock_guard<std::mutex> lock(connections_mutex);
        conn->id = "conn-" + std::to_string(++next_connection_seq);
        connections[conn->id] = conn;
        all_connections.push_back(conn);
      }
      connections_total.fetch_add(1, std::memory_order_relaxed);
      conn->reader = std::thread([this, conn] { reader_loop(conn); });
    }
  }

  void broadcast_message(const std::string& topic, const Json& payload) {
    const std::string line = line_of([&topic, &payload] {
      Json frame = Json::object();
      frame["type"] = "topic";
      frame["topic"] = topic;
      frame["payload"] = payload;
      return frame;
    }());
    broadcasts.fetch_add(1, std::memory_order_relaxed);
    std::vector<std::shared_ptr<Connection>> targets;
    {
      std::lock_guard<std::mutex> lock(connections_mutex);
      targets.reserve(connections.size());
      for (const auto& [id, conn] : connections) {
        (void)id;
        if (!conn->closed.load()) {
          targets.push_back(conn);
        }
      }
    }
    for (const auto& conn : targets) {
      bool matched = false;
      {
        std::lock_guard<std::mutex> lock(conn->sub_mutex);
        for (const std::string& pattern : conn->subscriptions) {
          if (topic_matches(pattern, topic)) {
            matched = true;
            break;
          }
        }
      }
      if (!matched) {
        continue;
      }
      if (!send_line(conn, line)) {
        dropped.fetch_add(1, std::memory_order_relaxed);
      }
    }
  }
};

LoopbackServer::LoopbackServer(std::string bind_host, std::uint16_t bind_port)
    : impl_(std::make_unique<Impl>(std::move(bind_host), bind_port)) {}

LoopbackServer::~LoopbackServer() {
  try {
    stop();
  } catch (...) {
  }
}

void LoopbackServer::set_handler(LoopbackHandler handler) {
  std::lock_guard<std::mutex> lock(impl_->handler_mutex);
  impl_->handler = std::move(handler);
}

void LoopbackServer::start() {
  ensure_sockets_ready();
  if (impl_->running.load()) {
    return;
  }
  addrinfo hints{};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_protocol = IPPROTO_TCP;
  hints.ai_flags = AI_PASSIVE;
  addrinfo* results = nullptr;
  const std::string port_text = std::to_string(impl_->requested_port);
  const char* node = impl_->bind_host.empty() ? nullptr : impl_->bind_host.c_str();
  const int resolved = ::getaddrinfo(node, port_text.c_str(), &hints, &results);
  if (resolved != 0) {
    throw BridgeError("cannot resolve loopback bind host '" + impl_->bind_host + "'");
  }
  socket_t listen_sock = kInvalidSocket;
  std::string last_error = "no address candidates";
  for (addrinfo* entry = results; entry != nullptr; entry = entry->ai_next) {
    const socket_t candidate = ::socket(entry->ai_family, entry->ai_socktype, entry->ai_protocol);
    if (candidate == kInvalidSocket) {
      last_error = last_socket_error_text();
      continue;
    }
#ifndef _WIN32
    int reuse = 1;
    ::setsockopt(candidate, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#endif
    if (::bind(candidate, entry->ai_addr, static_cast<int>(entry->ai_addrlen)) != 0) {
      last_error = last_socket_error_text();
      close_socket(candidate);
      continue;
    }
    if (::listen(candidate, 16) != 0) {
      last_error = last_socket_error_text();
      close_socket(candidate);
      continue;
    }
    listen_sock = candidate;
    break;
  }
  ::freeaddrinfo(results);
  if (listen_sock == kInvalidSocket) {
    throw BridgeError("cannot bind loopback transport on " + impl_->bind_host + ":" +
                      port_text + ": " + last_error);
  }
  sockaddr_storage local{};
  socklen_t local_len = sizeof(local);
  std::uint16_t assigned_port = impl_->requested_port;
  if (::getsockname(listen_sock, reinterpret_cast<sockaddr*>(&local), &local_len) == 0 &&
      local.ss_family == AF_INET) {
    assigned_port = ntohs(reinterpret_cast<sockaddr_in*>(&local)->sin_port);
  }
  impl_->listen_socket = listen_sock;
  impl_->actual_port = assigned_port;
  impl_->running.store(true);
  impl_->ever_started.store(true);
  impl_->accept_thread = std::thread([impl = impl_.get()] { impl->accept_loop(); });
}

void LoopbackServer::stop() {
  if (!impl_->ever_started.exchange(false)) {
    return;
  }
  impl_->running.store(false);
  if (impl_->accept_thread.joinable()) {
    impl_->accept_thread.join();
  }
  if (impl_->listen_socket != kInvalidSocket) {
    close_socket(impl_->listen_socket);
    impl_->listen_socket = kInvalidSocket;
  }
  std::vector<std::shared_ptr<Impl::Connection>> connections;
  {
    std::lock_guard<std::mutex> lock(impl_->connections_mutex);
    connections = impl_->all_connections;
  }
  for (const auto& conn : connections) {
    std::lock_guard<std::mutex> lock(conn->write_mutex);
    conn->closed.store(true);
    shutdown_socket(conn->socket);
  }
  for (const auto& conn : connections) {
    if (conn->reader.joinable()) {
      conn->reader.join();
    }
  }
  {
    std::lock_guard<std::mutex> lock(impl_->connections_mutex);
    impl_->connections.clear();
    impl_->all_connections.clear();
  }
}

bool LoopbackServer::running() const { return impl_->running.load(); }

const std::string& LoopbackServer::host() const { return impl_->actual_host; }

std::uint16_t LoopbackServer::port() const { return impl_->actual_port; }

void LoopbackServer::subscribe(const std::string& connection_id, const std::string& pattern) {
  std::shared_ptr<Impl::Connection> conn;
  {
    std::lock_guard<std::mutex> lock(impl_->connections_mutex);
    const auto it = impl_->connections.find(connection_id);
    if (it == impl_->connections.end()) {
      return;
    }
    conn = it->second;
  }
  std::lock_guard<std::mutex> lock(conn->sub_mutex);
  conn->subscriptions.insert(pattern);
}

void LoopbackServer::unsubscribe(const std::string& connection_id, const std::string& pattern) {
  std::shared_ptr<Impl::Connection> conn;
  {
    std::lock_guard<std::mutex> lock(impl_->connections_mutex);
    const auto it = impl_->connections.find(connection_id);
    if (it == impl_->connections.end()) {
      return;
    }
    conn = it->second;
  }
  std::lock_guard<std::mutex> lock(conn->sub_mutex);
  conn->subscriptions.erase(pattern);
}

void LoopbackServer::broadcast(const std::string& topic, const sdk::Json& payload) {
  impl_->broadcast_message(topic, payload);
}

LoopbackServer::Stats LoopbackServer::stats() const {
  Stats result;
  result.connections_total = impl_->connections_total.load();
  result.frames_received = impl_->frames_received.load();
  result.broadcasts = impl_->broadcasts.load();
  result.dropped = impl_->dropped.load();
  {
    std::lock_guard<std::mutex> lock(impl_->connections_mutex);
    result.connections_active = impl_->connections.size();
  }
  return result;
}

}  // namespace shidou::bridge
