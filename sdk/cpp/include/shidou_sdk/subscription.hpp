#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "shidou_sdk/transport.hpp"

namespace shidou::sdk {

inline std::atomic<std::uint64_t>& listener_id_counter() {
  static std::atomic<std::uint64_t> counter{0};
  return counter;
}

template <typename T>
class Subscription : public EventListener, public std::enable_shared_from_this<Subscription<T>> {
 public:
  using Mapper = std::function<T(const Json& payload, const Json& frame)>;
  using Callback = std::function<void(T value)>;

  Subscription(std::string key_expr, Mapper mapper, Callback callback, std::size_t queue_size)
      : key_expr_(std::move(key_expr)),
        listener_id_(listener_id_counter().fetch_add(1, std::memory_order_relaxed) + 1),
        state_(std::make_shared<State>()) {
    if (queue_size < 1) {
      throw SdkError("queue_size must be >= 1");
    }
    state_->max_queue_size = queue_size;
    state_->mapper = std::move(mapper);
    state_->callback = std::move(callback);
  }

  ~Subscription() override { close(); }

  Subscription(const Subscription&) = delete;
  Subscription& operator=(const Subscription&) = delete;

  void attach(const std::shared_ptr<FrameConnection>& connection) {
    connection_ = connection;
    auto self = this->shared_from_this();
    SubscribeInfo info = connection->subscribe_listener(key_expr_, self);
    subscription_id_ = info.subscription_id;
    if (!info.key_expr.empty()) {
      key_expr_ = info.key_expr;
    }
    local_key_expr_ = info.local_key_expr;
    topic_ = info.topic;
    if (state_->callback) {
      state_->thread = std::thread([state = state_] { state->run(); });
    }
  }

  std::uint64_t listener_id() const override { return listener_id_; }

  void push_frame(const Json& frame) override { state_->push(frame); }

  void request_stop() override { state_->request_stop(); }

  std::int64_t id() const { return subscription_id_; }
  const std::string& key_expr() const { return key_expr_; }
  const std::string& local_key_expr() const { return local_key_expr_; }
  const std::string& topic() const { return topic_; }
  bool closed() const { return closed_.load(); }

  std::uint64_t received() const {
    return state_->received.load(std::memory_order_relaxed);
  }
  std::uint64_t dropped() const { return state_->dropped.load(std::memory_order_relaxed); }
  std::uint64_t max_queue_depth() const {
    return state_->max_depth.load(std::memory_order_relaxed);
  }
  std::uint64_t callback_errors() const {
    return state_->callback_errors.load(std::memory_order_relaxed);
  }

  std::size_t queue_depth() const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->queue.size();
  }

  std::optional<T> next_message(double timeout_s) {
    std::optional<Json> frame = state_->pop(timeout_s);
    if (!frame.has_value()) {
      return std::nullopt;
    }
    return map_frame(*frame);
  }

  void close() {
    if (closed_.exchange(true)) {
      return;
    }
    if (subscription_id_ > 0) {
      if (auto connection = connection_.lock()) {
        connection->unsubscribe_listener(subscription_id_, listener_id_);
      }
    }
    state_->request_stop();
    state_->join();
  }

 private:
  struct State {
    std::mutex mutex;
    std::condition_variable cv;
    std::deque<Json> queue;
    std::size_t max_queue_size = 1024;
    bool stopped = false;
    Mapper mapper;
    Callback callback;
    std::thread thread;
    std::atomic<std::uint64_t> received{0};
    std::atomic<std::uint64_t> dropped{0};
    std::atomic<std::uint64_t> max_depth{0};
    std::atomic<std::uint64_t> callback_errors{0};

    void push(const Json& frame) {
      std::lock_guard<std::mutex> lock(mutex);
      if (stopped) {
        return;
      }
      if (queue.size() >= max_queue_size) {
        queue.pop_front();
        dropped.fetch_add(1, std::memory_order_relaxed);
      }
      queue.push_back(frame);
      const std::uint64_t depth = queue.size();
      std::uint64_t previous = max_depth.load(std::memory_order_relaxed);
      while (depth > previous &&
             !max_depth.compare_exchange_weak(previous, depth, std::memory_order_relaxed)) {
      }
      received.fetch_add(1, std::memory_order_relaxed);
      cv.notify_one();
    }

    void run() {
      while (true) {
        std::optional<Json> frame;
        {
          std::unique_lock<std::mutex> lock(mutex);
          cv.wait(lock, [this] { return stopped || !queue.empty(); });
          if (stopped) {
            return;
          }
          frame = std::move(queue.front());
          queue.pop_front();
        }
        if (!callback) {
          continue;
        }
        try {
          Json payload = payload_or_empty(*frame);
          callback(mapper(payload, *frame));
        } catch (...) {
          callback_errors.fetch_add(1, std::memory_order_relaxed);
        }
      }
    }

    void request_stop() {
      {
        std::lock_guard<std::mutex> lock(mutex);
        stopped = true;
      }
      cv.notify_all();
    }

    void join() {
      if (!thread.joinable()) {
        return;
      }
      if (thread.get_id() == std::this_thread::get_id()) {
        thread.detach();
      } else {
        thread.join();
      }
    }

    std::optional<Json> pop(double timeout_s) {
      std::unique_lock<std::mutex> lock(mutex);
      if (queue.empty() && !stopped) {
        if (timeout_s < 0.0) {
          cv.wait(lock, [this] { return stopped || !queue.empty(); });
        } else {
          cv.wait_for(lock, std::chrono::duration<double>(timeout_s),
                      [this] { return stopped || !queue.empty(); });
        }
      }
      if (queue.empty()) {
        return std::nullopt;
      }
      Json frame = std::move(queue.front());
      queue.pop_front();
      return frame;
    }
  };

  T map_frame(const Json& frame) const {
    Json payload = payload_or_empty(frame);
    return state_->mapper(payload, frame);
  }

  std::string key_expr_;
  std::string local_key_expr_;
  std::string topic_;
  std::uint64_t listener_id_;
  std::int64_t subscription_id_ = 0;
  std::weak_ptr<FrameConnection> connection_;
  std::shared_ptr<State> state_;
  std::atomic<bool> closed_{false};
};

}  // namespace shidou::sdk
