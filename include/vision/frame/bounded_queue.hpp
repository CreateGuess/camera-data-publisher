#pragma once
#include <vision/core/status.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdexcept>
namespace vision {
enum class DropPolicy { RejectNew, DropOldest };
struct QueueStats { size_t depth = 0, high_water = 0; uint64_t accepted = 0, dropped = 0, rejected = 0; bool closed = false; };
template<class T> class BoundedQueue {
 public:
  explicit BoundedQueue(size_t capacity, DropPolicy policy = DropPolicy::RejectNew)
      : capacity_(capacity), policy_(policy) {
    if (!capacity) throw std::invalid_argument("queue capacity is zero");
  }
  Status push(T item) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (stats_.closed) return {StatusCode::InvalidState, "queue closed"};
    std::optional<T> retired;
    if (queue_.size() == capacity_) {
      if (policy_ == DropPolicy::RejectNew) {
        ++stats_.rejected; return {StatusCode::Backpressure, "queue full"};
      }
      retired.emplace(std::move(queue_.front())); queue_.pop_front(); ++stats_.dropped;
    }
    queue_.push_back(std::move(item)); ++stats_.accepted;
    stats_.depth = queue_.size();
    if (stats_.depth > stats_.high_water) stats_.high_water = stats_.depth;
    lock.unlock(); cv_.notify_one(); // release retired objects outside queue lock
    return {};
  }
  Result<T> pop(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!cv_.wait_for(lock, timeout, [&] { return stats_.closed || !queue_.empty(); }))
      return {{StatusCode::Timeout, "queue timeout"}, {}};
    if (queue_.empty()) return {{StatusCode::InvalidState, "queue closed and drained"}, {}};
    T item = std::move(queue_.front()); queue_.pop_front(); stats_.depth = queue_.size();
    return {{}, std::move(item)};
  }
  void close() { { std::lock_guard<std::mutex> lock(mutex_); stats_.closed = true; } cv_.notify_all(); }
  QueueStats stats() const { std::lock_guard<std::mutex> lock(mutex_); return stats_; }
 private:
  size_t capacity_;
  DropPolicy policy_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<T> queue_;
  QueueStats stats_;
};
}
