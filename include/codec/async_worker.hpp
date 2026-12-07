#pragma once
#include <vision/frame/bounded_queue.hpp>
#include <vision/core/component_diagnostics.hpp>
#include <functional>
#include <thread>
#include <iostream>
#include <atomic>
namespace vision::detail
{
  // 每个编解码实例一个有界 worker，队列容量为 3，满时拒收新任务。
  // handler 必须使用有限等待；回调异常会转为可查询错误并停止继续接收。
  template <class T>
  class AsyncWorker
  {
  public:
    ~AsyncWorker() { stop(); }
    /**
     * @brief 创建容量为 3 的队列及唯一消费线程，顺序调用 handler。
     * @param handler 处理单帧的函数；捕获对象必须存活到 stop 完成。
     * @return 已启动时返回 InvalidState；worker 内异常转换为后续可查询的 Status。
     * @details 编码错误后停止接收，剩余排队项不再编码但仍完成 pending 计数回收。
     */
    Status start(std::function<Status(T)> handler)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (thread_.joinable())
        return {StatusCode::InvalidState, "codec already started"};
      queue_ = std::make_unique<BoundedQueue<T>>(3);
      status_ = {};
      accepting_ = true;
      pending_ = 0;
      processing_ns_ = 0;
      submitted_ = 0;
      completed_ = 0;
      rejected_ = 0;
      thread_ = std::thread([this, handler = std::move(handler)]
                            {
      while (true) {
        auto item = queue_->pop(std::chrono::milliseconds(50));
        if (!item.ok()) { if (item.status.code == StatusCode::Timeout) continue; break; }
        Status result = status();
        const auto begin = std::chrono::steady_clock::now();
        try { if (result.ok()) result = handler(std::move(*item.value)); }
        catch (const std::exception& e) { result = {StatusCode::BackendError, e.what()}; }
        catch (...) { result = {StatusCode::InternalError, "codec callback/worker exception"}; }
        processing_ns_ += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-begin).count();
        { std::lock_guard<std::mutex> guard(mutex_);
          if (!result.ok()) { status_ = result; accepting_ = false; queue_->close(); std::clog << "CODEC_ERROR " << result.message << '\n'; }
          else ++completed_;
          --pending_; }
        drained_.notify_all();
      } });
      return {};
    }
    /**
     * @brief 非阻塞提交一帧，成功后所有权转交队列。
     * @return 队列满返回 Backpressure；成功仅代表入队，不代表硬件编码完成。
     */
    Status submit(T input)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!status_.ok())
        return status_;
      if (!accepting_)
        return {StatusCode::InvalidState, "codec not accepting"};
      auto result = queue_->push(std::move(input));
      if (result.ok())
      {
        ++pending_;
        ++submitted_;
      }
      else if (result.code == StatusCode::Backpressure)
        ++rejected_;
      return result;
    }
    // 等待已接收任务（包含执行中的任务）全部结束，不向 MPP 发送 EOS。
    /** @brief 最多等 8 秒让 pending 归零；超时不会强制终止底层正在执行的操作。 */
    Status flush()
    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (!drained_.wait_for(lock, std::chrono::seconds(8), [this]
                             { return pending_ == 0; }))
        return {StatusCode::Timeout, "codec flush timeout"};
      return status_;
    }
    // 关闭入队、处理剩余任务并 join；禁止在自己的回调线程里 join 自己。
    /** @brief 关闭队列并等待 worker 退出；只能从 worker 之外调用。 */
    Status stop()
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        accepting_ = false;
        if (queue_)
          queue_->close();
      }
      if (thread_.joinable())
      {
        if (thread_.get_id() == std::this_thread::get_id())
          return {StatusCode::InvalidState, "stop codec outside callback"};
        thread_.join();
      }
      return status();
    }
    /** @brief 加锁读取 worker 状态，供采集线程及时发现异步失败。 */
    Status status() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return status_;
    }
    uint64_t processingNs() const noexcept { return processing_ns_.load(); }
    ComponentDiagnostics diagnostics(std::string implementation, bool hardware) const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ComponentDiagnostics d;
      d.implementation = std::move(implementation);
      d.hardware = hardware;
      d.status = status_;
      d.submitted = submitted_;
      d.completed = completed_;
      d.rejected = rejected_;
      d.processing_ns = processing_ns_.load();
      return d;
    }

  private:
    mutable std::mutex mutex_;
    std::condition_variable drained_;
    std::unique_ptr<BoundedQueue<T>> queue_;
    std::thread thread_;
    bool accepting_ = false;
    size_t pending_ = 0;
    uint64_t submitted_ = 0, completed_ = 0, rejected_ = 0;
    Status status_;
    std::atomic<uint64_t> processing_ns_{0};
  };
}
