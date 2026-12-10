#pragma once
#include "pipeline.hpp"
#include <chrono>
#include <condition_variable>
#include <thread>

namespace trajectory_pipeline
{

// An offline scheduler for the same step() used by synchronous execution.
// No affinity, realtime priority or host configuration is assumed. The owner
// must stop the playback caller too before destroying/resetting the pipeline.
template <std::size_t Axes, class Engine = Pipeline<Axes>>
class AsyncWorker
{
public:
  AsyncWorker(Engine & pipeline, WorkBudget budget, std::chrono::nanoseconds period)
  : pipeline_(pipeline), budget_(budget), period_(period)
  {
    if (!budget.samples || !budget.work_units || period.count() <= 0)
      throw std::invalid_argument("invalid worker budget or period");
  }
  ~AsyncWorker() { stop(); }
  void start()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (started_) throw std::logic_error("worker is single-use");
    stop_ = false;
    thread_ = std::thread([this] { run(); });
    started_ = true;
  }
  // Lifecycle calls are serialized by the owner, never from the RT callback.
  void stop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    wake_.notify_one();
    if (thread_.joinable()) thread_.join();
  }

private:
  void run()
  {
    auto next = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stop_) {
      lock.unlock();
      pipeline_.step(budget_);
      lock.lock();
      next += period_;
      const auto now = std::chrono::steady_clock::now();
      // Do not burst through missed periods after scheduler stalls.
      if (next < now) next = now + period_;
      wake_.wait_until(lock, next, [this] { return stop_; });
    }
  }
  Engine & pipeline_;
  const WorkBudget budget_;
  const std::chrono::nanoseconds period_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_{}, started_{};
  std::thread thread_;
};
}  // namespace trajectory_pipeline
