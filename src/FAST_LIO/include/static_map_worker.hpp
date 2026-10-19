#pragma once
#include "static_map.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <chrono>

namespace fastlio_static {
struct Scan {
    Point origin;
    std::vector<Point> points;
    double stamp = 0;
};
// Only the worker owns/mutates the map. A slow map update cannot block EKF/TF.
// Two pending scans bound memory; overload is exposed rather than hidden.
class Worker {
public:
    using Callback = std::function<void(const Map&, const Stats&, const Scan&)>;
    Worker(Config cfg, Callback cb) : map_(cfg), callback_(std::move(cb)),
                                     thread_([this] { run(); }) {}
    ~Worker() { stop(); }
    Worker(const Worker&) = delete;
    Worker& operator=(const Worker&) = delete;
    void submit(Scan scan) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_ || error_) return;
            if (queue_.size() >= 2) { queue_.pop_front(); ++dropped_; }
            queue_.push_back(std::move(scan));
        }
        ready_.notify_one();
    }
    void stop() {
        { std::lock_guard<std::mutex> lock(mutex_); stopping_ = true; }
        ready_.notify_one();
        if (thread_.joinable()) thread_.join();
    }
    // Call after stop(), including before final export and ROS destruction.
    const Map& map() const { return map_; }
    std::exception_ptr error() const { return error_; }
    bool failed() const { return failed_.load(); }
    std::size_t dropped() const { return dropped_.load(); }
private:
    void run() {
        try {
            while (true) {
                Scan scan;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
                    if (queue_.empty() && stopping_) break;
                    scan = std::move(queue_.front()); queue_.pop_front();
                }
                const auto start = std::chrono::steady_clock::now();
                auto stats = map_.update(scan.origin, scan.points, scan.stamp);
                stats.update_ms = std::chrono::duration<double,std::milli>(
                    std::chrono::steady_clock::now()-start).count();
                if (stats.accepted) callback_(map_, stats, scan);
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            error_ = std::current_exception();
            failed_ = true;
        }
    }
    Map map_;
    Callback callback_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<Scan> queue_;
    bool stopping_ = false;
    std::exception_ptr error_;
    std::atomic<std::size_t> dropped_{0};
    std::atomic<bool> failed_{false};
    std::thread thread_;
};
} // namespace fastlio_static
