#pragma once
#include <cstdint>
#include <mutex>

namespace msimu {

/**
 * @brief Thread-safe singleton clock.
 *
 * Keeps a global timestamp in nanoseconds and the last dt in nanoseconds.
 * Mirrors the Python Singleton + Clock pattern.
 */
class Clock {
public:
  static Clock & instance()
  {
    static Clock inst;
    return inst;
  }

  // Disallow copy / move
  Clock(const Clock &) = delete;
  Clock & operator=(const Clock &) = delete;

  int64_t getTime() const
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return time_;
  }

  void setTime(int64_t t)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    time_ = t;
  }

  int64_t getDeltaT() const
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return deltaT_;
  }

  void setDeltaT(int64_t dt)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    deltaT_ = dt;
  }

private:
  Clock() : time_(0), deltaT_(0) {}

  mutable std::mutex mutex_;
  int64_t time_;
  int64_t deltaT_;
};

}  // namespace msimu
