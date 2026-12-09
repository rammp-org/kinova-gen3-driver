#pragma once
#include <pthread.h>

#include <system_error>

namespace kinova {
// A mutex with priority inheritance (PTHREAD_PRIO_INHERIT): while a SCHED_FIFO
// thread waits on it, the holder runs at the waiter's priority, so a normal
// thread preempted mid-section cannot stall the waiter for as long as other
// load keeps it off the CPU. std::mutex has no way to ask for this. Use it for
// any lock a raised thread shares with normal threads. Uncontended lock and
// unlock stay in user space. A drop-in for std::lock_guard (BasicLockable);
// not usable with std::condition_variable.
class PiMutex {
 public:
  PiMutex() {
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
    const int err = pthread_mutex_init(&m_, &a);
    pthread_mutexattr_destroy(&a);
    if (err) throw std::system_error(err, std::generic_category(), "PiMutex");
  }
  ~PiMutex() { pthread_mutex_destroy(&m_); }
  PiMutex(const PiMutex&) = delete;
  PiMutex& operator=(const PiMutex&) = delete;

  void lock() noexcept { pthread_mutex_lock(&m_); }
  bool try_lock() noexcept { return pthread_mutex_trylock(&m_) == 0; }
  void unlock() noexcept { pthread_mutex_unlock(&m_); }

 private:
  pthread_mutex_t m_;
};
}  // namespace kinova
