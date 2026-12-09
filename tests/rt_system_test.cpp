#include "kinova_lowlevel/rt_system.h"

#include <gtest/gtest.h>
#include <pthread.h>
#include <sched.h>

#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

using namespace kinova;
TEST(RtSystem, ReportPopulated) {
  auto rep = enable_rt({});  // may fail to set FIFO w/o privilege; must NOT throw
  EXPECT_GE(rep.policy, 0);
  auto u = read_usage();
  (void)u;  // counters readable, no crash
  EXPECT_FALSE(introspect().empty());
}

namespace {
// A thread that idles until released, so raise_thread() has a live target.
struct IdleThread {
  std::mutex m;
  std::condition_variable cv;
  bool done = false;
  std::thread t{[this] {
    std::unique_lock<std::mutex> lk(m);
    cv.wait(lk, [this] { return done; });
  }};
  ~IdleThread() {
    {
      std::lock_guard<std::mutex> lk(m);
      done = true;
    }
    cv.notify_one();
    t.join();
  }
};

cpu_set_t affinity(pthread_t t) {
  cpu_set_t set;
  CPU_ZERO(&set);
  EXPECT_EQ(pthread_getaffinity_np(t, sizeof(set), &set), 0);
  return set;
}

int first_cpu(const cpu_set_t& set) {
  for (int c = 0; c < CPU_SETSIZE; ++c)
    if (CPU_ISSET(c, &set)) return c;
  return -1;
}
}  // namespace

// Priority 0 is invalid for SCHED_FIFO whatever the privilege, so this pins down "the CPU is
// pinned only if the priority took" deterministically.
TEST(RtSystem, RaiseThreadDoesNotPinWhenThePriorityFails) {
  IdleThread idle;
  const pthread_t h = idle.t.native_handle();
  const cpu_set_t before = affinity(h);
  if (CPU_COUNT(&before) < 2) GTEST_SKIP() << "pinning to the only CPU changes nothing";
  const std::string err = raise_thread(h, 0, first_cpu(before));
  EXPECT_NE(err.find("SCHED_FIFO failed"), std::string::npos) << err;
  const cpu_set_t after = affinity(h);
  EXPECT_TRUE(CPU_EQUAL(&before, &after));
}

// With RT privilege the thread ends up FIFO on exactly `cpu`; without it (CI) the call reports
// the failure and leaves the thread where it was.
TEST(RtSystem, RaiseThreadSetsFifoThenPins) {
  IdleThread idle;
  const pthread_t h = idle.t.native_handle();
  const cpu_set_t before = affinity(h);
  const int cpu = first_cpu(before);
  const std::string err = raise_thread(h, 1, cpu);
  int policy = -1;
  sched_param p{};
  ASSERT_EQ(pthread_getschedparam(h, &policy, &p), 0);
  const cpu_set_t after = affinity(h);
  if (err.empty()) {
    EXPECT_EQ(policy, SCHED_FIFO);
    EXPECT_EQ(p.sched_priority, 1);
    EXPECT_EQ(CPU_COUNT(&after), 1);
    EXPECT_TRUE(CPU_ISSET(cpu, &after));
  } else {
    EXPECT_NE(err.find("SCHED_FIFO failed"), std::string::npos) << err;
    EXPECT_NE(policy, SCHED_FIFO);
    EXPECT_TRUE(CPU_EQUAL(&before, &after));
  }
}

// The RT core leaves the affinity before the priority is tried, so this holds with or without
// RT privilege: every other allowed core stays, the RT core goes.
TEST(RtSystem, RaiseSharedThreadTakesTheRtCoreOut) {
  IdleThread idle;
  const pthread_t h = idle.t.native_handle();
  const cpu_set_t before = affinity(h);
  if (CPU_COUNT(&before) < 2) GTEST_SKIP() << "needs a second CPU to move to";
  const int rt_cpu = first_cpu(before);
  const std::string err = raise_shared_thread(h, 1, rt_cpu);
  cpu_set_t expected = before;
  CPU_CLR(rt_cpu, &expected);
  const cpu_set_t after = affinity(h);
  EXPECT_TRUE(CPU_EQUAL(&expected, &after));
  int policy = -1;
  sched_param p{};
  ASSERT_EQ(pthread_getschedparam(h, &policy, &p), 0);
  if (err.empty()) {
    EXPECT_EQ(policy & ~SCHED_RESET_ON_FORK, SCHED_FIFO);
    EXPECT_EQ(p.sched_priority, 1);
  } else {
    EXPECT_NE(err.find("SCHED_FIFO failed"), std::string::npos) << err;
    EXPECT_NE(policy & ~SCHED_RESET_ON_FORK, SCHED_FIFO);
  }
}

// Raising a thread whose only core is the RT loop's would put a FIFO thread behind the RT loop
// on its own core; refuse and leave the thread exactly as it was.
TEST(RtSystem, RaiseSharedThreadRefusesAThreadPinnedToTheRtCore) {
  IdleThread idle;
  const pthread_t h = idle.t.native_handle();
  cpu_set_t one;
  CPU_ZERO(&one);
  const int rt_cpu = first_cpu(affinity(h));
  CPU_SET(rt_cpu, &one);
  ASSERT_EQ(pthread_setaffinity_np(h, sizeof(one), &one), 0);
  const std::string err = raise_shared_thread(h, 1, rt_cpu);
  EXPECT_NE(err.find("only allowed CPU"), std::string::npos) << err;
  const cpu_set_t after = affinity(h);
  EXPECT_TRUE(CPU_EQUAL(&one, &after));
  int policy = -1;
  sched_param p{};
  ASSERT_EQ(pthread_getschedparam(h, &policy, &p), 0);
  EXPECT_EQ(policy, SCHED_OTHER);
}

// A thread the raised one starts (a backend callback spawning a worker) must not inherit FIFO.
// Read from inside each thread with sched_getscheduler(0): glibc's pthread_getschedparam can
// report a policy it copied from the parent at creation rather than the kernel's.
TEST(RtSystem, RaiseSharedThreadsChildrenStartNormal) {
  int raised = -1, child = -1;
  std::string err;
  std::thread t([&] {
    err = raise_shared_thread(pthread_self(), 1, -1);
    raised = sched_getscheduler(0);
    std::thread c([&] { child = sched_getscheduler(0); });
    c.join();
  });
  t.join();
  if (!err.empty()) GTEST_SKIP() << "no RT privilege: " << err;
  EXPECT_EQ(raised & ~SCHED_RESET_ON_FORK, SCHED_FIFO);
  EXPECT_EQ(child, SCHED_OTHER);
}
