#pragma once
#include <chrono>
#include <thread>

#include "kinova_lowlevel/interface/supervisor.h"
namespace kinova::interface {
// Goals and stream opens are refused until the Supervisor has checked the joint
// limits on feedback from the current run (JointLimitsStatus::checked), a few ms
// after the RT loop's first exchange. A test that starts both waits here before it
// sends anything.
inline bool wait_limits_checked(
    Supervisor& sup, std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (!sup.joint_limits_status().checked) {
    if (std::chrono::steady_clock::now() >= end) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return true;
}
}  // namespace kinova::interface
