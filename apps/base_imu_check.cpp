// base_imu_check: are the arm base IMU fields live while the arm is in low-level
// servoing? READ-ONLY: it opens its own UDP session and polls
// BaseCyclic::RefreshFeedback(). It never sends a command, never changes the
// servoing mode, and never touches the TCP control channel, so it cannot move the
// arm or take it from the driver that holds it.
//
// Run it while the live driver holds the arm idle (that is what puts the base in
// low-level servoing). It prints, per IMU channel, how often the value changed
// between polls and the longest run without a change, the mean acceleration
// vector (its direction is gravity in the IMU frame, for the axis check) and the
// base state seen during the run.
//
//   base_imu_check --ip 192.168.1.10 [--seconds 10] [--hz 100]
#include <BaseCyclicClientRpc.h>
#include <RouterClient.h>
#include <SessionManager.h>
#include <TransportClientUdp.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <thread>
#include <vector>

namespace k_api = Kinova::Api;

int main(int argc, char** argv) {
  std::string ip;
  double seconds = 10.0, hz = 100.0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--ip" && i + 1 < argc)
      ip = argv[++i];
    else if (a == "--seconds" && i + 1 < argc)
      seconds = std::stod(argv[++i]);
    else if (a == "--hz" && i + 1 < argc)
      hz = std::stod(argv[++i]);
  }
  if (ip.empty() || hz <= 0.0 || hz > 200.0 || seconds <= 0.0) {
    std::fprintf(stderr,
                 "usage: base_imu_check --ip <arm ip> [--seconds 10] [--hz 100 (max 200)]\n");
    return 2;
  }

  k_api::TransportClientUdp udp;
  udp.connect(ip, 10001);
  k_api::RouterClient router(&udp, [](k_api::KError) {});
  auto sinfo = k_api::Session::CreateSessionInfo();
  sinfo.set_username("admin");
  sinfo.set_password("admin");
  sinfo.set_session_inactivity_timeout(60000);
  sinfo.set_connection_inactivity_timeout(2000);
  k_api::SessionManager sess(&router);
  sess.CreateSession(sinfo);
  k_api::BaseCyclic::BaseCyclicClient cyclic(&router);

  using Sample = std::array<float, 6>;  // ax ay az [m/s^2 as reported], gx gy gz [as reported]
  std::vector<Sample> s;
  std::map<std::string, int> states;
  uint32_t first_frame = 0, last_frame = 0;
  int errors = 0;
  const auto period = std::chrono::duration<double>(1.0 / hz);
  const auto t0 = std::chrono::steady_clock::now();
  auto next = t0;
  while (std::chrono::steady_clock::now() - t0 < std::chrono::duration<double>(seconds)) {
    try {
      const auto fb = cyclic.RefreshFeedback(0, {false, 0, 100});
      const auto& b = fb.base();
      s.push_back({b.imu_acceleration_x(), b.imu_acceleration_y(), b.imu_acceleration_z(),
                   b.imu_angular_velocity_x(), b.imu_angular_velocity_y(),
                   b.imu_angular_velocity_z()});
      ++states[k_api::Common::ArmState_Name(b.active_state())];
      if (s.size() == 1) first_frame = fb.frame_id();
      last_frame = fb.frame_id();
    } catch (const std::exception& e) {
      if (++errors <= 3) std::fprintf(stderr, "RefreshFeedback: %s\n", e.what());
    }
    next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next);
  }
  sess.CloseSession();
  router.SetActivationStatus(false);
  udp.disconnect();

  std::printf("samples %zu, errors %d, feedback frame_id %u -> %u\n", s.size(), errors, first_frame,
              last_frame);
  std::printf("base active_state:");
  for (const auto& [name, n] : states) std::printf(" %s x%d", name.c_str(), n);
  std::printf("\n");
  if (s.size() < 2) {
    std::printf("VERDICT: no feedback\n");
    return 1;
  }
  const char* names[6] = {"acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z"};
  bool live = true;
  std::array<double, 6> mean{};
  std::printf("%-7s %10s %10s %10s %10s %8s %9s\n", "channel", "mean", "std", "min", "max",
              "changed", "max_still");
  for (int c = 0; c < 6; ++c) {
    double sum = 0, sq = 0, lo = s[0][c], hi = s[0][c];
    size_t changed = 0, run = 0, max_run = 0;
    for (size_t i = 0; i < s.size(); ++i) {
      const double v = s[i][c];
      sum += v;
      sq += v * v;
      lo = std::min(lo, v);
      hi = std::max(hi, v);
      if (i > 0 && s[i][c] != s[i - 1][c]) {
        ++changed;
        run = 0;
      } else if (i > 0) {
        max_run = std::max(max_run, ++run);
      }
    }
    mean[c] = sum / s.size();
    const double sd = std::sqrt(std::max(0.0, sq / s.size() - mean[c] * mean[c]));
    const double frac = double(changed) / double(s.size() - 1);
    // Sensor noise alone changes a live channel between almost every pair of polls.
    if (frac < 0.5) live = false;
    std::printf("%-7s %10.4f %10.4f %10.4f %10.4f %7.0f%% %9zu\n", names[c], mean[c], sd, lo, hi,
                100.0 * frac, max_run);
  }
  const double an = std::sqrt(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
  std::printf("|mean acc| = %.4f (9.81 => m/s^2, 1.0 => g)\n", an);
  if (an > 0)
    std::printf("mean acc direction (IMU frame) = [%.3f, %.3f, %.3f]\n", mean[0] / an, mean[1] / an,
                mean[2] / an);
  std::printf("VERDICT: %s\n", live ? "LIVE (every channel changes between polls)"
                                    : "STALE OR DEAD (a channel rarely changes; see 'changed')");
  return live ? 0 : 1;
}
