#include "dm_imu/rt_utils.hpp"

#include <pthread.h>
#include <sys/mman.h>

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstring>
#include <sstream>
#include <thread>

namespace dm_imu
{

namespace
{

constexpr size_t kMaxPrefaultStack = 128 * 1024;
constexpr size_t kPageSize = 4096;

std::string to_upper(std::string s)
{
  for (char & c : s) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  return s;
}

}  // namespace

int parse_sched_policy(const std::string & name) noexcept
{
  const std::string upper = to_upper(name);
  if (upper == "SCHED_FIFO" || upper == "FIFO") {
    return SCHED_FIFO;
  }
  if (upper == "SCHED_RR" || upper == "RR") {
    return SCHED_RR;
  }
  if (upper == "SCHED_OTHER" || upper == "OTHER" || upper == "NORMAL") {
    return SCHED_OTHER;
  }
  return SCHED_FIFO;
}

const char * sched_policy_name(int policy) noexcept
{
  switch (policy) {
    case SCHED_FIFO:
      return "SCHED_FIFO";
    case SCHED_RR:
      return "SCHED_RR";
    case SCHED_OTHER:
      return "SCHED_OTHER";
    default:
      return "UNKNOWN";
  }
}

RtResult lock_process_memory(bool enable)
{
  RtResult res;
  if (!enable) {
    res.mlock_ok = true;
    res.mlock_msg = "mlockall disabled by configuration";
    return res;
  }

  if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
    res.mlock_ok = true;
    res.mlock_msg = "mlockall(MCL_CURRENT | MCL_FUTURE) succeeded";
  } else {
    const int err = errno;
    res.mlock_ok = false;
    std::ostringstream oss;
    oss << "mlockall failed: " << std::strerror(err) << " (errno=" << err
        << "). Continuing without memory lock; grant CAP_IPC_LOCK / "
        << "ulimit -l unlimited (or Docker --cap-add=IPC_LOCK --ulimit memlock=-1) to enable.";
    res.mlock_msg = oss.str();
  }
  return res;
}

void prefault_thread_stack(size_t bytes) noexcept
{
  const size_t clamped = std::min(bytes, kMaxPrefaultStack);
  if (clamped == 0) {
    return;
  }
  volatile unsigned char stack_buf[kMaxPrefaultStack];
  for (size_t i = 0; i < clamped; i += kPageSize) {
    stack_buf[i] = 0;
  }
  stack_buf[clamped - 1] = 0;
  (void)stack_buf[clamped - 1];
}

RtResult configure_current_thread_rt(const RtConfig & cfg)
{
  RtResult res;

  // Set thread name (max 15 chars + NUL on Linux).
  if (!cfg.thread_name.empty()) {
    std::string truncated = cfg.thread_name.substr(0, 15);
    pthread_setname_np(pthread_self(), truncated.c_str());
  }

  // Prefault stack before entering RT scheduling.
  if (cfg.prefault_stack_bytes > 0) {
    prefault_thread_stack(cfg.prefault_stack_bytes);
  }

  // Configure CPU affinity if requested.
  if (cfg.cpu_affinity >= 0) {
    const unsigned int hw_cores = std::thread::hardware_concurrency();
    if (hw_cores > 0 && static_cast<unsigned int>(cfg.cpu_affinity) >= hw_cores) {
      res.affinity_ok = false;
      std::ostringstream oss;
      oss << "Requested cpu_affinity=" << cfg.cpu_affinity
          << " out of range [0, " << (hw_cores - 1) << "]";
      res.affinity_msg = oss.str();
    } else {
      cpu_set_t cpuset;
      CPU_ZERO(&cpuset);
      CPU_SET(cfg.cpu_affinity, &cpuset);
      const int rc = pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
      if (rc == 0) {
        res.affinity_ok = true;
        res.affinity_msg = "Pinned thread to CPU core " + std::to_string(cfg.cpu_affinity);
      } else {
        res.affinity_ok = false;
        res.affinity_msg = std::string("pthread_setaffinity_np failed: ") + std::strerror(rc);
      }
    }
  } else {
    res.affinity_ok = true;
    res.affinity_msg = "CPU affinity not pinned";
  }

  // Configure RT scheduling policy & priority.
  if (!cfg.enable_rt || cfg.sched_policy == SCHED_OTHER) {
    res.sched_ok = true;
    res.sched_msg = "Real-time scheduling disabled (using SCHED_OTHER)";
    return res;
  }

  const int min_prio = sched_get_priority_min(cfg.sched_policy);
  const int max_prio = sched_get_priority_max(cfg.sched_policy);
  if (min_prio < 0 || max_prio < 0) {
    res.sched_ok = false;
    res.sched_msg = std::string("Invalid scheduling policy ") + sched_policy_name(cfg.sched_policy);
    return res;
  }

  const int clamped_prio = std::clamp(cfg.priority, min_prio, max_prio);
  sched_param param{};
  param.sched_priority = clamped_prio;

  const int rc = pthread_setschedparam(pthread_self(), cfg.sched_policy, &param);
  if (rc == 0) {
    res.sched_ok = true;
    std::ostringstream oss;
    oss << "Configured " << sched_policy_name(cfg.sched_policy)
        << " with priority " << clamped_prio;
    res.sched_msg = oss.str();
  } else {
    res.sched_ok = false;
    std::ostringstream oss;
    oss << "pthread_setschedparam(" << sched_policy_name(cfg.sched_policy)
        << ", prio=" << clamped_prio << ") failed: " << std::strerror(rc)
        << " (errno=" << rc << "). Falling back to SCHED_OTHER; grant CAP_SYS_NICE / "
        << "rtprio limits (or Docker --cap-add=SYS_NICE --ulimit rtprio=99) to enable.";
    res.sched_msg = oss.str();
  }

  return res;
}

}  // namespace dm_imu
