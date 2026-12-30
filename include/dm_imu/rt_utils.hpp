#ifndef DM_IMU__RT_UTILS_HPP_
#define DM_IMU__RT_UTILS_HPP_

#include <sched.h>

#include <cstddef>
#include <string>

namespace dm_imu
{

struct RtConfig
{
  bool enable_rt{true};
  int sched_policy{SCHED_FIFO};
  int priority{80};
  int cpu_affinity{-1};  // < 0 disables CPU pinning
  bool lock_memory{true};
  size_t prefault_stack_bytes{64 * 1024};
  std::string thread_name{"dm_imu_rt"};
};

struct RtResult
{
  bool mlock_ok{false};
  std::string mlock_msg;

  bool sched_ok{false};
  std::string sched_msg;

  bool affinity_ok{false};
  std::string affinity_msg;
};

/// Parse scheduling policy string ("SCHED_FIFO", "SCHED_RR", "SCHED_OTHER").
/// Defaults to SCHED_FIFO on unrecognized input.
int parse_sched_policy(const std::string & name) noexcept;

/// Convert scheduling policy integer to readable name.
const char * sched_policy_name(int policy) noexcept;

/// Lock current and future process pages in RAM via mlockall() to avoid RT page faults.
RtResult lock_process_memory(bool enable);

/// Pre-fault stack pages on the calling thread to prevent minor page faults in RT loops.
void prefault_thread_stack(size_t bytes) noexcept;

/// Apply real-time scheduling policy (e.g. SCHED_FIFO), priority, CPU affinity,
/// thread name, and stack prefaulting to the calling thread.
/// Gracefully degrades with diagnostic messages when lacking Linux privileges.
RtResult configure_current_thread_rt(const RtConfig & cfg);

}  // namespace dm_imu

#endif  // DM_IMU__RT_UTILS_HPP_
