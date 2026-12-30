#ifndef DM_IMU__DM_SERIAL_HPP_
#define DM_IMU__DM_SERIAL_HPP_

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "dm_imu/dm_protocol.hpp"
#include "dm_imu/rt_utils.hpp"
#include "dm_imu/usb_serial_discovery.hpp"

namespace dm_imu
{

struct SerialConfig
{
  std::string port{"/dev/ttyACM0"};  // Specific path or "auto" / ""
  int baudrate{921600};

  // USB auto-reconnect and port discovery settings
  bool auto_reconnect{true};
  bool wait_for_device_on_startup{true};
  bool verify_protocol_on_connect{true};
  int probe_timeout_ms{300};
  int probe_min_frames{2};
  int disconnect_timeout_ms{1000};
  int reconnect_interval_ms{500};
  int poll_timeout_ms{50};

  // Optional strict USB device filter (empty fields = wildcard)
  UsbFingerprint usb_filter{};

  // Linux real-time thread settings
  RtConfig rt_config{};

  // Optional custom candidate enumerator (defaults to Linux /dev + /sys discovery).
  std::function<std::vector<UsbDeviceInfo>(
      const std::string &, const UsbFingerprint &, const UsbFingerprint &)>
  candidate_provider{};
};

struct ImuSnapshot
{
  std::array<float, 3> acc{0.0f, 0.0f, 0.0f};
  std::array<float, 3> gyro{0.0f, 0.0f, 0.0f};
  std::array<float, 3> euler_deg{0.0f, 0.0f, 0.0f};
  bool has_acc{false};
  bool has_gyro{false};
  bool has_euler{false};
  int64_t steady_ns{0};
  int64_t system_ns{0};
  uint64_t sequence{0};
};

struct SerialStats
{
  ParserStats parser{};
  uint64_t bytes_read{0};
  uint64_t disconnect_count{0};
  uint64_t reconnect_count{0};
  bool connected{false};
  std::string active_port;
  UsbDeviceInfo active_device{};
};

enum class LogLevel
{
  Info,
  Warn,
  Error
};

/// POSIX USB-CDC serial driver with:
/// - Real-time reader thread (SCHED_FIFO / CPU affinity / stack prefault / zero-alloc hot loop)
/// - Event-driven poll() I/O (zero busy-waiting)
/// - Automatic USB disconnect detection (POLLHUP/POLLERR/EOF/watchdog) and smart reconnection
///   across changing /dev/ttyACM* / /dev/ttyUSB* ports using USB fingerprinting + protocol probing.
class DmSerial
{
public:
  using SampleCallback = std::function<void (const ImuSnapshot &)>;
  using LogCallback = std::function<void (LogLevel, const std::string &)>;

  explicit DmSerial(const SerialConfig & config);
  ~DmSerial();

  DmSerial(const DmSerial &) = delete;
  DmSerial & operator=(const DmSerial &) = delete;

  /// Set callback invoked whenever a new Euler (RID 0x03) frame updates the snapshot.
  /// Must be fast and non-blocking (e.g. signal a condition variable), as it runs on the RT thread.
  void set_sample_callback(SampleCallback cb);

  /// Set callback for lifecycle/RT/reconnect diagnostics (not called on hot frame path).
  void set_log_callback(LogCallback cb);

  /// Start the driver and launch the RT reader thread.
  /// If `wait_for_device_on_startup` is false and no valid IMU is found, returns false.
  bool start();

  /// Stop the reader thread and close the serial port cleanly.
  void stop();

  /// Thread-safe snapshot of latest IMU readings.
  ImuSnapshot get_snapshot() const;

  /// Thread-safe copy of driver statistics and connection state.
  SerialStats get_stats() const;

  bool is_connected() const noexcept {return connected_.load(std::memory_order_acquire);}
  std::string last_error() const;

private:
  int open_and_configure_fd(const std::string & path, std::string & err_out) noexcept;
  int probe_candidate(
    const UsbDeviceInfo & candidate,
    bool verify_protocol,
    std::string & err_out);
  bool try_connect_any(bool is_reconnect);
  void close_active_fd() noexcept;
  void reader_loop();
  void handle_frame(const DmFrame & frame);
  bool interruptible_sleep_ms(int ms);
  void emit_log(LogLevel level, const std::string & msg);
  void set_last_error(const std::string & err);

  SerialConfig config_;
  SampleCallback sample_cb_;
  LogCallback log_cb_;

  int fd_{-1};
  DmProtocolParser parser_;
  UsbFingerprint learned_fp_;
  UsbDeviceInfo active_device_;

  std::thread reader_thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> connected_{false};

  std::mutex sleep_mtx_;
  std::condition_variable sleep_cv_;

  mutable std::mutex state_mtx_;
  ImuSnapshot snapshot_{};
  SerialStats stats_{};
  std::string last_error_;

  // Track last valid frame timestamp (CLOCK_MONOTONIC ns) for watchdog.
  int64_t last_frame_steady_ns_{0};
};

}  // namespace dm_imu

#endif  // DM_IMU__DM_SERIAL_HPP_
