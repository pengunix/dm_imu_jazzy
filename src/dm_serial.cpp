#include "dm_imu/dm_serial.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <sstream>

namespace dm_imu
{

namespace
{

int64_t now_steady_ns() noexcept
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

int64_t now_system_ns() noexcept
{
  timespec ts{};
  clock_gettime(CLOCK_REALTIME, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

bool map_baudrate(int baud, speed_t & speed_out) noexcept
{
  switch (baud) {
    case 9600: speed_out = B9600; return true;
    case 19200: speed_out = B19200; return true;
    case 38400: speed_out = B38400; return true;
    case 57600: speed_out = B57600; return true;
    case 115200: speed_out = B115200; return true;
    case 230400: speed_out = B230400; return true;
    case 460800: speed_out = B460800; return true;
    case 500000: speed_out = B500000; return true;
    case 576000: speed_out = B576000; return true;
    case 921600: speed_out = B921600; return true;
    case 1000000: speed_out = B1000000; return true;
    case 1152000: speed_out = B1152000; return true;
    case 1500000: speed_out = B1500000; return true;
    case 2000000: speed_out = B2000000; return true;
    case 2500000: speed_out = B2500000; return true;
    case 3000000: speed_out = B3000000; return true;
    case 3500000: speed_out = B3500000; return true;
    case 4000000: speed_out = B4000000; return true;
    default: return false;
  }
}

}  // namespace

DmSerial::DmSerial(const SerialConfig & config)
: config_(config)
{
}

DmSerial::~DmSerial()
{
  stop();
}

void DmSerial::set_sample_callback(SampleCallback cb)
{
  sample_cb_ = std::move(cb);
}

void DmSerial::set_log_callback(LogCallback cb)
{
  log_cb_ = std::move(cb);
}

void DmSerial::emit_log(LogLevel level, const std::string & msg)
{
  if (log_cb_) {
    log_cb_(level, msg);
  }
}

void DmSerial::set_last_error(const std::string & err)
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  last_error_ = err;
}

std::string DmSerial::last_error() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return last_error_;
}

ImuSnapshot DmSerial::get_snapshot() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return snapshot_;
}

SerialStats DmSerial::get_stats() const
{
  std::lock_guard<std::mutex> lock(state_mtx_);
  return stats_;
}

int DmSerial::open_and_configure_fd(const std::string & path, std::string & err_out) noexcept
{
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    const int err = errno;
    err_out = std::string("open(") + path + ") failed: " + std::strerror(err);
    return -1;
  }

  if (!::isatty(fd)) {
    err_out = path + " is not a TTY device";
    ::close(fd);
    return -1;
  }

  // Request exclusive access so other processes cannot collide on the same serial port.
  if (::ioctl(fd, TIOCEXCL) < 0 && errno != ENOTTY && errno != EINVAL) {
    const int err = errno;
    err_out = std::string("ioctl(TIOCEXCL) on ") + path + " failed: " + std::strerror(err);
    ::close(fd);
    return -1;
  }

  termios tty{};
  if (::tcgetattr(fd, &tty) != 0) {
    const int err = errno;
    err_out = std::string("tcgetattr(") + path + ") failed: " + std::strerror(err);
    ::close(fd);
    return -1;
  }

  ::cfmakeraw(&tty);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSTOPB | PARENB);
  tty.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
  tty.c_cflag |= CS8;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  speed_t speed = B921600;
  if (!map_baudrate(config_.baudrate, speed)) {
    speed = B921600;
  }
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
    const int err = errno;
    err_out = std::string("tcsetattr(") + path + ") failed: " + std::strerror(err);
    ::close(fd);
    return -1;
  }

  // Assert DTR & RTS (required by many STM32 USB-CDC firmwares to enable streaming).
  int modem_bits = 0;
  if (::ioctl(fd, TIOCMGET, &modem_bits) == 0) {
    modem_bits |= (TIOCM_DTR | TIOCM_RTS);
    (void)::ioctl(fd, TIOCMSET, &modem_bits);
  }

  // Best-effort low-latency flag for USB-serial bridges (harmless no-op on CDC-ACM / PTY).
  serial_struct ser_info{};
  if (::ioctl(fd, TIOCGSERIAL, &ser_info) == 0) {
    ser_info.flags |= ASYNC_LOW_LATENCY;
    (void)::ioctl(fd, TIOCSSERIAL, &ser_info);
  }

  ::tcflush(fd, TCIFLUSH);
  return fd;
}

int DmSerial::probe_candidate(
  const UsbDeviceInfo & candidate,
  bool verify_protocol,
  std::string & err_out)
{
  const int fd = open_and_configure_fd(candidate.dev_path, err_out);
  if (fd < 0) {
    return -1;
  }

  if (!verify_protocol) {
    return fd;
  }

  DmProtocolParser probe_parser;
  std::array<uint8_t, 512> buf{};
  int valid_frames = 0;
  const int required_frames = (config_.probe_min_frames > 0) ? config_.probe_min_frames : 1;
  const int64_t deadline_ns =
    now_steady_ns() + static_cast<int64_t>(config_.probe_timeout_ms) * 1000000LL;

  while (!stop_requested_.load(std::memory_order_acquire)) {
    const int64_t remaining_ns = deadline_ns - now_steady_ns();
    if (remaining_ns <= 0) {
      break;
    }

    int wait_ms = static_cast<int>(remaining_ns / 1000000LL);
    if (wait_ms > 50) {
      wait_ms = 50;
    } else if (wait_ms < 1) {
      wait_ms = 1;
    }

    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN | POLLERR | POLLHUP | POLLNVAL;

    const int prc = ::poll(&pfd, 1, wait_ms);
    if (prc < 0) {
      if (errno == EINTR) {
        continue;
      }
      err_out = std::string("poll() failed during probe: ") + std::strerror(errno);
      ::close(fd);
      return -1;
    }

    if (prc == 0) {
      continue;
    }

    if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
      err_out = "Device disconnected during probe";
      ::close(fd);
      return -1;
    }

    if (pfd.revents & POLLIN) {
      const ssize_t n = ::read(fd, buf.data(), buf.size());
      if (n == 0) {
        err_out = "EOF during probe";
        ::close(fd);
        return -1;
      }
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
          continue;
        }
        err_out = std::string("read() failed during probe: ") + std::strerror(errno);
        ::close(fd);
        return -1;
      }

      probe_parser.feed(
        buf.data(), static_cast<size_t>(n),
        [&](const DmFrame &) {
          ++valid_frames;
        });

      if (valid_frames >= required_frames) {
        return fd;
      }
    }
  }

  err_out = "No valid DM IMU frames received within " +
    std::to_string(config_.probe_timeout_ms) + " ms on " + candidate.dev_path;
  ::close(fd);
  return -1;
}

bool DmSerial::try_connect_any(bool is_reconnect)
{
  std::vector<UsbDeviceInfo> candidates;
  if (config_.candidate_provider) {
    candidates = config_.candidate_provider(config_.port, learned_fp_, config_.usb_filter);
  } else {
    candidates = enumerate_serial_candidates(config_.port, learned_fp_, config_.usb_filter);
  }

  if (candidates.empty()) {
    set_last_error("No candidate serial ports found");
    return false;
  }

  std::string last_probe_err;
  for (const auto & cand : candidates) {
    if (stop_requested_.load(std::memory_order_acquire)) {
      return false;
    }

    const bool exact_fp_match = !learned_fp_.empty() && cand.is_usb() &&
      !learned_fp_.serial.empty() && cand.serial == learned_fp_.serial &&
      cand.vid == normalize_usb_hex(learned_fp_.vid) &&
      cand.pid == normalize_usb_hex(learned_fp_.pid);

    const bool need_probe = config_.verify_protocol_on_connect ||
      (!exact_fp_match && candidates.size() > 1);

    std::string err;
    const int new_fd = probe_candidate(cand, need_probe, err);
    if (new_fd >= 0) {
      fd_ = new_fd;
      parser_.reset();
      active_device_ = cand;
      if (cand.is_usb()) {
        learned_fp_ = fingerprint_from_device(cand);
      }
      last_frame_steady_ns_ = now_steady_ns();
      connected_.store(true, std::memory_order_release);

      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        stats_.connected = true;
        stats_.active_port = cand.dev_path;
        stats_.active_device = cand;
        if (is_reconnect) {
          ++stats_.reconnect_count;
        }
        last_error_.clear();
      }

      std::ostringstream oss;
      oss << (is_reconnect ? "Reconnected to DM IMU on " : "Connected to DM IMU on ")
          << cand.summary() << " @ " << config_.baudrate << " baud";
      emit_log(LogLevel::Info, oss.str());
      return true;
    }
    last_probe_err = err;
  }

  if (!last_probe_err.empty()) {
    set_last_error(last_probe_err);
  }
  return false;
}

void DmSerial::close_active_fd() noexcept
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  parser_.reset();
  connected_.store(false, std::memory_order_release);
}

bool DmSerial::start()
{
  if (running_.load(std::memory_order_acquire)) {
    return true;
  }

  stop_requested_.store(false, std::memory_order_release);

  // Attempt initial connection immediately on startup.
  const bool initial_ok = try_connect_any(/*is_reconnect=*/false);
  if (!initial_ok) {
    if (!config_.wait_for_device_on_startup) {
      emit_log(
        LogLevel::Error,
        "Initial IMU connection failed and wait_for_device_on_startup=false: " + last_error());
      return false;
    }
    emit_log(
      LogLevel::Warn,
      "DM IMU not found at startup (" + last_error() +
      "). Waiting for USB device to appear...");
  }

  running_.store(true, std::memory_order_release);
  reader_thread_ = std::thread(&DmSerial::reader_loop, this);
  return true;
}

void DmSerial::stop()
{
  if (!running_.exchange(false, std::memory_order_acq_rel)) {
    close_active_fd();
    return;
  }

  stop_requested_.store(true, std::memory_order_release);
  sleep_cv_.notify_all();

  if (reader_thread_.joinable()) {
    reader_thread_.join();
  }

  close_active_fd();
  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    stats_.connected = false;
  }
}

bool DmSerial::interruptible_sleep_ms(int ms)
{
  if (ms <= 0) {
    return !stop_requested_.load(std::memory_order_acquire);
  }
  std::unique_lock<std::mutex> lock(sleep_mtx_);
  sleep_cv_.wait_for(
    lock, std::chrono::milliseconds(ms),
    [this]() {return stop_requested_.load(std::memory_order_acquire);});
  return !stop_requested_.load(std::memory_order_acquire);
}

void DmSerial::handle_frame(const DmFrame & frame)
{
  const int64_t steady = now_steady_ns();
  const int64_t sys = now_system_ns();
  last_frame_steady_ns_ = steady;

  ImuSnapshot snap_copy;
  bool notify_sample = false;

  {
    std::lock_guard<std::mutex> lock(state_mtx_);
    switch (frame.rid) {
      case Rid::Accel:
        snapshot_.acc = frame.values;
        snapshot_.has_acc = true;
        break;
      case Rid::Gyro:
        snapshot_.gyro = frame.values;
        snapshot_.has_gyro = true;
        break;
      case Rid::Euler:
        snapshot_.euler_deg = frame.values;
        snapshot_.has_euler = true;
        ++snapshot_.sequence;
        notify_sample = true;
        break;
    }
    snapshot_.steady_ns = steady;
    snapshot_.system_ns = sys;
    if (notify_sample) {
      snap_copy = snapshot_;
    }
  }

  if (notify_sample && sample_cb_) {
    sample_cb_(snap_copy);
  }
}

void DmSerial::reader_loop()
{
  // Apply Linux RT scheduling (SCHED_FIFO / affinity / stack prefault) on the reader thread.
  const RtResult rt_res = configure_current_thread_rt(config_.rt_config);
  emit_log(rt_res.sched_ok ? LogLevel::Info : LogLevel::Warn, "[RT] " + rt_res.sched_msg);
  if (config_.rt_config.cpu_affinity >= 0) {
    emit_log(rt_res.affinity_ok ? LogLevel::Info : LogLevel::Warn, "[RT] " + rt_res.affinity_msg);
  }

  // Fixed-size RX buffer: zero heap allocations on the RT hot path.
  std::array<uint8_t, 2048> rx_buf{};
  bool ever_connected = connected_.load(std::memory_order_acquire);
  bool waiting_logged = false;

  while (!stop_requested_.load(std::memory_order_acquire)) {
    // --- Reconnect / Startup wait state ---
    if (fd_ < 0) {
      if (!config_.auto_reconnect && ever_connected) {
        emit_log(LogLevel::Error, "Serial disconnected and auto_reconnect=false; stopping reader.");
        break;
      }

      if (!interruptible_sleep_ms(config_.reconnect_interval_ms)) {
        break;
      }

      if (try_connect_any(/*is_reconnect=*/ever_connected)) {
        ever_connected = true;
        waiting_logged = false;
      } else if (!waiting_logged) {
        emit_log(
          LogLevel::Warn,
          "Searching for DM IMU serial port (" + last_error() + ")...");
        waiting_logged = true;
      }
      continue;
    }

    // --- Connected RT I/O loop ---
    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN | POLLERR | POLLHUP | POLLNVAL;

    const int prc = ::poll(&pfd, 1, config_.poll_timeout_ms);
    if (stop_requested_.load(std::memory_order_acquire)) {
      break;
    }

    bool disconnected = false;
    std::string disconnect_reason;

    if (prc < 0) {
      if (errno == EINTR) {
        continue;
      }
      disconnected = true;
      disconnect_reason = std::string("poll() error: ") + std::strerror(errno);
    } else if (prc > 0) {
      if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
        disconnected = true;
        std::ostringstream oss;
        oss << "USB/TTY hangup or error (revents=0x" << std::hex << pfd.revents << ")";
        disconnect_reason = oss.str();
      } else if (pfd.revents & POLLIN) {
        const ssize_t n = ::read(fd_, rx_buf.data(), rx_buf.size());
        if (n > 0) {
          parser_.feed(
            rx_buf.data(), static_cast<size_t>(n),
            [this](const DmFrame & frame) {handle_frame(frame);});

          std::lock_guard<std::mutex> lock(state_mtx_);
          stats_.bytes_read += static_cast<uint64_t>(n);
          stats_.parser = parser_.stats();
        } else if (n == 0) {
          disconnected = true;
          disconnect_reason = "EOF on serial port (device unplugged)";
        } else {
          const int err = errno;
          if (err != EAGAIN && err != EWOULDBLOCK && err != EINTR) {
            disconnected = true;
            disconnect_reason = std::string("read() error: ") + std::strerror(err);
          }
        }
      }
    }

    // Data-stall / USB silence watchdog.
    if (!disconnected && config_.disconnect_timeout_ms > 0) {
      const int64_t elapsed_ms = (now_steady_ns() - last_frame_steady_ns_) / 1000000LL;
      if (elapsed_ms >= config_.disconnect_timeout_ms) {
        disconnected = true;
        disconnect_reason = "No valid IMU frames for " + std::to_string(elapsed_ms) + " ms";
      }
    }

    if (disconnected) {
      const std::string prev_port = active_device_.dev_path;
      // Close immediately so Linux cdc_acm releases the /dev/ttyACM* minor number cleanly.
      close_active_fd();

      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        stats_.connected = false;
        ++stats_.disconnect_count;
        last_error_ = disconnect_reason;
      }

      emit_log(
        LogLevel::Warn,
        "DM IMU disconnected from " + prev_port + " (" + disconnect_reason + "). " +
        (config_.auto_reconnect ? "Will auto-reconnect when USB device returns." : ""));
      waiting_logged = false;
    }
  }

  close_active_fd();
}

}  // namespace dm_imu
