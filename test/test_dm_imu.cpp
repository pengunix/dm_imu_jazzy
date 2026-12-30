#include <gtest/gtest.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "dm_imu/dm_crc.hpp"
#include "dm_imu/dm_imu_node.hpp"
#include "dm_imu/dm_protocol.hpp"
#include "dm_imu/dm_serial.hpp"
#include "dm_imu/rt_utils.hpp"
#include "dm_imu/usb_serial_discovery.hpp"

namespace dm_imu
{
namespace
{

struct PtyPair
{
  int master_fd{-1};
  int slave_fd{-1};
  std::string slave_path;

  bool open()
  {
    char name_buf[256] = {0};
    termios raw{};
    ::cfmakeraw(&raw);
    if (::openpty(&master_fd, &slave_fd, name_buf, &raw, nullptr) != 0) {
      return false;
    }
    slave_path = name_buf;
    return true;
  }

  void close_master()
  {
    if (master_fd >= 0) {
      ::close(master_fd);
      master_fd = -1;
    }
  }

  void close_all()
  {
    close_master();
    if (slave_fd >= 0) {
      ::close(slave_fd);
      slave_fd = -1;
    }
  }

  ~PtyPair() {close_all();}
};

TEST(DmCrcTest, ChecksumAndCrc16)
{
  const uint8_t sample[] = {0x55, 0xAA, 0x01, 0x03, 0x00, 0x00, 0x80, 0x3F};
  EXPECT_EQ(dm_checksum8(sample, sizeof(sample)), 0xC2);

  // Verify deterministic CRC16 matching Python dm_crc.py algorithm.
  uint16_t expected = 0xFFFF;
  for (uint8_t b : sample) {
    const uint8_t idx = static_cast<uint8_t>((expected >> 8) ^ b);
    expected = static_cast<uint16_t>((expected << 1) ^ kCrc16Table[idx]);
  }
  EXPECT_EQ(dm_crc16(sample, sizeof(sample)), expected);
}

TEST(DmProtocolTest, ParseValidFramesWithAndWithoutHeaderCrc)
{
  DmProtocolParser parser;
  std::vector<DmFrame> frames;

  const auto f_acc = DmProtocolParser::encode_frame(Rid::Accel, {0.1f, -0.2f, 9.81f}, false);
  const auto f_gyro = DmProtocolParser::encode_frame(Rid::Gyro, {0.01f, 0.02f, -0.03f}, true);
  const auto f_euler = DmProtocolParser::encode_frame(Rid::Euler, {10.5f, -5.25f, 180.0f}, false);

  // Prefix with noise and a false 0x55 0xAA header before real frames.
  std::vector<uint8_t> stream = {0xFF, 0x00, 0x55, 0xAA, 0x99, 0x99};
  stream.insert(stream.end(), f_acc.begin(), f_acc.end());
  stream.push_back(0xDE);
  stream.insert(stream.end(), f_gyro.begin(), f_gyro.end());
  stream.insert(stream.end(), f_euler.begin(), f_euler.end());

  // Feed byte-by-byte to stress split-header and partial-frame buffering.
  for (uint8_t b : stream) {
    parser.feed(&b, 1, [&](const DmFrame & f) {frames.push_back(f);});
  }

  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[0].rid, Rid::Accel);
  EXPECT_NEAR(frames[0].values[2], 9.81f, 1e-5f);
  EXPECT_EQ(frames[1].rid, Rid::Gyro);
  EXPECT_NEAR(frames[1].values[2], -0.03f, 1e-5f);
  EXPECT_EQ(frames[2].rid, Rid::Euler);
  EXPECT_NEAR(frames[2].values[0], 10.5f, 1e-5f);
  EXPECT_NEAR(frames[2].values[1], -5.25f, 1e-5f);
  EXPECT_NEAR(frames[2].values[2], 180.0f, 1e-5f);
  EXPECT_EQ(parser.stats().ok, 3u);
}

TEST(DmProtocolTest, RejectCorruptCrcAndBadTail)
{
  DmProtocolParser parser;
  std::vector<DmFrame> frames;

  auto bad_crc = DmProtocolParser::encode_frame(Rid::Euler, {1.0f, 2.0f, 3.0f}, false);
  bad_crc[16] ^= 0xFF;

  auto bad_tail = DmProtocolParser::encode_frame(Rid::Euler, {1.0f, 2.0f, 3.0f}, false);
  bad_tail[18] = 0x0D;

  auto good = DmProtocolParser::encode_frame(Rid::Euler, {4.0f, 5.0f, 6.0f}, false);

  parser.feed(bad_crc.data(), bad_crc.size(), [&](const DmFrame & f) {frames.push_back(f);});
  parser.feed(bad_tail.data(), bad_tail.size(), [&](const DmFrame & f) {frames.push_back(f);});
  parser.feed(good.data(), good.size(), [&](const DmFrame & f) {frames.push_back(f);});

  ASSERT_EQ(frames.size(), 1u);
  EXPECT_NEAR(frames[0].values[0], 4.0f, 1e-5f);
  EXPECT_GE(parser.stats().crc_err, 1u);
}

TEST(MathTest, EulerRpyToQuat)
{
  const Quaternion q_id = euler_rpy_to_quat(0.0, 0.0, 0.0);
  EXPECT_NEAR(q_id.x, 0.0, 1e-12);
  EXPECT_NEAR(q_id.y, 0.0, 1e-12);
  EXPECT_NEAR(q_id.z, 0.0, 1e-12);
  EXPECT_NEAR(q_id.w, 1.0, 1e-12);

  constexpr double kHalfPi = 3.14159265358979323846 * 0.5;
  const Quaternion q_yaw = euler_rpy_to_quat(0.0, 0.0, kHalfPi);
  EXPECT_NEAR(q_yaw.x, 0.0, 1e-12);
  EXPECT_NEAR(q_yaw.y, 0.0, 1e-12);
  EXPECT_NEAR(q_yaw.z, std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(q_yaw.w, std::sqrt(0.5), 1e-12);
}

TEST(RtUtilsTest, PolicyParsingAndGracefulConfiguration)
{
  EXPECT_EQ(parse_sched_policy("SCHED_FIFO"), SCHED_FIFO);
  EXPECT_EQ(parse_sched_policy("fifo"), SCHED_FIFO);
  EXPECT_EQ(parse_sched_policy("SCHED_RR"), SCHED_RR);
  EXPECT_EQ(parse_sched_policy("SCHED_OTHER"), SCHED_OTHER);
  EXPECT_STREQ(sched_policy_name(SCHED_FIFO), "SCHED_FIFO");

  // SCHED_OTHER always succeeds even in unprivileged containers.
  RtConfig cfg;
  cfg.enable_rt = false;
  cfg.sched_policy = SCHED_OTHER;
  cfg.cpu_affinity = -1;
  cfg.prefault_stack_bytes = 16 * 1024;
  const RtResult res = configure_current_thread_rt(cfg);
  EXPECT_TRUE(res.sched_ok);
  EXPECT_TRUE(res.affinity_ok);
}

TEST(UsbDiscoveryTest, SysfsInspectionAndRanking)
{
  namespace fs = std::filesystem;
  const fs::path tmp_root = fs::temp_directory_path() / "dm_imu_sysfs_test";
  std::error_code ec;
  fs::remove_all(tmp_root, ec);

  const fs::path dev_dir = tmp_root / "dev";
  const fs::path sys_dir = tmp_root / "sys";
  fs::create_directories(dev_dir);

  auto create_mock_usb_tty = [&](
    const std::string & tty_name,
    const std::string & usb_port,
    const std::string & vid,
    const std::string & pid,
    const std::string & serial,
    const std::string & product)
    {
      std::ofstream(dev_dir / tty_name) << "";
      const fs::path usb_dev = sys_dir / "devices" / "usb1" / usb_port;
      const fs::path usb_if = usb_dev / (usb_port + ":1.0");
      fs::create_directories(usb_if);
      std::ofstream(usb_dev / "idVendor") << vid << "\n";
      std::ofstream(usb_dev / "idProduct") << pid << "\n";
      std::ofstream(usb_dev / "serial") << serial << "\n";
      std::ofstream(usb_dev / "product") << product << "\n";
      std::ofstream(usb_if / "bInterfaceNumber") << "00\n";

      const fs::path tty_class = sys_dir / "class" / "tty" / tty_name;
      fs::create_directories(tty_class);
      fs::create_directory_symlink(usb_if, tty_class / "device");
    };

  // Simulate two STM32 USB-CDC boards: ttyACM0 is another controller, ttyACM2 is our replugged IMU.
  create_mock_usb_tty("ttyACM0", "1-1", "0483", "5740", "OTHER_CTRL_001", "Other Device");
  create_mock_usb_tty("ttyACM2", "1-2", "0483", "5740", "DM_IMU_SN_999", "DM IMU");

  const UsbDeviceInfo info2 = inspect_tty_device((dev_dir / "ttyACM2").string(), sys_dir.string());
  EXPECT_TRUE(info2.is_usb());
  EXPECT_EQ(info2.vid, "0483");
  EXPECT_EQ(info2.pid, "5740");
  EXPECT_EQ(info2.serial, "DM_IMU_SN_999");
  EXPECT_EQ(info2.usb_port_path, "1-2");
  EXPECT_EQ(info2.interface_num, "00");

  // Even though preferred_port was originally /dev/ttyACM0, the learned fingerprint
  // must rank ttyACM2 FIRST after replug!
  UsbFingerprint learned = fingerprint_from_device(info2);
  const auto ranked = enumerate_serial_candidates(
    (dev_dir / "ttyACM0").string(),
    learned,
    UsbFingerprint{},
    dev_dir.string(),
    sys_dir.string());

  ASSERT_EQ(ranked.size(), 2u);
  EXPECT_EQ(ranked[0].dev_path, (dev_dir / "ttyACM2").string());
  EXPECT_EQ(ranked[1].dev_path, (dev_dir / "ttyACM0").string());

  fs::remove_all(tmp_root, ec);
}

TEST(DmSerialTest, LivePtyDisconnectAndReconnectToDifferentPort)
{
  PtyPair pty_initial;
  ASSERT_TRUE(pty_initial.open());

  std::mutex cand_mtx;
  std::vector<UsbDeviceInfo> active_candidates;
  {
    UsbDeviceInfo d;
    d.dev_path = pty_initial.slave_path;
    d.canonical_path = pty_initial.slave_path;
    active_candidates.push_back(d);
  }

  // Streamer for initial PTY #1 (Euler yaw = 45.0 deg).
  std::atomic<bool> stop_stream1{false};
  std::thread stream1([&]() {
    const auto f_acc = DmProtocolParser::encode_frame(Rid::Accel, {0.0f, 0.0f, 9.8f});
    const auto f_gyro = DmProtocolParser::encode_frame(Rid::Gyro, {0.1f, 0.2f, 0.3f});
    const auto f_euler = DmProtocolParser::encode_frame(Rid::Euler, {1.0f, 2.0f, 45.0f});
    while (!stop_stream1.load()) {
      if (pty_initial.master_fd < 0) {
        break;
      }
      if (::write(pty_initial.master_fd, f_acc.data(), f_acc.size()) < 0) {
        break;
      }
      if (::write(pty_initial.master_fd, f_gyro.data(), f_gyro.size()) < 0) {
        break;
      }
      if (::write(pty_initial.master_fd, f_euler.data(), f_euler.size()) < 0) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  SerialConfig cfg;
  cfg.port = pty_initial.slave_path;
  cfg.baudrate = 921600;
  cfg.auto_reconnect = true;
  cfg.wait_for_device_on_startup = false;
  cfg.verify_protocol_on_connect = true;
  cfg.probe_timeout_ms = 250;
  cfg.probe_min_frames = 2;
  cfg.disconnect_timeout_ms = 400;
  cfg.reconnect_interval_ms = 50;
  cfg.poll_timeout_ms = 20;
  cfg.rt_config.enable_rt = true;  // Exercises SCHED_FIFO (or graceful fallback in container).
  cfg.rt_config.sched_policy = SCHED_FIFO;
  cfg.rt_config.priority = 50;
  cfg.candidate_provider = [&](const std::string &, const UsbFingerprint &, const UsbFingerprint &) {
    std::lock_guard<std::mutex> lock(cand_mtx);
    return active_candidates;
  };

  DmSerial serial(cfg);

  std::mutex cb_mtx;
  std::condition_variable cb_cv;
  ImuSnapshot last_snap{};
  std::atomic<int> cb_count{0};

  serial.set_sample_callback([&](const ImuSnapshot & snap) {
    {
      std::lock_guard<std::mutex> lock(cb_mtx);
      last_snap = snap;
    }
    cb_count.fetch_add(1);
    cb_cv.notify_all();
  });

  ASSERT_TRUE(serial.start());
  ASSERT_TRUE(serial.is_connected());

  // Wait for frames on initial port.
  {
    std::unique_lock<std::mutex> lock(cb_mtx);
    ASSERT_TRUE(cb_cv.wait_for(
      lock, std::chrono::seconds(2),
      [&]() {return cb_count.load() >= 3 && std::fabs(last_snap.euler_deg[2] - 45.0f) < 1e-3f;}));
  }
  EXPECT_EQ(serial.get_stats().active_port, pty_initial.slave_path);

  // --- Simulate USB unplug on PTY #1 ---
  stop_stream1.store(true);
  stream1.join();
  {
    std::lock_guard<std::mutex> lock(cand_mtx);
    active_candidates.clear();
  }
  pty_initial.close_all();

  // Wait until DmSerial detects disconnect.
  const auto disc_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (serial.is_connected() && std::chrono::steady_clock::now() < disc_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_FALSE(serial.is_connected());
  EXPECT_GE(serial.get_stats().disconnect_count, 1u);

  // --- Simulate replug on a DIFFERENT serial port + a decoy serial port ---
  PtyPair pty_decoy;
  PtyPair pty_replugged;
  ASSERT_TRUE(pty_decoy.open());
  ASSERT_TRUE(pty_replugged.open());
  ASSERT_NE(pty_replugged.slave_path, pty_decoy.slave_path);

  std::atomic<bool> stop_stream2{false};
  std::thread decoy_stream([&]() {
    const uint8_t noise[] = "NOT_AN_IMU_DEVICE_STREAM\r\n";
    while (!stop_stream2.load()) {
      if (::write(pty_decoy.master_fd, noise, sizeof(noise) - 1) < 0) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });

  std::thread imu_stream2([&]() {
    const auto f_euler = DmProtocolParser::encode_frame(Rid::Euler, {10.0f, 20.0f, 135.0f});
    while (!stop_stream2.load()) {
      if (::write(pty_replugged.master_fd, f_euler.data(), f_euler.size()) < 0) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });

  // Put decoy FIRST in candidate list so protocol probing MUST reject decoy and pick pty_replugged!
  {
    std::lock_guard<std::mutex> lock(cand_mtx);
    UsbDeviceInfo d_decoy;
    d_decoy.dev_path = pty_decoy.slave_path;
    d_decoy.canonical_path = pty_decoy.slave_path;

    UsbDeviceInfo d_imu;
    d_imu.dev_path = pty_replugged.slave_path;
    d_imu.canonical_path = pty_replugged.slave_path;

    active_candidates = {d_decoy, d_imu};
  }

  // Wait for automatic reconnection and new Euler data (yaw = 135.0 deg).
  {
    std::unique_lock<std::mutex> lock(cb_mtx);
    ASSERT_TRUE(cb_cv.wait_for(
      lock, std::chrono::seconds(3),
      [&]() {return serial.is_connected() && std::fabs(last_snap.euler_deg[2] - 135.0f) < 1e-3f;}));
  }

  const SerialStats st = serial.get_stats();
  EXPECT_TRUE(st.connected);
  EXPECT_EQ(st.active_port, pty_replugged.slave_path);
  EXPECT_GE(st.reconnect_count, 1u);

  serial.stop();
  stop_stream2.store(true);
  decoy_stream.join();
  imu_stream2.join();
}

}  // namespace
}  // namespace dm_imu
