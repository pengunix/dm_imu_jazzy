#ifndef DM_IMU__USB_SERIAL_DISCOVERY_HPP_
#define DM_IMU__USB_SERIAL_DISCOVERY_HPP_

#include <string>
#include <vector>

namespace dm_imu
{

struct UsbDeviceInfo
{
  std::string dev_path;        // e.g. /dev/ttyACM0
  std::string canonical_path;  // resolved symlink target
  std::string vid;             // lowercase 4-char hex, e.g. "0483"
  std::string pid;             // lowercase 4-char hex, e.g. "5740"
  std::string serial;          // USB iSerialNumber
  std::string manufacturer;
  std::string product;
  std::string usb_port_path;   // e.g. "1-2.3"
  std::string interface_num;   // e.g. "00"

  bool is_usb() const noexcept
  {
    return !vid.empty() && !pid.empty();
  }

  std::string summary() const;
};

struct UsbFingerprint
{
  std::string vid;
  std::string pid;
  std::string serial;
  std::string usb_port_path;
  std::string interface_num;

  bool empty() const noexcept
  {
    return vid.empty() && pid.empty() && serial.empty() && usb_port_path.empty();
  }
};

/// Normalize a hex USB ID string (strips whitespace, optional "0x" prefix, lowercases).
std::string normalize_usb_hex(const std::string & raw);

/// Inspect Linux sysfs metadata for a tty device path (e.g. /dev/ttyACM0 or /dev/serial/by-id/...).
/// Safe to call even if sysfs is unavailable or the device is a PTY.
UsbDeviceInfo inspect_tty_device(
  const std::string & dev_path,
  const std::string & sysfs_root = "/sys");

/// Build a UsbFingerprint from a connected UsbDeviceInfo.
UsbFingerprint fingerprint_from_device(const UsbDeviceInfo & info);

/// Check whether a device matches a strict user-configured USB filter.
/// Empty fields in `filter` act as wildcards.
bool matches_usb_filter(const UsbDeviceInfo & info, const UsbFingerprint & filter);

/// Enumerate candidate serial ports under `dev_root` (ttyACM*, ttyUSB*, plus `preferred_port`),
/// inspect their sysfs USB metadata, filter by optional strict `user_filter`, and rank them by
/// match quality against `learned_fp` (highest likelihood first).
std::vector<UsbDeviceInfo> enumerate_serial_candidates(
  const std::string & preferred_port,
  const UsbFingerprint & learned_fp,
  const UsbFingerprint & user_filter = UsbFingerprint{},
  const std::string & dev_root = "/dev",
  const std::string & sysfs_root = "/sys");

}  // namespace dm_imu

#endif  // DM_IMU__USB_SERIAL_DISCOVERY_HPP_
