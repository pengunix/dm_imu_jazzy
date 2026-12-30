#include "dm_imu/usb_serial_discovery.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

namespace dm_imu
{

namespace fs = std::filesystem;

namespace
{

std::string trim(const std::string & s)
{
  size_t start = 0;
  while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
    ++start;
  }
  size_t end = s.size();
  while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
    --end;
  }
  return s.substr(start, end - start);
}

std::string read_sysfs_attr(const fs::path & path)
{
  std::ifstream ifs(path);
  if (!ifs.is_open()) {
    return {};
  }
  std::string line;
  std::getline(ifs, line);
  return trim(line);
}

bool starts_with(const std::string & str, const std::string & prefix)
{
  return str.size() >= prefix.size() && str.compare(0, prefix.size(), prefix) == 0;
}

int score_candidate(
  const UsbDeviceInfo & info,
  const std::string & preferred_port,
  const std::string & preferred_canonical,
  const UsbFingerprint & learned_fp)
{
  int score = 0;

  // 1. Learned / target USB fingerprint matching (strongest signal across reconnects).
  if (!learned_fp.empty() && info.is_usb()) {
    const bool vid_match = !learned_fp.vid.empty() && info.vid == normalize_usb_hex(learned_fp.vid);
    const bool pid_match = !learned_fp.pid.empty() && info.pid == normalize_usb_hex(learned_fp.pid);
    const bool serial_match = !learned_fp.serial.empty() && !info.serial.empty() &&
      info.serial == learned_fp.serial;

    if (vid_match && pid_match && serial_match) {
      score += 1000;
    } else if (vid_match && pid_match) {
      score += 500;
    } else if (serial_match) {
      score += 400;
    }

    if (!learned_fp.interface_num.empty() && info.interface_num == learned_fp.interface_num) {
      score += 80;
    }
    if (!learned_fp.usb_port_path.empty() && info.usb_port_path == learned_fp.usb_port_path) {
      score += 60;
    }
  }

  // 2. Configured preferred port match.
  if (!preferred_port.empty() && preferred_port != "auto") {
    if (info.dev_path == preferred_port ||
      (!preferred_canonical.empty() && info.canonical_path == preferred_canonical))
    {
      score += 200;
    }
  }

  // 3. Device class preference: USB-CDC (ttyACM*) over generic USB-serial (ttyUSB*).
  const std::string base = fs::path(info.canonical_path.empty() ? info.dev_path : info.canonical_path)
    .filename().string();
  if (starts_with(base, "ttyACM")) {
    score += 100;
  } else if (starts_with(base, "ttyUSB")) {
    score += 50;
  }

  return score;
}

}  // namespace

std::string UsbDeviceInfo::summary() const
{
  std::ostringstream oss;
  oss << dev_path;
  if (!canonical_path.empty() && canonical_path != dev_path) {
    oss << " -> " << canonical_path;
  }
  if (is_usb()) {
    oss << " [VID:PID=" << vid << ":" << pid;
    if (!serial.empty()) {
      oss << " serial=" << serial;
    }
    if (!usb_port_path.empty()) {
      oss << " usb=" << usb_port_path;
    }
    if (!interface_num.empty()) {
      oss << " if=" << interface_num;
    }
    if (!product.empty()) {
      oss << " product=\"" << product << "\"";
    }
    oss << "]";
  }
  return oss.str();
}

std::string normalize_usb_hex(const std::string & raw)
{
  std::string s = trim(raw);
  if (s.size() >= 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
    s = s.substr(2);
  }
  for (char & c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

UsbDeviceInfo inspect_tty_device(
  const std::string & dev_path,
  const std::string & sysfs_root)
{
  UsbDeviceInfo info;
  info.dev_path = dev_path;

  std::error_code ec;
  fs::path canonical = fs::canonical(dev_path, ec);
  if (!ec) {
    info.canonical_path = canonical.string();
  } else {
    info.canonical_path = dev_path;
  }

  const std::string tty_name = fs::path(info.canonical_path).filename().string();
  if (tty_name.empty()) {
    return info;
  }

  fs::path sys_dev = fs::path(sysfs_root) / "class" / "tty" / tty_name / "device";
  fs::path cur = fs::canonical(sys_dev, ec);
  if (ec) {
    return info;
  }

  // Walk up sysfs tree (max 8 hops) to locate the parent USB device node.
  for (int depth = 0; depth < 8 && !cur.empty(); ++depth) {
    if (info.interface_num.empty()) {
      std::string if_num = read_sysfs_attr(cur / "bInterfaceNumber");
      if (!if_num.empty()) {
        info.interface_num = normalize_usb_hex(if_num);
      }
    }

    std::string vid = read_sysfs_attr(cur / "idVendor");
    std::string pid = read_sysfs_attr(cur / "idProduct");
    if (!vid.empty() && !pid.empty()) {
      info.vid = normalize_usb_hex(vid);
      info.pid = normalize_usb_hex(pid);
      info.serial = read_sysfs_attr(cur / "serial");
      info.manufacturer = read_sysfs_attr(cur / "manufacturer");
      info.product = read_sysfs_attr(cur / "product");
      info.usb_port_path = cur.filename().string();
      break;
    }

    fs::path parent = cur.parent_path();
    if (parent == cur || parent == fs::path(sysfs_root)) {
      break;
    }
    cur = parent;
  }

  return info;
}

UsbFingerprint fingerprint_from_device(const UsbDeviceInfo & info)
{
  UsbFingerprint fp;
  fp.vid = info.vid;
  fp.pid = info.pid;
  fp.serial = info.serial;
  fp.usb_port_path = info.usb_port_path;
  fp.interface_num = info.interface_num;
  return fp;
}

bool matches_usb_filter(const UsbDeviceInfo & info, const UsbFingerprint & filter)
{
  if (filter.empty()) {
    return true;
  }
  if (!filter.vid.empty() && info.vid != normalize_usb_hex(filter.vid)) {
    return false;
  }
  if (!filter.pid.empty() && info.pid != normalize_usb_hex(filter.pid)) {
    return false;
  }
  if (!filter.serial.empty() && info.serial != filter.serial) {
    return false;
  }
  if (!filter.usb_port_path.empty() && info.usb_port_path != filter.usb_port_path) {
    return false;
  }
  if (!filter.interface_num.empty() &&
    info.interface_num != normalize_usb_hex(filter.interface_num))
  {
    return false;
  }
  return true;
}

std::vector<UsbDeviceInfo> enumerate_serial_candidates(
  const std::string & preferred_port,
  const UsbFingerprint & learned_fp,
  const UsbFingerprint & user_filter,
  const std::string & dev_root,
  const std::string & sysfs_root)
{
  std::vector<UsbDeviceInfo> candidates;
  std::set<std::string> seen_canonical;
  std::error_code ec;

  std::string preferred_canonical;
  if (!preferred_port.empty() && preferred_port != "auto") {
    if (fs::exists(preferred_port, ec) && !ec) {
      UsbDeviceInfo pref_info = inspect_tty_device(preferred_port, sysfs_root);
      preferred_canonical = pref_info.canonical_path;
      if (user_filter.empty() || matches_usb_filter(pref_info, user_filter)) {
        seen_canonical.insert(pref_info.canonical_path);
        candidates.push_back(std::move(pref_info));
      }
    }
  }

  if (fs::exists(dev_root, ec) && fs::is_directory(dev_root, ec)) {
    for (const auto & entry : fs::directory_iterator(dev_root, ec)) {
      if (ec) {
        break;
      }
      const std::string name = entry.path().filename().string();
      if (!starts_with(name, "ttyACM") && !starts_with(name, "ttyUSB")) {
        continue;
      }
      UsbDeviceInfo info = inspect_tty_device(entry.path().string(), sysfs_root);
      if (seen_canonical.count(info.canonical_path) > 0) {
        continue;
      }
      if (!user_filter.empty() && !matches_usb_filter(info, user_filter)) {
        continue;
      }
      seen_canonical.insert(info.canonical_path);
      candidates.push_back(std::move(info));
    }
  }

  std::stable_sort(
    candidates.begin(), candidates.end(),
    [&](const UsbDeviceInfo & a, const UsbDeviceInfo & b) {
      const int sa = score_candidate(a, preferred_port, preferred_canonical, learned_fp);
      const int sb = score_candidate(b, preferred_port, preferred_canonical, learned_fp);
      if (sa != sb) {
        return sa > sb;
      }
      return a.dev_path < b.dev_path;
    });

  return candidates;
}

}  // namespace dm_imu
