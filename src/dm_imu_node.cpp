#include "dm_imu/dm_imu_node.hpp"

#include <cmath>
#include <stdexcept>

namespace dm_imu
{

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
}  // namespace

Quaternion euler_rpy_to_quat(double roll, double pitch, double yaw) noexcept
{
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);

  Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

DmImuNode::DmImuNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("dm_imu", options)
{
  // ---------- Core parameters ----------
  const std::string port = this->declare_parameter<std::string>("port", "/dev/ttyACM0");
  const int baudrate = static_cast<int>(this->declare_parameter<int>("baudrate", 921600));
  frame_id_ = this->declare_parameter<std::string>("frame_id", "imu_link");
  publish_imu_data_ = this->declare_parameter<bool>("publish_imu_data", true);
  publish_rpy_ = this->declare_parameter<bool>("publish_rpy", true);
  publish_pose_ = this->declare_parameter<bool>("publish_pose", false);
  publish_rpy_in_degree_ = this->declare_parameter<bool>("publish_rpy_in_degree", true);
  const bool qos_reliable = this->declare_parameter<bool>("qos_reliable", true);
  verbose_ = this->declare_parameter<bool>("verbose", false);

  // ---------- Linux RT parameters ----------
  const bool rt_enable = this->declare_parameter<bool>("rt_enable", true);
  const std::string rt_policy = this->declare_parameter<std::string>("rt_policy", "SCHED_FIFO");
  const int rt_priority = static_cast<int>(this->declare_parameter<int>("rt_priority", 80));
  const int rt_cpu_affinity =
    static_cast<int>(this->declare_parameter<int>("rt_cpu_affinity", -1));
  const bool rt_mlockall = this->declare_parameter<bool>("rt_mlockall", true);

  // ---------- USB reconnect & auto-discovery parameters ----------
  const bool auto_reconnect = this->declare_parameter<bool>("auto_reconnect", true);
  const bool wait_for_device_on_startup =
    this->declare_parameter<bool>("wait_for_device_on_startup", true);
  const bool verify_protocol_on_connect =
    this->declare_parameter<bool>("verify_protocol_on_connect", true);
  const int probe_timeout_ms =
    static_cast<int>(this->declare_parameter<int>("probe_timeout_ms", 300));
  const int probe_min_frames =
    static_cast<int>(this->declare_parameter<int>("probe_min_frames", 2));
  const int disconnect_timeout_ms =
    static_cast<int>(this->declare_parameter<int>("disconnect_timeout_ms", 1000));
  const int reconnect_interval_ms =
    static_cast<int>(this->declare_parameter<int>("reconnect_interval_ms", 500));
  const std::string usb_vid = this->declare_parameter<std::string>("usb_vid", "");
  const std::string usb_pid = this->declare_parameter<std::string>("usb_pid", "");
  const std::string usb_serial = this->declare_parameter<std::string>("usb_serial", "");

  // ---------- Process-wide memory locking ----------
  if (rt_enable && rt_mlockall) {
    const RtResult mem_res = lock_process_memory(true);
    if (mem_res.mlock_ok) {
      RCLCPP_INFO(this->get_logger(), "[RT] %s", mem_res.mlock_msg.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "[RT] %s", mem_res.mlock_msg.c_str());
    }
  }

  // ---------- QoS & Publishers ----------
  rclcpp::QoS qos = qos_reliable ?
    rclcpp::QoS(rclcpp::KeepLast(50)).reliable().durability_volatile() :
    rclcpp::QoS(rclcpp::SensorDataQoS());

  if (publish_imu_data_) {
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("imu", qos);
  }
  if (publish_rpy_) {
    pub_rpy_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("imu/rpy", qos);
  }
  if (publish_pose_) {
    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", rclcpp::QoS(10));
  }

  // ---------- Publisher handoff thread ----------
  pub_thread_ = std::thread(&DmImuNode::publisher_loop, this);

  // ---------- Serial configuration ----------
  SerialConfig cfg;
  cfg.port = port;
  cfg.baudrate = baudrate;
  cfg.auto_reconnect = auto_reconnect;
  cfg.wait_for_device_on_startup = wait_for_device_on_startup;
  cfg.verify_protocol_on_connect = verify_protocol_on_connect;
  cfg.probe_timeout_ms = probe_timeout_ms;
  cfg.probe_min_frames = probe_min_frames;
  cfg.disconnect_timeout_ms = disconnect_timeout_ms;
  cfg.reconnect_interval_ms = reconnect_interval_ms;
  cfg.usb_filter.vid = normalize_usb_hex(usb_vid);
  cfg.usb_filter.pid = normalize_usb_hex(usb_pid);
  cfg.usb_filter.serial = usb_serial;

  cfg.rt_config.enable_rt = rt_enable;
  cfg.rt_config.sched_policy = parse_sched_policy(rt_policy);
  cfg.rt_config.priority = rt_priority;
  cfg.rt_config.cpu_affinity = rt_cpu_affinity;
  cfg.rt_config.lock_memory = rt_mlockall;
  cfg.rt_config.thread_name = "dm_imu_rt";

  serial_ = std::make_unique<DmSerial>(cfg);
  serial_->set_log_callback(
    [this](LogLevel level, const std::string & msg) {
      switch (level) {
        case LogLevel::Info:
          RCLCPP_INFO(this->get_logger(), "%s", msg.c_str());
          break;
        case LogLevel::Warn:
          RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
          break;
        case LogLevel::Error:
          RCLCPP_ERROR(this->get_logger(), "%s", msg.c_str());
          break;
      }
    });

  serial_->set_sample_callback(
    [this](const ImuSnapshot & snap) {
      {
        std::lock_guard<std::mutex> lock(pub_mtx_);
        latest_sample_ = snap;
        has_pending_sample_ = true;
      }
      pub_cv_.notify_one();
    });

  if (!serial_->start()) {
    // Stop publisher thread cleanly before throwing.
    {
      std::lock_guard<std::mutex> lock(pub_mtx_);
      pub_stop_ = true;
    }
    pub_cv_.notify_all();
    if (pub_thread_.joinable()) {
      pub_thread_.join();
    }
    throw std::runtime_error("Failed to start DM IMU serial driver: " + serial_->last_error());
  }

  stats_timer_ = this->create_wall_timer(
    std::chrono::seconds(2),
    std::bind(&DmImuNode::on_stats_timer, this));
}

DmImuNode::~DmImuNode()
{
  if (serial_) {
    serial_->stop();
  }
  {
    std::lock_guard<std::mutex> lock(pub_mtx_);
    pub_stop_ = true;
  }
  pub_cv_.notify_all();
  if (pub_thread_.joinable()) {
    pub_thread_.join();
  }
}

void DmImuNode::publisher_loop()
{
  while (true) {
    ImuSnapshot snap;
    {
      std::unique_lock<std::mutex> lock(pub_mtx_);
      pub_cv_.wait(lock, [this]() {return has_pending_sample_ || pub_stop_;});
      if (pub_stop_) {
        break;
      }
      snap = latest_sample_;
      has_pending_sample_ = false;
    }

    if (rclcpp::ok()) {
      publish_snapshot(snap);
    }
  }
}

void DmImuNode::publish_snapshot(const ImuSnapshot & snap)
{
  const double r_deg = static_cast<double>(snap.euler_deg[0]);
  const double p_deg = static_cast<double>(snap.euler_deg[1]);
  const double y_deg = static_cast<double>(snap.euler_deg[2]);

  const double r = r_deg * kDegToRad;
  const double p = p_deg * kDegToRad;
  const double y = y_deg * kDegToRad;

  builtin_interfaces::msg::Time stamp;
  if (this->get_clock()->get_clock_type() == RCL_SYSTEM_TIME && snap.system_ns > 0) {
    stamp = rclcpp::Time(snap.system_ns, RCL_SYSTEM_TIME);
  } else {
    stamp = this->now();
  }

  // /imu/rpy
  if (pub_rpy_) {
    geometry_msgs::msg::Vector3Stamped rpy_msg;
    rpy_msg.header.stamp = stamp;
    rpy_msg.header.frame_id = frame_id_;
    if (publish_rpy_in_degree_) {
      rpy_msg.vector.x = r_deg;
      rpy_msg.vector.y = p_deg;
      rpy_msg.vector.z = y_deg;
    } else {
      rpy_msg.vector.x = r;
      rpy_msg.vector.y = p;
      rpy_msg.vector.z = y;
    }
    pub_rpy_->publish(rpy_msg);
  }

  if (pub_imu_ || pub_pose_) {
    Quaternion q = euler_rpy_to_quat(r, p, y);
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
      !std::isfinite(q.z) || !std::isfinite(q.w))
    {
      if (verbose_) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Quaternion has NaN/Inf, publishing identity (0,0,0,1)");
      }
      q = Quaternion{0.0, 0.0, 0.0, 1.0};
    } else {
      const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
      if (norm < 1e-6) {
        q = Quaternion{0.0, 0.0, 0.0, 1.0};
      } else {
        q.x /= norm;
        q.y /= norm;
        q.z /= norm;
        q.w /= norm;
      }
    }

    // /imu
    if (pub_imu_) {
      sensor_msgs::msg::Imu imu_msg;
      imu_msg.header.stamp = stamp;
      imu_msg.header.frame_id = frame_id_;

      imu_msg.orientation.x = q.x;
      imu_msg.orientation.y = q.y;
      imu_msg.orientation.z = q.z;
      imu_msg.orientation.w = q.w;
      imu_msg.orientation_covariance[0] = 0.02;
      imu_msg.orientation_covariance[4] = 0.02;
      imu_msg.orientation_covariance[8] = 0.02;

      imu_msg.angular_velocity.x = static_cast<double>(snap.gyro[0]);
      imu_msg.angular_velocity.y = static_cast<double>(snap.gyro[1]);
      imu_msg.angular_velocity.z = static_cast<double>(snap.gyro[2]);
      imu_msg.angular_velocity_covariance[0] = 0.02;
      imu_msg.angular_velocity_covariance[4] = 0.02;
      imu_msg.angular_velocity_covariance[8] = 0.02;

      imu_msg.linear_acceleration.x = static_cast<double>(snap.acc[0]);
      imu_msg.linear_acceleration.y = static_cast<double>(snap.acc[1]);
      imu_msg.linear_acceleration.z = static_cast<double>(snap.acc[2]);
      imu_msg.linear_acceleration_covariance[0] = 0.02;
      imu_msg.linear_acceleration_covariance[4] = 0.02;
      imu_msg.linear_acceleration_covariance[8] = 0.02;

      pub_imu_->publish(imu_msg);
    }

    // /pose
    if (pub_pose_) {
      geometry_msgs::msg::PoseStamped pose_msg;
      pose_msg.header.stamp = stamp;
      pose_msg.header.frame_id = frame_id_;
      pose_msg.pose.position.x = 0.0;
      pose_msg.pose.position.y = 0.0;
      pose_msg.pose.position.z = 0.0;
      pose_msg.pose.orientation.x = q.x;
      pose_msg.pose.orientation.y = q.y;
      pose_msg.pose.orientation.z = q.z;
      pose_msg.pose.orientation.w = q.w;
      pub_pose_->publish(pose_msg);
    }
  }

  const uint64_t count = pub_count_.fetch_add(1, std::memory_order_relaxed) + 1;
  if (verbose_) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 200,
      "#%lu RPY(deg)=(%.2f, %.2f, %.2f) RPY(rad)=(%.3f, %.3f, %.3f)",
      static_cast<unsigned long>(count), r_deg, p_deg, y_deg, r, p, y);
  }
}

void DmImuNode::on_stats_timer()
{
  if (!verbose_ || !serial_) {
    return;
  }
  const SerialStats st = serial_->get_stats();
  RCLCPP_INFO(
    this->get_logger(),
    "[stats] connected=%s port=%s ok=%lu crc_err=%lu short=%lu nohdr=%lu bytes=%lu "
    "pub=%lu disconnects=%lu reconnects=%lu",
    st.connected ? "true" : "false",
    st.active_port.empty() ? "none" : st.active_port.c_str(),
    static_cast<unsigned long>(st.parser.ok),
    static_cast<unsigned long>(st.parser.crc_err),
    static_cast<unsigned long>(st.parser.short_buf),
    static_cast<unsigned long>(st.parser.no_hdr),
    static_cast<unsigned long>(st.bytes_read),
    static_cast<unsigned long>(pub_count_.load(std::memory_order_relaxed)),
    static_cast<unsigned long>(st.disconnect_count),
    static_cast<unsigned long>(st.reconnect_count));
}

}  // namespace dm_imu
