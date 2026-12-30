#ifndef DM_IMU__DM_IMU_NODE_HPP_
#define DM_IMU__DM_IMU_NODE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "dm_imu/dm_serial.hpp"

namespace dm_imu
{

struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

/// ZYX intrinsic (yaw -> pitch -> roll); angles in radians.
Quaternion euler_rpy_to_quat(double roll, double pitch, double yaw) noexcept;

class DmImuNode : public rclcpp::Node
{
public:
  explicit DmImuNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DmImuNode() override;

private:
  void publisher_loop();
  void publish_snapshot(const ImuSnapshot & snap);
  void on_stats_timer();

  // Parameters
  std::string frame_id_{"imu_link"};
  bool publish_imu_data_{true};
  bool publish_rpy_{true};
  bool publish_pose_{false};
  bool publish_rpy_in_degree_{true};
  bool verbose_{false};

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr pub_rpy_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // Serial driver
  std::unique_ptr<DmSerial> serial_;

  // Event-driven publisher handoff from RT reader thread
  std::mutex pub_mtx_;
  std::condition_variable pub_cv_;
  ImuSnapshot latest_sample_{};
  bool has_pending_sample_{false};
  bool pub_stop_{false};
  std::thread pub_thread_;

  std::atomic<uint64_t> pub_count_{0};
};

}  // namespace dm_imu

#endif  // DM_IMU__DM_IMU_NODE_HPP_
