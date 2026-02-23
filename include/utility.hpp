#ifndef __UTILITY_HPP__
#define __UTILITY_HPP__

#include "rclcpp/rclcpp.hpp"
#include <cstdlib>
#include <string>

class Utility
{
public:
  static double StampToSec(builtin_interfaces::msg::Time stamp)
  {
    // ROS2 timestamp format: sec (uint32_t) and nanosec (uint32_t)
    double seconds = static_cast<double>(stamp.sec) + (static_cast<double>(stamp.nanosec) * 1e-9);
    return seconds;
  }

  /**
   * Returns true when running in dataset-playback mode (RELIABLE QoS).
   * In this mode every frame must be processed — the producer blocks when
   * the queue is full.  For live cameras we drop the oldest frame instead
   * so the ROS callback thread is never stalled.
   */
  static bool isReliableMode()
  {
    const char* env = std::getenv("ORB_SLAM3_QOS_RELIABLE");
    return (env != nullptr && std::string(env) == "1");
  }

  /**
   * Return the appropriate QoS profile depending on the source.
   *
   * Live cameras (e.g. RealSense) publish with BEST_EFFORT (sensor-data QoS).
   * A RELIABLE subscriber *cannot* receive from a BEST_EFFORT publisher, so
   * we must match.
   *
   * Dataset playback (tum_publisher) uses RELIABLE so that no frame is
   * silently dropped by the middleware.
   *
   * The launch file sets the env-var ORB_SLAM3_QOS_RELIABLE=1 when every
   * frame must arrive (dataset playback).  When the variable is absent or
   * "0", we fall back to sensor-data QoS for live-camera compatibility.
   */
  static rclcpp::QoS imageQoS()
  {
    const char* env = std::getenv("ORB_SLAM3_QOS_RELIABLE");
    if (env != nullptr && std::string(env) == "1")
    {
      // Dataset playback — every frame matters
      return rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    }
    // Live camera — must match the driver's BEST_EFFORT policy
    return rclcpp::SensorDataQoS();
  }
};

#endif
