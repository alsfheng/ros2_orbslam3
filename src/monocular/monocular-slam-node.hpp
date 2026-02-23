#ifndef __MONOCULAR_SLAM_NODE_HPP__
#define __MONOCULAR_SLAM_NODE_HPP__

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

#include <cv_bridge/cv_bridge.hpp>

#include "System.h"
#include "Frame.h"
#include "Map.h"
#include "Tracking.h"

#include "utility.hpp"

class MonocularSlamNode : public rclcpp::Node
{
public:
    MonocularSlamNode(ORB_SLAM3::System* pSLAM);

    ~MonocularSlamNode();

private:
    using ImageMsg = sensor_msgs::msg::Image;
    struct MonocularFrame
    {
        cv::Mat image;
        double timestamp;
    };

    void GrabImage(const sensor_msgs::msg::Image::SharedPtr msg);
    void TrackLoop();

    ORB_SLAM3::System* m_SLAM;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr m_image_subscriber;

    std::deque<MonocularFrame> frame_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    std::thread tracking_thread_;
    bool running_;

    // Large buffer to avoid dropping frames. The original ORB_SLAM3 processed
    // every frame sequentially; dropping any frame creates temporal gaps that
    // cause tracking failures and map resets.
    static constexpr std::size_t kMaxQueueSize = 2000;
};

#endif
