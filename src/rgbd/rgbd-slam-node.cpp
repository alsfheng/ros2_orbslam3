#include "rgbd-slam-node.hpp"

#include <cstdlib>
#include <string>

#include <opencv2/core/core.hpp>

using std::placeholders::_1;

RgbdSlamNode::RgbdSlamNode(ORB_SLAM3::System* pSLAM)
:   Node("ORB_SLAM3_ROS2"),
    m_SLAM(pSLAM),
    running_(true)
{
    // QoS adapts to the source: RELIABLE for dataset playback (every frame
    // matters), BEST_EFFORT for live cameras (must match driver QoS).
    auto qos = Utility::imageQoS();
    rmw_qos_profile_t qos_profile = qos.get_rmw_qos_profile();

    rgb_sub = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "camera/rgb", qos_profile);
    depth_sub = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "camera/depth", qos_profile);

    syncApproximate = std::make_shared<message_filters::Synchronizer<approximate_sync_policy> >(approximate_sync_policy(10), *rgb_sub, *depth_sub);
    syncApproximate->registerCallback(&RgbdSlamNode::GrabRGBD, this);

    tracking_thread_ = std::thread(&RgbdSlamNode::TrackLoop, this);

}

RgbdSlamNode::~RgbdSlamNode()
{
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        running_ = false;
    }
    queue_cv_.notify_one();
    if (tracking_thread_.joinable())
    {
        tracking_thread_.join();
    }

    // Stop all threads (this now blocks until LocalMapping/LoopClosing and any
    // in-flight loop-closure GBA have finished, so the map is quiescent).
    m_SLAM->Shutdown();

    // One full BA over the finished map before the trajectory is written.
    // Opt out with ORB_SLAM3_FINAL_GBA=0 to reproduce the stock behaviour.
    const char* gba_env = std::getenv("ORB_SLAM3_FINAL_GBA");
    if (gba_env == nullptr || std::string(gba_env) != "0")
    {
        m_SLAM->RunFinalGlobalBundleAdjustment(20);
    }

    // Create output directories
    std::string home_dir = getenv("HOME");
    std::string kft_dir = home_dir + "/ros2_ws/KFT";
    std::string mpc_dir = home_dir + "/ros2_ws/MPC";
    system(("mkdir -p " + kft_dir).c_str());
    system(("mkdir -p " + mpc_dir).c_str());

    // Save camera trajectory with timestamp
    auto t = std::time(nullptr);
    auto tm = *std::localtime(&t);
    char filename_kft[64];
    std::strftime(filename_kft, sizeof(filename_kft), "/KeyFrameTrajectory_%Y.%m.%d_%H.%M.txt", &tm);
    std::string kft_file = kft_dir + std::string(filename_kft);
    m_SLAM->SaveKeyFrameTrajectoryTUM(kft_file);

    char filename_mpc[64];
    std::strftime(filename_mpc, sizeof(filename_mpc), "/MapPointCloud_%Y.%m.%d_%H.%M", &tm);
    std::string mpc_base = mpc_dir + std::string(filename_mpc);
    m_SLAM->SaveMapPLY(mpc_base + ".ply");
    m_SLAM->SaveMapPCD(mpc_base + ".pcd");
}

void RgbdSlamNode::GrabRGBD(const ImageMsg::SharedPtr msgRGB, const ImageMsg::SharedPtr msgD)
{
    cv_bridge::CvImageConstPtr cv_ptrRGB;
    cv_bridge::CvImageConstPtr cv_ptrD;

    try
    {
        cv_ptrRGB = cv_bridge::toCvShare(msgRGB);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    try
    {
        cv_ptrD = cv_bridge::toCvShare(msgD);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    RgbdFrame frame;
    frame.rgb = cv_ptrRGB->image.clone();
    frame.depth = cv_ptrD->image.clone();
    frame.timestamp = Utility::StampToSec(msgRGB->header.stamp);

    {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        if (Utility::isReliableMode())
        {
            // Dataset playback: block until there is room — every frame matters.
            queue_cv_.wait(lock, [this]() { return !running_ || frame_queue_.size() < kMaxQueueSize; });
            if (!running_) return;
        }
        else
        {
            // Live camera: drop oldest if full so we never stall the driver.
            if (frame_queue_.size() >= kMaxQueueSize)
                frame_queue_.pop_front();
        }
        frame_queue_.push_back(std::move(frame));
    }
    queue_cv_.notify_one();
}

void RgbdSlamNode::TrackLoop()
{
    while (true)
    {
        RgbdFrame frame;
        {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            queue_cv_.wait(lock, [this]() { return !running_ || !frame_queue_.empty(); });

            if (!running_ && frame_queue_.empty())
            {
                break;
            }

            frame = std::move(frame_queue_.front());
            frame_queue_.pop_front();
        }
        queue_cv_.notify_one(); // Wake producer if it was blocked waiting for space

        m_SLAM->TrackRGBD(frame.rgb, frame.depth, frame.timestamp);
    }
}
