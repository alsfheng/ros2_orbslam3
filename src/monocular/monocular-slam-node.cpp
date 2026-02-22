#include "monocular-slam-node.hpp"

#include<opencv2/core/core.hpp>

using std::placeholders::_1;

MonocularSlamNode::MonocularSlamNode(ORB_SLAM3::System* pSLAM)
:   Node("ORB_SLAM3_ROS2")
{
    m_SLAM = pSLAM;
    // std::cout << "slam changed" << std::endl;
    m_image_subscriber = this->create_subscription<ImageMsg>(
        "camera",
        10,
        std::bind(&MonocularSlamNode::GrabImage, this, std::placeholders::_1));
    std::cout << "slam changed" << std::endl;
}

MonocularSlamNode::~MonocularSlamNode()
{
    // Stop all threads
    m_SLAM->Shutdown();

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
    std::strftime(filename_mpc, sizeof(filename_mpc), "/MapPointCloud_%Y.%m.%d_%H.%M.ply", &tm);
    std::string mpc_file = mpc_dir + std::string(filename_mpc);
    m_SLAM->SaveMapPLY(mpc_file);
}

void MonocularSlamNode::GrabImage(const ImageMsg::SharedPtr msg)
{
    // Copy the ros image message to cv::Mat.
    try
    {
        m_cvImPtr = cv_bridge::toCvCopy(msg);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    std::cout<<"one frame has been sent"<<std::endl;
    m_SLAM->TrackMonocular(m_cvImPtr->image, Utility::StampToSec(msg->header.stamp));
}
