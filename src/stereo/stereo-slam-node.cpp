#include "stereo-slam-node.hpp"

#include<opencv2/core/core.hpp>

using std::placeholders::_1;
using std::placeholders::_2;

StereoSlamNode::StereoSlamNode(ORB_SLAM3::System* pSLAM, const string &strSettingsFile, const string &strDoRectify)
:   Node("ORB_SLAM3_ROS2"),
    m_SLAM(pSLAM),
    running_(true)
{
    stringstream ss(strDoRectify);
    ss >> boolalpha >> doRectify;

    if (doRectify){

        cv::FileStorage fsSettings(strSettingsFile, cv::FileStorage::READ);
        if(!fsSettings.isOpened()){
            cerr << "ERROR: Wrong path to settings" << endl;
            assert(0);
        }

        cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
        fsSettings["LEFT.K"] >> K_l;
        fsSettings["RIGHT.K"] >> K_r;

        fsSettings["LEFT.P"] >> P_l;
        fsSettings["RIGHT.P"] >> P_r;

        fsSettings["LEFT.R"] >> R_l;
        fsSettings["RIGHT.R"] >> R_r;

        fsSettings["LEFT.D"] >> D_l;
        fsSettings["RIGHT.D"] >> D_r;

        int rows_l = fsSettings["LEFT.height"];
        int cols_l = fsSettings["LEFT.width"];
        int rows_r = fsSettings["RIGHT.height"];
        int cols_r = fsSettings["RIGHT.width"];

        if(K_l.empty() || K_r.empty() || P_l.empty() || P_r.empty() || R_l.empty() || R_r.empty() || D_l.empty() || D_r.empty() ||
                rows_l==0 || rows_r==0 || cols_l==0 || cols_r==0){
            cerr << "ERROR: Calibration parameters to rectify stereo are missing!" << endl;
            assert(0);
        }

        cv::initUndistortRectifyMap(K_l,D_l,R_l,P_l.rowRange(0,3).colRange(0,3),cv::Size(cols_l,rows_l),CV_32F,M1l,M2l);
        cv::initUndistortRectifyMap(K_r,D_r,R_r,P_r.rowRange(0,3).colRange(0,3),cv::Size(cols_r,rows_r),CV_32F,M1r,M2r);
    }

    // QoS adapts to the source: RELIABLE for dataset playback (every frame
    // matters), BEST_EFFORT for live cameras (must match driver QoS).
    auto qos = Utility::imageQoS();
    rmw_qos_profile_t qos_profile = qos.get_rmw_qos_profile();

    left_sub = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "camera/left", qos_profile);
    right_sub = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "camera/right", qos_profile);

    syncApproximate = std::make_shared<message_filters::Synchronizer<approximate_sync_policy> >(approximate_sync_policy(10), *left_sub, *right_sub);
    syncApproximate->registerCallback(&StereoSlamNode::GrabStereo, this);

    tracking_thread_ = std::thread(&StereoSlamNode::TrackLoop, this);
}

StereoSlamNode::~StereoSlamNode()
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
    std::strftime(filename_mpc, sizeof(filename_mpc), "/MapPointCloud_%Y.%m.%d_%H.%M", &tm);
    std::string mpc_base = mpc_dir + std::string(filename_mpc);
    m_SLAM->SaveMapPLY(mpc_base + ".ply");
    m_SLAM->SaveMapPCD(mpc_base + ".pcd");
}

void StereoSlamNode::GrabStereo(const ImageMsg::SharedPtr msgLeft, const ImageMsg::SharedPtr msgRight)
{
    cv_bridge::CvImageConstPtr cv_ptrLeft;
    cv_bridge::CvImageConstPtr cv_ptrRight;

    try
    {
        cv_ptrLeft = cv_bridge::toCvShare(msgLeft);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    try
    {
        cv_ptrRight = cv_bridge::toCvShare(msgRight);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    StereoFrame frame;
    frame.left = cv_ptrLeft->image.clone();
    frame.right = cv_ptrRight->image.clone();
    frame.timestamp = Utility::StampToSec(msgLeft->header.stamp);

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

void StereoSlamNode::TrackLoop()
{
    while (true)
    {
        StereoFrame frame;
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

        if (doRectify)
        {
            cv::Mat imLeft, imRight;
            cv::remap(frame.left, imLeft, M1l, M2l, cv::INTER_LINEAR);
            cv::remap(frame.right, imRight, M1r, M2r, cv::INTER_LINEAR);
            m_SLAM->TrackStereo(imLeft, imRight, frame.timestamp);
        }
        else
        {
            m_SLAM->TrackStereo(frame.left, frame.right, frame.timestamp);
        }
    }
}
