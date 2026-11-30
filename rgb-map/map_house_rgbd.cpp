// Offline RTAB-Map replay with recorded camera intrinsics and millimeter depth.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>

namespace fs = std::filesystem;

int main(int argc, char** argv) {
    try {
        if (argc < 3 || argc > 5) {
            throw std::runtime_error("Usage: map_house_rgbd DATASET NEW_DATABASE [STRIDE] [visual|depth-assisted|depth-odometry|visual-recovery|handheld]");
        }
        const fs::path dataset(argv[1]);
        const fs::path database(argv[2]);
        const int stride = argc >= 4 ? std::stoi(argv[3]) : 2;
        const std::string mode = argc == 5 ? argv[4] : "visual";
        const bool depthIcp = mode == "depth-assisted" || mode == "depth-odometry";
        const bool handheld = mode == "handheld";
        const bool recovery = mode == "visual-recovery" || mode == "depth-odometry" || handheld;
        if (stride < 1 || fs::exists(database) || (mode != "visual" && !depthIcp && !recovery)) {
            throw std::runtime_error("Use a positive stride, a new database, and a supported odometry mode");
        }

        const cv::FileStorage calibration((dataset / "camera.json").string(), cv::FileStorage::READ);
        std::vector<double> k;
        int width = 0, height = 0, scale = 0;
        calibration["k"] >> k;
        calibration["width"] >> width;
        calibration["height"] >> height;
        calibration["depth_scale"] >> scale;
        if (k.size() != 9 || width < 1 || height < 1 || scale != 1000 || k[0] <= 0 || k[4] <= 0) {
            throw std::runtime_error("Expected calibrated pinhole intrinsics and millimeter depth");
        }
        const cv::Size size(width, height);
        // Fixed mount in the house Diffbot model, relative to a floor-level base frame.
        const float cameraHeight = handheld ? 0.0f : 0.792f;
        const float cameraForward = handheld ? 0.0f : 0.286f;
        const rtabmap::Transform optical(0, 0, 1, cameraForward, -1, 0, 0, 0, 0, -1, 0, cameraHeight);
        const rtabmap::CameraModel camera("house_rgbd", k[0], k[4], k[2], k[5], optical, 0, size);
        std::vector<fs::path> frames;
        for (const auto& entry : fs::directory_iterator(dataset / "rgb_sync")) {
            if (entry.is_regular_file() && entry.path().extension() == ".png") {
                frames.push_back(entry.path());
            }
        }
        std::sort(frames.begin(), frames.end());
        if (frames.empty()) {
            throw std::runtime_error("No RGB-D frames found");
        }

        rtabmap::ParametersMap parameters{
            {"Reg/Force3DoF", handheld ? "false" : "true"},
            {"RGBD/LinearUpdate", "0.08"}, {"RGBD/AngularUpdate", "0.10"},
            {"RGBD/CreateOccupancyGrid", "true"},
            {"Grid/RangeMax", "6.0"}, {"Grid/CellSize", "0.05"},
            {"Grid/MapFrameProjection", "true"}, {"Grid/MaxGroundHeight", "0.10"},
            {"Grid/MaxObstacleHeight", "1.8"}, {"Grid/RayTracing", "true"},
            {"Vis/MaxDepth", "6.0"},
        };
        auto odometryParameters = parameters;
        if (depthIcp) {
            // ICP can refine visual registration, or supply the motion estimate
            // independently of visual features. Loop closures still use RGB.
            odometryParameters["Reg/Strategy"] = mode == "depth-assisted" ? "2" : "1";
            odometryParameters["Icp/VoxelSize"] = "0.04";
            odometryParameters["Icp/MaxCorrespondenceDistance"] = "0.15";
            odometryParameters["Icp/CorrespondenceRatio"] = "0.15";
        }
        if (mode == "depth-assisted") {
            parameters = odometryParameters;
        }
        if (recovery) {
            odometryParameters["Odom/ResetCountdown"] = "5";
        }
        std::unique_ptr<rtabmap::Odometry> odometry(rtabmap::Odometry::create(odometryParameters));
        rtabmap::Rtabmap mapper;
        mapper.init(parameters, database.string());
        unsigned processed = 0, tracked = 0, loops = 0, resets = 0;
        double last_mapping = -1;
        for (std::size_t index = 0; index < frames.size(); index += stride) {
            const auto& path = frames[index];
            const auto rgb = cv::imread(path.string(), cv::IMREAD_COLOR);
            const auto depth = cv::imread((dataset / "depth_sync" / path.filename()).string(), cv::IMREAD_UNCHANGED);
            if (rgb.size() != size || depth.size() != size || depth.type() != CV_16UC1) {
                throw std::runtime_error("Invalid RGB-D pair: " + path.filename().string());
            }
            const double stamp = std::stod(path.stem().string());
            rtabmap::SensorData data(rgb, depth, camera, 0, stamp);
            if (depthIcp) {
                // Generate the ICP points from this same depth frame in the camera's local frame.
                cv::Mat points(1, (width / 8 + 1) * (height / 8 + 1), CV_32FC3);
                int count = 0;
                for (int row = 0; row < height; row += 8) {
                    for (int col = 0; col < width; col += 8) {
                        const float z = depth.at<uint16_t>(row, col) * 0.001f;
                        if (z > 0.25f && z < 6.0f) {
                            points.at<cv::Vec3f>(0, count++) = {
                                z + cameraForward, float((k[2] - col) * z / k[0]),
                                cameraHeight + float((k[5] - row) * z / k[4])};
                        }
                    }
                }
                if (count > 0) {
                    data.setLaserScan(rtabmap::LaserScan(points.colRange(0, count).clone(), 0, 6.0f,
                                                        rtabmap::LaserScan::kXYZ));
                }
            }
            rtabmap::OdometryInfo info;
            const rtabmap::Transform pose = odometry->process(data, &info);
            ++processed;
            if (!pose.isNull()) {
                if (tracked > 0 && !info.reg.covariance.empty() && info.reg.covariance.at<double>(0, 0) >= 9999.0) {
                    mapper.triggerNewMap();
                    ++resets;
                    last_mapping = -1;
                }
                ++tracked;
                if (stamp - last_mapping >= 0.24) {
                    mapper.process(data, pose, info.reg.covariance);
                    if (mapper.getLoopClosureId() > 0) {
                        ++loops;
                    }
                    last_mapping = stamp;
                }
            }
            if (processed % 100 == 0) {
                std::cout << "Processed " << processed << ", tracked " << tracked << ", loops " << loops << std::endl;
            }
        }
        const auto nodes = mapper.getLocalOptimizedPoses().size();
        mapper.close();
        std::cout << "Processed " << processed << ", tracked " << tracked << ", loops " << loops
                  << ", resets " << resets << ", optimized nodes " << nodes << std::endl;
        return nodes > 1 ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
