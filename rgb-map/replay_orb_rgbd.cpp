#include "System.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>

namespace fs = std::filesystem;

int main(int argc, char** argv) {
    if (argc != 5) {
        std::cerr << "Usage: rgbd_replay DATASET VOCABULARY SETTINGS TRAJECTORY_NS\n";
        return 2;
    }

    try {
        const fs::path dataset(argv[1]);
        std::vector<fs::path> frames;
        for (const auto& entry : fs::directory_iterator(dataset / "rgb_sync")) {
            if (entry.is_regular_file() && entry.path().extension() == ".png") {
                frames.push_back(entry.path());
            }
        }
        std::sort(frames.begin(), frames.end());
        if (frames.size() < 2) {
            throw std::runtime_error("At least two RGB-D pairs are required");
        }

        ORB_SLAM3::System slam(argv[2], argv[3], ORB_SLAM3::System::RGBD, false);
        const double startStamp = std::stod(frames.front().stem().string());
        for (const auto& path : frames) {
            const auto rgb = cv::imread(path.string(), cv::IMREAD_COLOR);
            const auto depth = cv::imread(
                (dataset / "depth_sync" / path.filename()).string(), cv::IMREAD_UNCHANGED);
            if (rgb.empty() || depth.type() != CV_16UC1 || depth.size() != rgb.size()) {
                slam.Shutdown();
                throw std::runtime_error("Invalid RGB-D pair: " + path.filename().string());
            }
            const auto start = std::chrono::steady_clock::now();
            slam.TrackRGBD(rgb, depth, std::stod(path.stem().string()) - startStamp);
            std::this_thread::sleep_until(start + std::chrono::milliseconds(40));
        }
        slam.Shutdown();
        slam.SaveTrajectoryEuRoC(argv[4]);
        if (!fs::exists(argv[4]) || fs::file_size(argv[4]) == 0) {
            throw std::runtime_error("ORB-SLAM3 returned no tracked trajectory");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
