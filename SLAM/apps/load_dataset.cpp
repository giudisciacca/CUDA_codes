// Loads a dataset from a local folder and prints what it contains.

#include "slam/dataset.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>

namespace {

template <class T>
void printStream(const char* name, const std::vector<T>& samples) {
    std::printf("%-12s %7zu samples", name, samples.size());
    if (samples.size() > 1) {
        const double seconds = (samples.back().t_ns - samples.front().t_ns) * 1e-9;
        std::printf(", %8.2f s, %7.2f Hz", seconds, (samples.size() - 1) / seconds);
    }
    std::printf("\n");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr,
                     "Usage: load_dataset <folder>\n"
                     "  EuRoC:          the sequence folder, containing mav0\n"
                     "  KITTI odometry: <root>/sequences/NN\n");
        return 2;
    }
    try {
        const auto data = slam::loadDataset(argv[1]);
        std::printf("Format: %s\n", data.format.c_str());
        if (!data.imu.empty()) printStream("imu", data.imu);
        for (const auto& camera : data.cameras) printStream(camera.name.c_str(), camera.frames);
        if (!data.lidar.empty()) printStream("lidar", data.lidar);
        if (!data.groundTruth.empty()) printStream("ground truth", data.groundTruth);

        // Read the first file of each stream to check that the contents are usable.
        for (const auto& camera : data.cameras) {
            if (camera.frames.empty()) continue;
            const auto image = slam::loadPng(camera.frames.front().file);
            std::printf("%s: %dx%d, fx %.2f fy %.2f cx %.2f cy %.2f\n", camera.name.c_str(),
                        image.width, image.height, camera.fx, camera.fy, camera.cx, camera.cy);
        }
        if (!data.lidar.empty())
            std::printf("first scan: %zu points\n",
                        slam::loadLidarScan(data.lidar.front().file).size());

        for (const auto& warning : data.warnings)
            std::fprintf(stderr, "Warning: %s\n", warning.c_str());
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Error: %s\n", error.what());
        return 1;
    }
}
