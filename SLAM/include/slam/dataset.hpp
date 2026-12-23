#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace slam {

using Vec3 = std::array<double, 3>;

// Rigid transform. "aFromB" maps coordinates in frame B to frame A:
// x_a = R * x_b + t. R is row-major.
struct Pose {
    std::array<double, 9> R{1, 0, 0, 0, 1, 0, 0, 0, 1};
    Vec3 t{0, 0, 0};
};

// All timestamps are in nanoseconds.
struct ImuSample {
    std::int64_t t_ns;
    Vec3 gyro;   // rad/s
    Vec3 accel;  // m/s^2, includes the reaction to gravity
};

// Continuous-time noise densities, as given by the dataset.
struct ImuNoise {
    double gyroNoise;    // rad / s / sqrt(Hz)
    double gyroWalk;     // rad / s^2 / sqrt(Hz)
    double accelNoise;   // m / s^2 / sqrt(Hz)
    double accelWalk;    // m / s^3 / sqrt(Hz)
};

// A measurement stored in its own file. It is read only when needed, because a
// whole sequence does not fit comfortably in memory.
struct Frame {
    std::int64_t t_ns;
    std::filesystem::path file;
};

struct Camera {
    std::string name;
    double fx = 0, fy = 0, cx = 0, cy = 0;  // pixels
    std::vector<double> distortion;  // radial-tangential k1 k2 p1 p2; empty if rectified
    Pose bodyFromCamera;
    std::vector<Frame> frames;
};

struct GroundTruth {
    std::int64_t t_ns;
    Pose worldFromBody;
    // Only filled when Dataset::hasInertialGroundTruth is true.
    Vec3 velocity{};
    Vec3 gyroBias{};
    Vec3 accelBias{};
};

// Body frame: the IMU for EuRoC, the left grayscale camera for KITTI.
struct Dataset {
    std::string format;
    std::vector<ImuSample> imu;
    std::optional<ImuNoise> imuNoise;
    std::vector<Camera> cameras;
    std::vector<Frame> lidar;
    Pose bodyFromLidar;
    std::vector<GroundTruth> groundTruth;  // may be empty
    bool hasInertialGroundTruth = false;
    std::vector<std::string> warnings;     // e.g. listed frames missing on disk
};

struct Image {
    int width = 0, height = 0;
    std::vector<std::uint8_t> pixels;  // grayscale, row-major
};

struct LidarPoint {
    float x, y, z, intensity;  // metres, LiDAR frame
};
static_assert(sizeof(LidarPoint) == 16, "must match the KITTI file layout and float4");

// All functions throw std::runtime_error, naming the file, on invalid input.

// Detects the format from the folder contents:
//   EuRoC: the sequence folder (containing mav0) or mav0 itself
//   KITTI odometry: <root>/sequences/NN, with poses in <root>/poses/NN.txt
Dataset loadDataset(const std::filesystem::path& folder);

// Non-interlaced grayscale or RGB PNG, 8 or 16 bit. Converted to 8-bit gray.
Image loadPng(const std::filesystem::path& file);

// KITTI Velodyne scan (.bin).
std::vector<LidarPoint> loadLidarScan(const std::filesystem::path& file);

}  // namespace slam
