// Builds small synthetic datasets in a temporary folder and checks how they load.
// Usage: test_dataset <folder with the PNG fixtures>

#include "slam/dataset.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iterator>
#include <stdexcept>

namespace fs = std::filesystem;

namespace {

int failures = 0;

void check(bool ok, const char* what, int line) {
    if (ok) return;
    ++failures;
    std::printf("FAILED line %d: %s\n", line, what);
}
#define CHECK(condition) check((condition), #condition, __LINE__)

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

// True if f throws a runtime_error whose message contains `text`.
bool fails(const std::function<void()>& f, const std::string& text) {
    try {
        f();
    } catch (const std::runtime_error& error) {
        if (std::string(error.what()).find(text) != std::string::npos) return true;
        std::printf("unexpected message: %s\n", error.what());
    }
    return false;
}

void write(const fs::path& file, const std::string& content) {
    fs::create_directories(file.parent_path());
    std::ofstream out(file, std::ios::binary);
    out << content;
    if (!out) throw std::runtime_error("cannot write " + file.string());
}

std::string read(const fs::path& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + file.string());
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// Formula used to generate the fixtures.
int pattern(int x, int y) { return (x * x / 7 + y * 3 + (x * y) % 5) & 255; }

void testPng(const fs::path& fixtures, const fs::path& temp) {
    for (const char* name : {"gray8.png", "gray8_stored.png", "gray16.png"}) {
        const auto image = slam::loadPng(fixtures / name);
        CHECK(image.width == 61 && image.height == 40);
        bool same = image.pixels.size() == 61 * 40;
        for (int y = 0; same && y < 40; ++y)
            for (int x = 0; x < 61; ++x) same = same && image.pixels[y * 61 + x] == pattern(x, y);
        CHECK(same);
    }

    const auto rgb = slam::loadPng(fixtures / "rgb8.png");
    bool same = rgb.width == 61 && rgb.height == 40;
    for (int y = 0; same && y < 40; ++y)
        for (int x = 0; x < 61; ++x) {
            const int r = pattern(x, y), g = (x * 4) & 255, b = (y * 6) & 255;
            same = same && rgb.pixels[y * 61 + x] == (299 * r + 587 * g + 114 * b + 500) / 1000;
        }
    CHECK(same);

    // Damaged files must be rejected or decoded, never crash. Truncation is always an error.
    // The two files use fixed and dynamic Huffman codes respectively.
    const auto damagedFile = temp / "damaged.png";
    for (const char* name : {"gray8.png", "rgb8.png"}) {
        const auto original = read(fixtures / name);
        bool truncationRejected = true;
        for (std::size_t size = 0; size < original.size(); size += 61) {
            write(damagedFile, original.substr(0, size));
            truncationRejected =
                truncationRejected && fails([&] { slam::loadPng(damagedFile); }, "");
        }
        CHECK(truncationRejected);
        // Skip the size fields (bytes 16-23), which could request a huge allocation.
        for (std::size_t at = 24; at < original.size(); at += 11) {
            auto damaged = original;
            damaged[at] = static_cast<char>(damaged[at] ^ 0x55);
            write(damagedFile, damaged);
            try {
                slam::loadPng(damagedFile);
            } catch (const std::runtime_error&) {
            }
        }
    }
}

void testEuroc
(const fs::path& fixtures, const fs::path& root) {
    const auto mav = root / "mav0";
    // Same layout as the published files: comments, multi-line matrix, CRLF line ends.
    write(mav / "cam0/sensor.yaml",
          "%YAML:1.0\n# camera\nsensor_type: camera\n\nT_BS:\n  cols: 4\n  rows: 4\n"
          "  data: [0.0, -1.0, 0.0, 0.1,\n         1.0, 0.0, 0.0, 0.2,\n"
          "         0.0, 0.0, 1.0, 0.3,\n         0.0, 0.0, 0.0, 1.0]\n"
          "rate_hz: 20\nresolution: [61, 40]\ncamera_model: pinhole\n"
          "intrinsics: [458.654, 457.296, 367.215, 248.375] #fu, fv, cu, cv\n"
          "distortion_model: radial-tangential\n"
          "distortion_coefficients: [-0.28, 0.07, 0.0002, 1.76e-05]\n");
    write(mav / "cam0/data.csv",
          "#timestamp [ns],filename\r\n"
          "1403636579763555584,1403636579763555584.png\r\n"
          "1403636579813555456,1403636579813555456.png\r\n"
          "1403636579863555584,missing.png\r\n");
    for (const char* name : {"1403636579763555584.png", "1403636579813555456.png"}) {
        fs::create_directories(mav / "cam0/data");
        fs::copy_file(fixtures / "gray8.png", mav / "cam0/data" / name);
    }
    write(mav / "imu0/sensor.yaml",
          "#Default imu sensor yaml file\nsensor_type: imu\nT_BS:\n  cols: 4\n  rows: 4\n"
          "  data: [1.0, 0.0, 0.0, 0.0,\n         0.0, 1.0, 0.0, 0.0,\n"
          "         0.0, 0.0, 1.0, 0.0,\n         0.0, 0.0, 0.0, 1.0]\nrate_hz: 200\n"
          "gyroscope_noise_density: 1.6968e-04     # [ rad / s / sqrt(Hz) ]\n"
          "gyroscope_random_walk: 1.9393e-05\naccelerometer_noise_density: 2.0000e-3\n"
          "accelerometer_random_walk: 3.0000e-3\n");
    const std::string imu =
        "#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n"
        "1403636579758555392,-0.1,0.2,0.3,8.1,-0.4,-2.4\n"
        "1403636579763555584,-0.2,0.3,0.4,8.2,-0.5,-2.5\n";
    write(mav / "imu0/data.csv", imu);
    // Rotation of +90 degrees about z.
    const auto truthFile = mav / "state_groundtruth_estimate0/data.csv";
    write(truthFile,
          "#timestamp, p, q, v, bg, ba\n"
          "1403636579763555584,4,5,6,0.70710678118654757,0,0,0.70710678118654757,"
          "1,2,3,0.01,0.02,0.03,0.1,0.2,0.3\n");

    const auto data = slam::loadDataset(root);
    CHECK(data.format == "EuRoC");
    CHECK(data.imu.size() == 2);
    CHECK(data.imu[1].t_ns == 1403636579763555584);  // exact, not rounded to a double
    CHECK(data.imu[0].gyro == (slam::Vec3{-0.1, 0.2, 0.3}));
    CHECK(data.imu[0].accel == (slam::Vec3{8.1, -0.4, -2.4}));
    CHECK(data.imuNoise && data.imuNoise->gyroNoise == 1.6968e-04);
    CHECK(data.imuNoise && data.imuNoise->gyroWalk == 1.9393e-05);
    CHECK(data.imuNoise && data.imuNoise->accelNoise == 2e-3);
    CHECK(data.imuNoise && data.imuNoise->accelWalk == 3e-3);

    CHECK(data.cameras.size() == 1);
    const auto& camera = data.cameras.at(0);
    CHECK(camera.fx == 458.654 && camera.fy == 457.296);
    CHECK(camera.cx == 367.215 && camera.cy == 248.375);
    CHECK(camera.distortion == (std::vector<double>{-0.28, 0.07, 0.0002, 1.76e-05}));
    CHECK(camera.bodyFromCamera.R == (std::array<double, 9>{0, -1, 0, 1, 0, 0, 0, 0, 1}));
    CHECK(camera.bodyFromCamera.t == (slam::Vec3{0.1, 0.2, 0.3}));
    CHECK(camera.frames.size() == 2);
    CHECK(data.warnings.size() == 1);
    CHECK(slam::loadPng(camera.frames.at(1).file).width == 61);

    CHECK(data.hasInertialGroundTruth && data.groundTruth.size() == 1);
    const auto& truth = data.groundTruth.at(0);
    const double expected[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
    for (int i = 0; i < 9; ++i) CHECK(near(truth.worldFromBody.R[i], expected[i]));
    CHECK(truth.worldFromBody.t == (slam::Vec3{4, 5, 6}));
    CHECK(truth.velocity == (slam::Vec3{1, 2, 3}));
    CHECK(truth.gyroBias == (slam::Vec3{0.01, 0.02, 0.03}));
    CHECK(truth.accelBias == (slam::Vec3{0.1, 0.2, 0.3}));

    CHECK(slam::loadDataset(mav).imu.size() == 2);  // mav0 itself is accepted

    const auto load = [&] { slam::loadDataset(root); };
    write(mav / "imu0/data.csv", imu + "1403636579768555520,1,2,3\n");
    CHECK(fails(load, "line 4: expected 7 fields"));
    write(mav / "imu0/data.csv", imu + "1403636579768555520,1,2,3,4,5,abc\n");
    CHECK(fails(load, "line 4: invalid number"));
    write(mav / "imu0/data.csv", imu + "1403636579763555584,1,2,3,4,5,6\n");
    CHECK(fails(load, "not strictly increasing"));
    write(mav / "imu0/data.csv", imu);
    fs::remove(truthFile);
    const auto withoutTruth = slam::loadDataset(root);
    CHECK(withoutTruth.groundTruth.empty() && !withoutTruth.hasInertialGroundTruth);
}

void testKitti(const fs::path& fixtures, const fs::path& root) {
    const auto sequence = root / "sequences/00";
    write(sequence / "times.txt", "0.000000e+00\n1.037300e-01\n");
    // P1 = K [I | t] with fx = 700, cx = 600, cy = 180 and t = (-0.5, 0, 0.01).
    const std::string calib =
        "P0: 700 0 600 0 0 700 180 0 0 0 1 0\n"
        "P1: 700 0 600 -344 0 700 180 1.8 0 0 1 0.01\n"
        "Tr: 0 -1 0 0.1 0 0 -1 0.2 1 0 0 0.3\n";
    write(sequence / "calib.txt", calib);
    for (const char* camera : {"image_0", "image_1"})
        for (const char* name : {"000000.png", "000001.png"}) {
            fs::create_directories(sequence / camera);
            fs::copy_file(fixtures / "gray8.png", sequence / camera / name);
        }
    const float points[8] = {1, 2, 3, 0.5f, -4, 5, -6, 0.25f};
    const std::string scan(reinterpret_cast<const char*>(points), sizeof points);
    write(sequence / "velodyne/000000.bin", scan);
    write(sequence / "velodyne/000001.bin", scan);
    const auto poses = root / "poses/00.txt";
    write(poses, "1 0 0 0 0 1 0 0 0 0 1 0\n0 0 1 7 0 1 0 8 -1 0 0 9\n");

    const auto data = slam::loadDataset(sequence);
    CHECK(data.format == "KITTI odometry");
    CHECK(data.imu.empty() && !data.imuNoise && !data.hasInertialGroundTruth);
    CHECK(data.warnings.empty());
    CHECK(data.cameras.size() == 2 && data.lidar.size() == 2);
    CHECK(data.lidar.at(1).t_ns == 103730000);
    const auto& t = data.cameras.at(1).bodyFromCamera.t;
    CHECK(near(t[0], 0.5) && near(t[1], 0) && near(t[2], -0.01));
    CHECK(data.bodyFromLidar.R == (std::array<double, 9>{0, -1, 0, 0, 0, -1, 1, 0, 0}));
    CHECK(data.bodyFromLidar.t == (slam::Vec3{0.1, 0.2, 0.3}));
    CHECK(data.groundTruth.size() == 2);
    CHECK(data.groundTruth.at(1).worldFromBody.t == (slam::Vec3{7, 8, 9}));
    CHECK(data.groundTruth.at(1).worldFromBody.R ==
          (std::array<double, 9>{0, 0, 1, 0, 1, 0, -1, 0, 0}));

    const auto cloud = slam::loadLidarScan(data.lidar.at(0).file);
    CHECK(cloud.size() == 2);
    CHECK(cloud.at(1).x == -4 && cloud.at(1).y == 5 && cloud.at(1).z == -6 &&
          cloud.at(1).intensity == 0.25f);

    // The sequence number must be found with a relative path too.
    const auto previous = fs::current_path();
    fs::current_path(sequence);
    CHECK(slam::loadDataset(".").groundTruth.size() == 2);
    fs::current_path(previous);

    write(root / "broken.bin", scan.substr(0, 20));
    CHECK(fails([&] { slam::loadLidarScan(root / "broken.bin"); }, "multiple of 16"));
    const auto load = [&] { slam::loadDataset(sequence); };
    write(poses, "1 0 0 0 0 1 0 0 0 0 1 0\n");
    CHECK(fails(load, "fewer poses"));
    fs::remove(poses);
    CHECK(slam::loadDataset(sequence).groundTruth.empty());
    write(sequence / "calib.txt", calib.substr(0, calib.find("Tr:")));
    CHECK(fails(load, "missing Tr"));
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "Usage: test_dataset <fixture folder>\n");
        return 2;
    }
    const fs::path fixtures = fs::absolute(argv[1]);
    const auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
    const auto temp = fs::temp_directory_path() / ("slam_test_" + std::to_string(stamp));
    try {
        fs::create_directories(temp / "empty");
        testPng(fixtures, temp);
        testEuroc(fixtures, temp / "euroc");
        testKitti(fixtures, temp / "kitti");
        CHECK(fails([&] { slam::loadDataset(temp / "absent"); }, "folder not found"));
        CHECK(fails([&] { slam::loadDataset(temp / "empty"); }, "unknown format"));
    } catch (const std::exception& error) {
        ++failures;
        std::printf("FAILED: unexpected exception: %s\n", error.what());
    }
    std::error_code ignored;
    fs::remove_all(temp, ignored);
    if (failures == 0) std::printf("All tests passed\n");
    return failures == 0 ? 0 : 1;
}
