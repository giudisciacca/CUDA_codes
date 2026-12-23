#include "slam/dataset.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string_view>

namespace fs = std::filesystem;

namespace slam {
namespace {

[[noreturn]] void fail(const fs::path& file, const std::string& message) {
    throw std::runtime_error(file.string() + ": " + message);
}

[[noreturn]] void fail(const fs::path& file, std::size_t line, const std::string& message) {
    fail(file, "line " + std::to_string(line) + ": " + message);
}

std::string_view trim(std::string_view s) {
    const char* blanks = " \t\r\n";
    const auto first = s.find_first_not_of(blanks);
    if (first == std::string_view::npos) return {};
    return s.substr(first, s.find_last_not_of(blanks) - first + 1);
}

// Splits on any of the separators, dropping empty fields.
std::vector<std::string_view> split(std::string_view s, const char* separators) {
    std::vector<std::string_view> fields;
    while (true) {
        const auto begin = s.find_first_not_of(separators);
        if (begin == std::string_view::npos) return fields;
        s.remove_prefix(begin);
        const auto end = s.find_first_of(separators);
        fields.push_back(s.substr(0, end));
        if (end == std::string_view::npos) return fields;
        s.remove_prefix(end);
    }
}

// Unlike strtod, from_chars does not depend on the system locale.
template <class T>
bool parse(std::string_view s, T& value) {
    const auto result = std::from_chars(s.data(), s.data() + s.size(), value);
    return result.ec == std::errc() && result.ptr == s.data() + s.size();
}

bool parseFinite(std::string_view s, double& value) {
    return parse(s, value) && std::isfinite(value);
}

// Calls handle(line number, text) for each line that is not empty or a comment.
template <class F>
void forEachLine(const fs::path& file, F handle) {
    std::ifstream in(file);
    if (!in) fail(file, "cannot open file");
    std::string line;
    for (std::size_t number = 1; std::getline(in, line); ++number) {
        const auto text = trim(line);
        if (!text.empty() && text.front() != '#') handle(number, text);
    }
    if (in.bad()) fail(file, "read error");
}

template <class T>
void requireIncreasingTime(const std::vector<T>& samples, const fs::path& file) {
    for (std::size_t i = 1; i < samples.size(); ++i)
        if (samples[i].t_ns <= samples[i - 1].t_ns)
            fail(file, "timestamps are not strictly increasing at sample " + std::to_string(i));
}

// Keeps only the frames that exist on disk, so that a partial download is usable.
std::vector<Frame> existingFrames(std::vector<Frame> listed, const std::string& name,
                                  std::vector<std::string>& warnings) {
    std::vector<Frame> found;
    found.reserve(listed.size());
    for (auto& frame : listed)
        if (fs::is_regular_file(frame.file)) found.push_back(std::move(frame));
    if (found.size() != listed.size())
        warnings.push_back(name + ": " + std::to_string(listed.size() - found.size()) + " of " +
                           std::to_string(listed.size()) + " listed files are missing");
    return found;
}

// ---------------------------------------------------------------- EuRoC

// Row of a EuRoC CSV: an integer timestamp followed by numbers. The timestamp is
// parsed as an integer because a double cannot represent it exactly.
template <std::size_t N>
std::int64_t parseRow(const fs::path& file, std::size_t line, std::string_view text,
                      std::array<double, N>& values) {
    const auto fields = split(text, ", \t");
    if (fields.size() != N + 1)
        fail(file, line, "expected " + std::to_string(N + 1) + " fields, found " +
                             std::to_string(fields.size()));
    std::int64_t t = 0;
    if (!parse(fields[0], t)) fail(file, line, "invalid timestamp");
    for (std::size_t i = 0; i < N; ++i)
        if (!parseFinite(fields[i + 1], values[i])) fail(file, line, "invalid number");
    return t;
}

// Reads the few keys needed from sensor.yaml; this is not a general YAML parser.
class SensorYaml {
public:
    explicit SensorYaml(const fs::path& file) : file_(file) {
        std::ifstream in(file);
        if (!in) fail(file, "cannot open file");
        std::string line;
        while (std::getline(in, line)) text_ += line.substr(0, line.find('#')) + '\n';
    }

    std::vector<double> list(const std::string& key, std::size_t from = 0) const {
        const auto begin = valueOf(key, from);
        const auto open = text_.find_first_not_of(" \t\r\n", begin);
        const auto close = text_.find(']', begin);
        if (open == std::string::npos || text_[open] != '[' || close == std::string::npos)
            fail(file_, "'" + key + "' is not a list");
        return numbers(key, std::string_view(text_).substr(open + 1, close - open - 1));
    }

    double scalar(const std::string& key) const {
        const auto begin = valueOf(key, 0);
        const auto line = std::string_view(text_).substr(begin, text_.find('\n', begin) - begin);
        const auto values = numbers(key, line);
        if (values.size() != 1) fail(file_, "'" + key + "' is not a number");
        return values[0];
    }

    std::string word(const std::string& key) const {
        const auto begin = valueOf(key, 0);
        return std::string(
            trim(std::string_view(text_).substr(begin, text_.find('\n', begin) - begin)));
    }

    // T_BS: sensor to body, 4x4 row-major.
    Pose bodyFromSensor() const {
        const auto m = list("data", valueOf("T_BS", 0));
        if (m.size() != 16) fail(file_, "'T_BS' does not have 16 values");
        return {{m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]}, {m[3], m[7], m[11]}};
    }

private:
    // Position just after "key:", where the key is the first word on its line.
    std::size_t valueOf(const std::string& key, std::size_t from) const {
        const std::string pattern = key + ":";
        for (auto at = text_.find(pattern, from); at != std::string::npos;
             at = text_.find(pattern, at + 1)) {
            const auto before = text_.find_last_not_of(" \t", at == 0 ? 0 : at - 1);
            if (at == 0 || before == std::string::npos || text_[before] == '\n')
                return at + pattern.size();
        }
        fail(file_, "missing key '" + key + "'");
    }

    std::vector<double> numbers(const std::string& key, std::string_view s) const {
        std::vector<double> values;
        for (const auto field : split(s, ", \t\r\n")) {
            values.emplace_back();
            if (!parseFinite(field, values.back())) fail(file_, "invalid number in '" + key + "'");
        }
        return values;
    }

    fs::path file_;
    std::string text_;
};

Pose poseFromQuaternion(double w, double x, double y, double z, const Vec3& t) {
    return {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
             2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
             2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)},
            t};
}

Camera loadEurocCamera(const fs::path& folder, std::vector<std::string>& warnings) {
    Camera camera;
    camera.name = folder.filename().string();

    const auto yamlFile = folder / "sensor.yaml";
    const SensorYaml yaml(yamlFile);
    const auto k = yaml.list("intrinsics");
    if (k.size() != 4) fail(yamlFile, "'intrinsics' does not have 4 values");
    camera.fx = k[0];
    camera.fy = k[1];
    camera.cx = k[2];
    camera.cy = k[3];
    if (yaml.word("camera_model") != "pinhole" ||
        yaml.word("distortion_model") != "radial-tangential")
        fail(yamlFile, "only pinhole cameras with radial-tangential distortion are supported");
    camera.distortion = yaml.list("distortion_coefficients");
    if (camera.distortion.size() != 4)
        fail(yamlFile, "'distortion_coefficients' does not have 4 values");
    camera.bodyFromCamera = yaml.bodyFromSensor();

    const auto csv = folder / "data.csv";
    std::vector<Frame> frames;
    forEachLine(csv, [&](std::size_t line, std::string_view text) {
        const auto fields = split(text, ", \t");
        std::int64_t t = 0;
        if (fields.size() != 2 || !parse(fields[0], t))
            fail(csv, line, "expected 'timestamp,filename'");
        frames.push_back({t, folder / "data" / std::string(fields[1])});
    });
    requireIncreasingTime(frames, csv);
    camera.frames = existingFrames(std::move(frames), camera.name, warnings);
    return camera;
}

Dataset loadEuroc(const fs::path& mav) {
    Dataset data;
    data.format = "EuRoC";

    for (const char* name : {"cam0", "cam1"})
        if (fs::is_directory(mav / name))
            data.cameras.push_back(loadEurocCamera(mav / name, data.warnings));

    const auto imuYaml = mav / "imu0" / "sensor.yaml";
    const SensorYaml yaml(imuYaml);
    data.imuNoise = ImuNoise{yaml.scalar("gyroscope_noise_density"),
                             yaml.scalar("gyroscope_random_walk"),
                             yaml.scalar("accelerometer_noise_density"),
                             yaml.scalar("accelerometer_random_walk")};
    // The rest of the code relies on the body frame being the IMU frame.
    const Pose identity, imuPose = yaml.bodyFromSensor();
    if (imuPose.R != identity.R || imuPose.t != identity.t)
        fail(imuYaml, "expected the IMU frame to be the body frame");

    const auto imuFile = mav / "imu0" / "data.csv";
    forEachLine(imuFile, [&](std::size_t line, std::string_view text) {
        std::array<double, 6> v;
        const auto t = parseRow(imuFile, line, text, v);
        data.imu.push_back({t, {v[0], v[1], v[2]}, {v[3], v[4], v[5]}});
    });
    requireIncreasingTime(data.imu, imuFile);

    const auto truthFile = mav / "state_groundtruth_estimate0" / "data.csv";
    if (!fs::exists(truthFile)) {
        data.warnings.push_back("no ground truth found");
        return data;
    }
    forEachLine(truthFile, [&](std::size_t line, std::string_view text) {
        std::array<double, 16> v;  // position, quaternion wxyz, velocity, gyro bias, accel bias
        const auto t = parseRow(truthFile, line, text, v);
        const double norm = std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5] + v[6] * v[6]);
        if (std::abs(norm - 1) > 1e-2) fail(truthFile, line, "quaternion is not normalized");
        data.groundTruth.push_back({t,
                                    poseFromQuaternion(v[3] / norm, v[4] / norm, v[5] / norm,
                                                       v[6] / norm, {v[0], v[1], v[2]}),
                                    {v[7], v[8], v[9]},
                                    {v[10], v[11], v[12]},
                                    {v[13], v[14], v[15]}});
    });
    requireIncreasingTime(data.groundTruth, truthFile);
    data.hasInertialGroundTruth = !data.groundTruth.empty();
    return data;
}

// ---------------------------------------------------------------- KITTI

using Matrix34 = std::array<double, 12>;  // row-major

Matrix34 parseMatrix34(const fs::path& file, std::size_t line, std::string_view text) {
    const auto fields = split(text, " \t");
    if (fields.size() != 12) fail(file, line, "expected 12 numbers");
    Matrix34 m;
    for (std::size_t i = 0; i < 12; ++i)
        if (!parseFinite(fields[i], m[i])) fail(file, line, "invalid number");
    return m;
}

Pose poseFromMatrix34(const Matrix34& m) {
    return {{m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]}, {m[3], m[7], m[11]}};
}

Dataset loadKitti(const fs::path& folder) {
    Dataset data;
    data.format = "KITTI odometry";

    std::vector<std::int64_t> times;
    const auto timesFile = folder / "times.txt";
    forEachLine(timesFile, [&](std::size_t line, std::string_view text) {
        double seconds = 0;
        if (!parseFinite(text, seconds)) fail(timesFile, line, "invalid timestamp");
        times.push_back(std::llround(seconds * 1e9));
    });

    std::array<std::optional<Matrix34>, 4> projection;
    std::optional<Matrix34> cameraFromLidar;
    const auto calibFile = folder / "calib.txt";
    forEachLine(calibFile, [&](std::size_t line, std::string_view text) {
        const auto colon = text.find(':');
        if (colon == std::string_view::npos) fail(calibFile, line, "expected 'name: values'");
        const auto key = text.substr(0, colon);
        const auto values = text.substr(colon + 1);
        if (key.size() == 2 && key[0] == 'P' && key[1] >= '0' && key[1] <= '3')
            projection[key[1] - '0'] = parseMatrix34(calibFile, line, values);
        else if (key == "Tr")
            cameraFromLidar = parseMatrix34(calibFile, line, values);
    });

    const auto listFrames = [&](const std::string& name, const char* extension) {
        std::vector<Frame> frames;
        for (std::size_t i = 0; i < times.size(); ++i) {
            char number[32];
            std::snprintf(number, sizeof number, "%06zu", i);
            frames.push_back({times[i], folder / name / (std::string(number) + extension)});
        }
        requireIncreasingTime(frames, timesFile);
        return existingFrames(std::move(frames), name, data.warnings);
    };

    for (int i = 0; i < 4; ++i) {
        const auto name = "image_" + std::to_string(i);
        if (!fs::is_directory(folder / name)) continue;
        if (!projection[i]) fail(calibFile, "missing P" + std::to_string(i));
        // Images are rectified: P = K [I | t], with t from camera 0 to camera i.
        const auto& P = *projection[i];
        Camera camera;
        camera.name = name;
        camera.fx = P[0];
        camera.fy = P[5];
        camera.cx = P[2];
        camera.cy = P[6];
        if (camera.fx <= 0 || camera.fy <= 0) fail(calibFile, "focal length is not positive");
        const double tz = P[11];
        camera.bodyFromCamera.t = {-(P[3] - camera.cx * tz) / camera.fx,
                                   -(P[7] - camera.cy * tz) / camera.fy, -tz};
        camera.frames = listFrames(name, ".png");
        data.cameras.push_back(std::move(camera));
    }

    if (fs::is_directory(folder / "velodyne")) {
        if (!cameraFromLidar) fail(calibFile, "missing Tr (LiDAR to camera transform)");
        data.bodyFromLidar = poseFromMatrix34(*cameraFromLidar);
        data.lidar = listFrames("velodyne", ".bin");
    }

    const auto truthFile =
        folder.parent_path().parent_path() / "poses" / (folder.filename().string() + ".txt");
    if (!fs::exists(truthFile)) {
        data.warnings.push_back("no ground truth found (KITTI publishes it for 00-10 only)");
        return data;
    }
    forEachLine(truthFile, [&](std::size_t line, std::string_view text) {
        const auto m = parseMatrix34(truthFile, line, text);
        const auto i = data.groundTruth.size();
        if (i >= times.size()) fail(truthFile, line, "more poses than timestamps");
        data.groundTruth.push_back({times[i], poseFromMatrix34(m)});
    });
    if (data.groundTruth.size() != times.size())
        fail(truthFile, "fewer poses than timestamps");
    return data;
}

}  // namespace

Dataset loadDataset(const fs::path& given) {
    if (!fs::is_directory(given)) fail(given, "folder not found");
    // Resolve "." and trailing slashes: KITTI needs the folder's name and parents.
    const auto folder = fs::canonical(given);

    Dataset data;
    if (fs::is_directory(folder / "mav0"))
        data = loadEuroc(folder / "mav0");
    else if (fs::is_directory(folder / "imu0"))
        data = loadEuroc(folder);
    else if (fs::is_regular_file(folder / "calib.txt") && fs::is_regular_file(folder / "times.txt"))
        data = loadKitti(folder);
    else
        fail(folder, "unknown format: expected a EuRoC sequence (containing mav0) or a KITTI "
                     "odometry sequence (containing calib.txt and times.txt)");

    bool hasFrames = !data.lidar.empty();
    for (const auto& camera : data.cameras) hasFrames |= !camera.frames.empty();
    if (!hasFrames) fail(folder, "no images or LiDAR scans found");
    return data;
}

std::vector<LidarPoint> loadLidarScan(const fs::path& file) {
    std::ifstream in(file, std::ios::binary | std::ios::ate);
    if (!in) fail(file, "cannot open file");
    const auto bytes = static_cast<std::size_t>(in.tellg());
    if (bytes == 0 || bytes % sizeof(LidarPoint) != 0)
        fail(file, "size is not a positive multiple of 16 bytes");
    std::vector<LidarPoint> points(bytes / sizeof(LidarPoint));
    in.seekg(0);
    if (!in.read(reinterpret_cast<char*>(points.data()), static_cast<std::streamsize>(bytes)))
        fail(file, "read error");
    return points;
}

}  // namespace slam
