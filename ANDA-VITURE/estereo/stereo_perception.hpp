// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace anda_viture {

struct Vec3d { double x = 0.0, y = 0.0, z = 0.0; };
struct Quatd { double x = 0.0, y = 0.0, z = 0.0, w = 1.0; };

inline Vec3d operator+(Vec3d a, Vec3d b)
{
    return {a.x+b.x, a.y+b.y, a.z+b.z};
}

inline Vec3d rotate(const Quatd& q, Vec3d v)
{
    const Vec3d u{q.x, q.y, q.z};
    const Vec3d uv{u.y*v.z - u.z*v.y, u.z*v.x - u.x*v.z, u.x*v.y - u.y*v.x};
    const Vec3d uuv{u.y*uv.z - u.z*uv.y, u.z*uv.x - u.x*uv.z, u.x*uv.y - u.y*uv.x};
    return {v.x + 2.0*(q.w*uv.x + uuv.x),
            v.y + 2.0*(q.w*uv.y + uuv.y),
            v.z + 2.0*(q.w*uv.z + uuv.z)};
}

struct StereoFrame {
    std::vector<std::uint8_t> left;
    std::vector<std::uint8_t> right;
    int width = 0;
    int height = 0;
    double timestamp = 0.0;
    std::chrono::steady_clock::time_point received;
    std::uint64_t sequence = 0;
};

struct DepthPoint {
    Vec3d left_camera;  // VITURE/OpenCV camera axes: right, down, forward.
    std::uint8_t confidence = 0;
    int left_x = 0, left_y = 0, right_x = 0, right_y = 0;
};

struct StereoStats {
    std::size_t candidates = 0;
    std::size_t matches = 0;
    double mean_cost = 0.0;
};

struct StereoCalibration {
    int width = 640;
    int height = 480;
    std::array<double, 9> k1{};
    std::array<double, 5> d1{};
    std::array<double, 9> k2{};
    std::array<double, 5> d2{};
    std::array<double, 9> r{};
    Vec3d t;
    Vec3d camera_to_head_position;
    Quatd camera_to_head_rotation;
    bool verified_for_this_device = false;

    static bool numbers_after(const std::string& json, const std::string& key,
                              double* out, std::size_t count)
    {
        const auto key_pos = json.find("\"" + key + "\"");
        if (key_pos == std::string::npos) return false;
        auto pos = json.find('[', key_pos);
        if (pos == std::string::npos) return false;
        ++pos;
        for (std::size_t i = 0; i < count; ++i) {
            while (pos < json.size() && !(json[pos] == '-' || json[pos] == '+' ||
                   json[pos] == '.' || (json[pos] >= '0' && json[pos] <= '9'))) ++pos;
            if (pos >= json.size()) return false;
            char* end = nullptr;
            out[i] = std::strtod(json.c_str() + pos, &end);
            if (end == json.c_str() + pos || !std::isfinite(out[i])) return false;
            pos = static_cast<std::size_t>(end - json.c_str());
        }
        return true;
    }

    static bool integer_after(const std::string& json, const std::string& key, int& value)
    {
        const auto key_pos = json.find("\"" + key + "\"");
        if (key_pos == std::string::npos) return false;
        const auto colon = json.find(':', key_pos);
        if (colon == std::string::npos) return false;
        value = std::atoi(json.c_str() + colon + 1);
        return value > 0;
    }

    bool load(const std::string& path, std::string& error)
    {
        std::ifstream input(path);
        if (!input) { error = "No se pudo abrir la calibración: " + path; return false; }
        const std::string json((std::istreambuf_iterator<char>(input)),
                               std::istreambuf_iterator<char>());
        double values[9];
        if (!integer_after(json, "width", width) || !integer_after(json, "height", height) ||
            !numbers_after(json, "k1", k1.data(), k1.size()) ||
            !numbers_after(json, "d1", d1.data(), d1.size()) ||
            !numbers_after(json, "k2", k2.data(), k2.size()) ||
            !numbers_after(json, "d2", d2.data(), d2.size()) ||
            !numbers_after(json, "r", r.data(), r.size())) {
            error = "Faltan matrices intrínsecas/extrínsecas en la calibración.";
            return false;
        }
        double translation[3], camera_to_head[7];
        if (!numbers_after(json, "t", translation, 3) ||
            !numbers_after(json, "camera_to_head", camera_to_head, 7)) {
            error = "Faltan la traslación estéreo o la pose cámara-cabeza.";
            return false;
        }
        t = {translation[0], translation[1], translation[2]};
        camera_to_head_position = {camera_to_head[0], camera_to_head[1], camera_to_head[2]};
        if (json.find("tx,ty,tz,qw,qx,qy,qz") != std::string::npos) {
            camera_to_head_rotation = {camera_to_head[4], camera_to_head[5],
                                       camera_to_head[6], camera_to_head[3]};
        } else {
            camera_to_head_rotation = {camera_to_head[3], camera_to_head[4],
                                       camera_to_head[5], camera_to_head[6]};
        }
        const auto verified_pos = json.find("\"verified_for_this_device\"");
        verified_for_this_device = verified_pos != std::string::npos &&
            json.find("true", verified_pos) < json.find_first_of(",}\n", verified_pos);
        if (std::abs(k1[0]) < 1.0 || std::abs(k1[4]) < 1.0 ||
            std::abs(k2[0]) < 1.0 || std::abs(k2[4]) < 1.0 ||
            std::abs(t.x) + std::abs(t.y) + std::abs(t.z) < 0.01) {
            error = "La calibración estéreo tiene valores inválidos.";
            return false;
        }
        return true;
    }
};

class StereoMatcher {
public:
    explicit StereoMatcher(StereoCalibration calibration) : calibration_(std::move(calibration)) {}

    bool calibration_verified() const { return calibration_.verified_for_this_device; }

    bool process(const StereoFrame& frame, std::vector<DepthPoint>& points,
                 StereoStats& stats, std::string& error) const
    {
        points.clear();
        stats = {};
        const std::size_t expected = static_cast<std::size_t>(frame.width) * frame.height;
        if (frame.width < 32 || frame.height < 32 || frame.left.size() != expected ||
            frame.right.size() != expected) {
            error = "Par estéreo vacío o con dimensiones inválidas.";
            return false;
        }
        StereoCalibration c = calibration_;
        if (frame.width != c.width || frame.height != c.height) {
            const double sx = static_cast<double>(frame.width) / c.width;
            const double sy = static_cast<double>(frame.height) / c.height;
            if (std::abs(sx - sy) > 1e-3) {
                error = "La resolución de cámara no conserva el aspecto de la calibración.";
                return false;
            }
            c.k1[0] *= sx; c.k1[2] *= sx; c.k1[4] *= sy; c.k1[5] *= sy;
            c.k2[0] *= sx; c.k2[2] *= sx; c.k2[4] *= sy; c.k2[5] *= sy;
        }

        const auto census_left = census(frame.left, frame.width, frame.height);
        const auto census_right = census(frame.right, frame.width, frame.height);
        // Sparse grid keeps the result fresh on the UNO Q while Carina tracks pose.
        const int step = std::max(2, frame.width / 96);
        constexpr int kDepthSteps = 96;
        constexpr double kInvDepthNear = 1.0 / 8.0;
        constexpr double kInvDepthFar = 1.0 / 0.28;
        const double inv_step = (kInvDepthFar - kInvDepthNear) / (kDepthSteps - 1);
        double total_cost = 0.0;

        for (int y = 3; y < frame.height - 3; y += step) {
            for (int x = 3; x < frame.width - 3; x += step) {
                ++stats.candidates;
                const Vec3d ray = undistort(x, y, c.k1, c.d1);
                const std::size_t left_idx = static_cast<std::size_t>(y) * frame.width + x;
                const std::uint32_t reference = census_left[left_idx];
                int best_cost = 1000, second_cost = 1000;
                int best_rx = -1, best_ry = -1;
                double best_inverse_depth = 0.0;
                for (int i = 0; i < kDepthSteps; ++i) {
                    const double inverse_depth = kInvDepthNear + inv_step * i;
                    const double z = 1.0 / inverse_depth;
                    const Vec3d p1{ray.x * z, ray.y * z, z};
                    const Vec3d p2 = apply_rotation(c.r, p1) + c.t;
                    if (p2.z <= 0.05) continue;
                    int rx = 0, ry = 0;
                    if (!project(p2, c.k2, c.d2, rx, ry, frame.width, frame.height)) continue;
                    if (std::abs(rx - best_rx) <= 1 && std::abs(ry - best_ry) <= 1) continue;
                    const std::size_t right_idx = static_cast<std::size_t>(ry) * frame.width + rx;
                    const int cost = __builtin_popcount(reference ^ census_right[right_idx]);
                    if (cost < best_cost) {
                        second_cost = best_cost;
                        best_cost = cost;
                        best_rx = rx;
                        best_ry = ry;
                        best_inverse_depth = inverse_depth;
                    } else if (cost < second_cost) {
                        second_cost = cost;
                    }
                }
                if (best_rx < 0 || best_cost > 10 || second_cost - best_cost < 2) continue;
                const double z = 1.0 / best_inverse_depth;
                points.push_back({{ray.x * z, ray.y * z, z},
                                  static_cast<std::uint8_t>(std::clamp(24 - best_cost, 0, 24) * 255 / 24),
                                  x, y, best_rx, best_ry});
                ++stats.matches;
                total_cost += best_cost;
            }
        }
        stats.mean_cost = stats.matches ? total_cost / stats.matches : 0.0;
        return true;
    }

    Vec3d camera_to_head(Vec3d point) const
    {
        const Vec3d rotated = rotate(calibration_.camera_to_head_rotation, point);
        return rotated + calibration_.camera_to_head_position;
    }

private:
    StereoCalibration calibration_;

    static Vec3d apply_rotation(const std::array<double, 9>& m, Vec3d p)
    {
        return {m[0]*p.x + m[1]*p.y + m[2]*p.z,
                m[3]*p.x + m[4]*p.y + m[5]*p.z,
                m[6]*p.x + m[7]*p.y + m[8]*p.z};
    }

    static std::vector<std::uint32_t> census(const std::vector<std::uint8_t>& image,
                                              int width, int height)
    {
        std::vector<std::uint32_t> out(static_cast<std::size_t>(width) * height);
        for (int y = 2; y < height - 2; ++y) {
            for (int x = 2; x < width - 2; ++x) {
                const std::uint8_t center = image[static_cast<std::size_t>(y) * width + x];
                std::uint32_t descriptor = 0;
                for (int dy = -2; dy <= 2; ++dy)
                    for (int dx = -2; dx <= 2; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        descriptor = (descriptor << 1) |
                            (image[static_cast<std::size_t>(y + dy) * width + x + dx] < center);
                    }
                out[static_cast<std::size_t>(y) * width + x] = descriptor;
            }
        }
        return out;
    }

    static Vec3d undistort(double u, double v, const std::array<double, 9>& k,
                           const std::array<double, 5>& d)
    {
        const double xd = (u - k[2]) / k[0];
        const double yd = (v - k[5]) / k[4];
        double x = xd, y = yd;
        for (int i = 0; i < 8; ++i) {
            const double r2 = x*x + y*y, r4 = r2*r2, r6 = r4*r2;
            const double radial = 1.0 + d[0]*r2 + d[1]*r4 + d[4]*r6;
            const double dx = 2.0*d[2]*x*y + d[3]*(r2 + 2.0*x*x);
            const double dy = d[2]*(r2 + 2.0*y*y) + 2.0*d[3]*x*y;
            if (std::abs(radial) < 1e-8) break;
            x = (xd - dx) / radial;
            y = (yd - dy) / radial;
        }
        return {x, y, 1.0};
    }

    static bool project(Vec3d p, const std::array<double, 9>& k,
                        const std::array<double, 5>& d, int& u, int& v,
                        int width, int height)
    {
        const double x = p.x / p.z, y = p.y / p.z;
        const double r2 = x*x + y*y, r4 = r2*r2, r6 = r4*r2;
        const double radial = 1.0 + d[0]*r2 + d[1]*r4 + d[4]*r6;
        const double xd = x*radial + 2.0*d[2]*x*y + d[3]*(r2 + 2.0*x*x);
        const double yd = y*radial + d[2]*(r2 + 2.0*y*y) + 2.0*d[3]*x*y;
        const double px = k[0]*xd + k[2], py = k[4]*yd + k[5];
        if (!std::isfinite(px) || !std::isfinite(py) || px < 3 || py < 3 ||
            px >= width - 3 || py >= height - 3) return false;
        u = static_cast<int>(std::lround(px));
        v = static_cast<int>(std::lround(py));
        return true;
    }
};

}  // namespace anda_viture
