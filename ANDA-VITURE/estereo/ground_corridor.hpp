// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "stereo_perception.hpp"

namespace anda_viture {

struct GroundPlane {
    // World convention is OpenGL: Y points up. y = a*x + b*z + c.
    double a = 0.0, b = 0.0, c = 0.0;
    double height(double x, double z) const { return a*x + b*z + c; }
};

struct GroundSegment { Vec3d a, b; };
struct CorridorStats {
    std::size_t floor_points = 0;
    std::size_t obstacle_points = 0;
    double observed_depth = 0.0;
};

inline bool solve_ground_plane(const std::vector<Vec3d>& points, const std::vector<std::size_t>& inliers,
                              GroundPlane& plane)
{
    double matrix[3][4]{};
    for (const std::size_t i : inliers) {
        const Vec3d& p = points[i];
        const double row[3] = {p.x, p.z, 1.0};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) matrix[r][c] += row[r] * row[c];
            matrix[r][3] += row[r] * p.y;
        }
    }
    for (int col = 0; col < 3; ++col) {
        int pivot = col;
        for (int row = col + 1; row < 3; ++row)
            if (std::abs(matrix[row][col]) > std::abs(matrix[pivot][col])) pivot = row;
        if (std::abs(matrix[pivot][col]) < 1e-10) return false;
        for (int j = col; j < 4; ++j) std::swap(matrix[col][j], matrix[pivot][j]);
        const double divisor = matrix[col][col];
        for (int j = col; j < 4; ++j) matrix[col][j] /= divisor;
        for (int row = 0; row < 3; ++row) {
            if (row == col) continue;
            const double factor = matrix[row][col];
            for (int j = col; j < 4; ++j) matrix[row][j] -= factor * matrix[col][j];
        }
    }
    plane = {matrix[0][3], matrix[1][3], matrix[2][3]};
    return std::abs(plane.a) <= 0.35 && std::abs(plane.b) <= 0.35;
}

// Find a gravity-aligned plane in stereo points. The nominal eye-height plane
// limits the search; RANSAC rejects walls and isolated disparity errors.
inline bool estimate_ground_plane(const std::vector<Vec3d>& points, Vec3d head_position,
                                  Vec3d forward, double eye_height,
                                  GroundPlane& result, std::size_t& inlier_count)
{
    constexpr double kNominalBand = 0.42;
    constexpr double kInlierDistance = 0.055;
    const double horizontal_norm = std::hypot(forward.x, forward.z);
    inlier_count = 0;
    if (horizontal_norm < 1e-6 || points.size() < 12) return false;
    forward.x /= horizontal_norm;
    forward.z /= horizontal_norm;
    const Vec3d lateral{-forward.z, 0.0, forward.x};
    const double nominal_y = head_position.y - eye_height;

    std::vector<std::size_t> candidates;
    candidates.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& p = points[i];
        const double dx = p.x - head_position.x, dz = p.z - head_position.z;
        const double ahead = dx*forward.x + dz*forward.z;
        const double side = dx*lateral.x + dz*lateral.z;
        if (ahead >= 0.30 && ahead <= 5.0 && std::abs(side) <= 3.0 &&
            p.y >= nominal_y - kNominalBand && p.y <= nominal_y + 0.30)
            candidates.push_back(i);
    }
    if (candidates.size() < 12) return false;

    GroundPlane best{};
    std::vector<std::size_t> best_inliers;
    double best_error = 0.0;
    std::uint32_t random = static_cast<std::uint32_t>(points.size() * 2654435761u + candidates.size());
    auto next_random = [&random]() {
        random ^= random << 13; random ^= random >> 17; random ^= random << 5;
        return random;
    };
    for (int iteration = 0; iteration < 96; ++iteration) {
        const std::size_t i0 = candidates[next_random() % candidates.size()];
        const std::size_t i1 = candidates[next_random() % candidates.size()];
        const std::size_t i2 = candidates[next_random() % candidates.size()];
        if (i0 == i1 || i0 == i2 || i1 == i2) continue;
        const auto& p0 = points[i0]; const auto& p1 = points[i1]; const auto& p2 = points[i2];
        const double determinant = (p0.x-p2.x)*(p1.z-p2.z) - (p1.x-p2.x)*(p0.z-p2.z);
        if (std::abs(determinant) < 1e-4) continue;
        GroundPlane plane;
        plane.a = ((p0.y-p2.y)*(p1.z-p2.z) - (p1.y-p2.y)*(p0.z-p2.z)) / determinant;
        plane.b = ((p0.x-p2.x)*(p1.y-p2.y) - (p1.x-p2.x)*(p0.y-p2.y)) / determinant;
        plane.c = p0.y - plane.a*p0.x - plane.b*p0.z;
        if (std::abs(plane.a) > 0.35 || std::abs(plane.b) > 0.35 ||
            std::abs(plane.height(head_position.x, head_position.z) - nominal_y) > 0.30)
            continue;
        std::vector<std::size_t> inliers;
        inliers.reserve(candidates.size());
        double error = 0.0;
        for (const std::size_t index : candidates) {
            const auto& p = points[index];
            const double residual = std::abs(p.y - plane.height(p.x, p.z));
            if (residual <= kInlierDistance) {
                inliers.push_back(index);
                error += residual;
            }
        }
        if (inliers.size() > best_inliers.size() ||
            (inliers.size() == best_inliers.size() && error < best_error)) {
            best = plane;
            best_inliers = std::move(inliers);
            best_error = error;
        }
    }
    if (best_inliers.size() < 12) return false;
    GroundPlane refined = best;
    if (solve_ground_plane(points, best_inliers, refined) &&
        std::abs(refined.height(head_position.x, head_position.z) - nominal_y) <= 0.30)
        best = refined;
    result = best;
    inlier_count = best_inliers.size();
    return true;
}

inline std::vector<GroundSegment> trace_ground_corridor(
    const std::vector<Vec3d>& world_points, Vec3d head_position, Vec3d forward,
    const GroundPlane& ground, CorridorStats& stats)
{
    constexpr double kCell = 0.16;
    constexpr double kGroundTolerance = 0.06;
    constexpr double kObstacleClearance = 0.10;
    constexpr int kRows = 32;
    constexpr int kColumns = 40;
    constexpr int kAxis = kColumns / 2;
    constexpr int kMinimumFloorSamples = 3;
    constexpr int kStrideRows = 4;
    constexpr double kMinimumDepth = 1.28;
    constexpr double kMarkMargin = 0.034;

    stats = {};
    const double norm = std::hypot(forward.x, forward.z);
    if (norm < 1e-6 || world_points.size() < 12) return {};
    forward.x /= norm;
    forward.z /= norm;
    const Vec3d lateral{-forward.z, 0.0, forward.x};

    std::array<unsigned, kRows*kColumns> floor_samples{};
    std::array<unsigned, kRows*kColumns> elevated_samples{};
    for (const auto& p : world_points) {
        const double dx = p.x - head_position.x;
        const double dz = p.z - head_position.z;
        const double ahead = dx*forward.x + dz*forward.z;
        const double side = dx*lateral.x + dz*lateral.z;
        const int row = static_cast<int>(std::floor(ahead / kCell));
        const int col = static_cast<int>(std::floor(side / kCell)) + kAxis;
        if (row < 0 || row >= kRows || col < 0 || col >= kColumns) continue;
        const std::size_t i = static_cast<std::size_t>(row*kColumns + col);
        const double height = p.y - ground.height(p.x, p.z);
        if (std::abs(height) <= kGroundTolerance) {
            ++floor_samples[i];
            ++stats.floor_points;
            stats.observed_depth = std::max(stats.observed_depth, ahead);
        } else if (height >= kObstacleClearance && height <= 2.3) {
            ++elevated_samples[i];
            ++stats.obstacle_points;
        }
    }
    if (stats.floor_points < 12) return {};

    std::array<bool, kRows*kColumns> free{};
    for (std::size_t i = 0; i < free.size(); ++i)
        free[i] = floor_samples[i] >= kMinimumFloorSamples && !elevated_samples[i];

    const auto is_free = [&](int row, int col) {
        return row >= 0 && row < kRows && col >= 0 && col < kColumns &&
               free[static_cast<std::size_t>(row*kColumns + col)];
    };
    const auto is_blocked = [&](int row, int col) {
        return row >= 0 && row < kRows && col >= 0 && col < kColumns &&
               elevated_samples[static_cast<std::size_t>(row*kColumns + col)] > 0;
    };
    const auto span_distance = [](int start, int end, double center) {
        return std::max({static_cast<double>(start) - center,
                         center - static_cast<double>(end), 0.0});
    };

    std::vector<GroundSegment> segments;
    bool have_previous = false;
    int previous_start = 0, previous_end = 0;
    double center = kAxis;
    double furthest = 0.0;
    for (int row = 0; row < kRows; ++row) {
        std::vector<std::pair<int, int>> spans;
        for (int col = 0; col < kColumns;) {
            while (col < kColumns && !is_free(row, col)) ++col;
            const int start = col;
            while (col < kColumns && is_free(row, col)) ++col;
            if (col - start >= 3) spans.emplace_back(start, col);
        }
        if (!have_previous)
            spans.erase(std::remove_if(spans.begin(), spans.end(), [&](const auto& span) {
                return span_distance(span.first, span.second, center) >= 1.0;
            }), spans.end());
        else
            spans.erase(std::remove_if(spans.begin(), spans.end(), [&](const auto& span) {
                return span.first >= previous_end || span.second <= previous_start;
            }), spans.end());

        if (spans.empty()) {
            if (have_previous || is_blocked(row, kAxis - 1) || is_blocked(row, kAxis)) break;
            continue;
        }
        const auto chosen = *std::min_element(spans.begin(), spans.end(), [&](const auto& a, const auto& b) {
            return span_distance(a.first, a.second, center) < span_distance(b.first, b.second, center);
        });
        const int start = chosen.first, end = chosen.second;
        center = std::clamp(center, static_cast<double>(start) + 0.5,
                            static_cast<double>(end) - 0.5);
        previous_start = start;
        previous_end = end;
        have_previous = true;
        furthest = (row + 1) * kCell;
        if ((row + 1) % kStrideRows != 0) continue;

        int safe_start = -1, safe_end = -1;
        int run_start = start;
        for (int col = start; col < end; ++col) {
            bool neighborhood_clear = true;
            for (int dr = -1; dr <= 1 && neighborhood_clear; ++dr)
                for (int dc = -1; dc <= 1; ++dc)
                    if (!is_free(row + dr, col + dc)) { neighborhood_clear = false; break; }
            if (!neighborhood_clear) {
                run_start = col + 1;
            } else if (col + 1 - run_start > safe_end - safe_start) {
                safe_start = run_start;
                safe_end = col + 1;
            }
        }
        if (safe_start < 0 || safe_end - safe_start < 2) continue;

        const double distance = (row + 0.5) * kCell;
        const double half_width = std::min(1.60, 0.74 + 0.40 * distance);
        const double center_side = (center - kAxis) * kCell;
        const double low = std::max((safe_start - kAxis) * kCell + kMarkMargin,
                                    center_side - half_width);
        const double high = std::min((safe_end - kAxis) * kCell - kMarkMargin,
                                     center_side + half_width);
        if (high <= low) continue;
        const double middle_x = head_position.x + distance*forward.x;
        const double middle_z = head_position.z + distance*forward.z;
        const Vec3d a{middle_x + low*lateral.x, ground.height(middle_x + low*lateral.x,
                           middle_z + low*lateral.z) + 0.02, middle_z + low*lateral.z};
        const Vec3d b{middle_x + high*lateral.x, ground.height(middle_x + high*lateral.x,
                           middle_z + high*lateral.z) + 0.02, middle_z + high*lateral.z};
        segments.push_back({a, b});
    }
    if (furthest >= kMinimumDepth && !segments.empty()) return segments;

    // Sparse frames can confirm a local patch without confirming a corridor.
    // Offer one short reference on that patch, with support across its width.
    int best_row = -1, best_start = 0, best_width = 0;
    for (int row = 5; row <= 19; ++row) {
        int start = kAxis - 5;
        for (int col = start; col < kAxis + 5; ++col) {
            unsigned support = 0;
            bool clear = true;
            for (int dr = -1; dr <= 1; ++dr) {
                support += floor_samples[(row + dr)*kColumns + col];
                for (int dc = -1; dc <= 1; ++dc)
                    clear = clear && !is_blocked(row + dr, col + dc);
            }
            if (!clear || support < 2) {
                start = col + 1;
            } else if (start <= kAxis && col >= kAxis - 1 && col + 1 - start > best_width) {
                best_row = row;
                best_start = start;
                best_width = col + 1 - start;
            }
        }
    }
    if (best_width < 2) {
        // For diagnosis, a small patch can support a short line even when
        // its samples do not occupy two fully supported cells.
        int row_found = -1;
        double low_found = 0.0, high_found = 0.0;
        for (int row = 5; row <= 19; ++row) {
            std::vector<double> sides;
            for (const auto& p : world_points) {
                const auto dx = p.x - head_position.x, dz = p.z - head_position.z;
                const double ahead = dx*forward.x + dz*forward.z;
                const double side = dx*lateral.x + dz*lateral.z;
                if (std::abs(ahead - (row + 0.5)*kCell) <= kCell && std::abs(side) <= 0.75 &&
                    std::abs(p.y - ground.height(p.x, p.z)) <= kGroundTolerance)
                    sides.push_back(side);
            }
            std::sort(sides.begin(), sides.end());
            std::size_t first = 0;
            for (std::size_t i = 1; i < sides.size(); ++i) {
                if (sides[i] - sides[i-1] > 0.15) first = i;
                const double low = sides[first], high = sides[i];
                if (i - first < 2 || high - low < 0.075 ||
                    high - low <= high_found - low_found) continue;
                bool blocked_here = false;
                for (int col = static_cast<int>(std::floor(low / kCell)) + kAxis;
                     col <= static_cast<int>(std::floor(high / kCell)) + kAxis; ++col)
                    blocked_here = blocked_here || elevated_samples[row*kColumns + col] >= 2;
                if (!blocked_here) {
                    row_found = row;
                    low_found = low;
                    high_found = high;
                }
            }
        }
        if (row_found < 0) return {};
        const double distance = (row_found + 0.5) * kCell;
        const auto point = [&](double side) {
            const double x = head_position.x + distance*forward.x + side*lateral.x;
            const double z = head_position.z + distance*forward.z + side*lateral.z;
            return Vec3d{x, ground.height(x, z) + 0.02, z};
        };
        return {{point(low_found), point(high_found)}};
    }
    const double distance = (best_row + 0.5) * kCell;
    const auto endpoint = [&](double side) {
        const double x = head_position.x + distance*forward.x + side*lateral.x;
        const double z = head_position.z + distance*forward.z + side*lateral.z;
        return Vec3d{x, ground.height(x, z) + 0.02, z};
    };
    return {{endpoint((best_start - kAxis)*kCell + kMarkMargin),
             endpoint((best_start + best_width - kAxis)*kCell - kMarkMargin)}};
}

}  // namespace anda_viture
