// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <arpa/inet.h>
#include <atomic>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <glob.h>
#include <iterator>
#include <limits>
#include <mutex>
#include <poll.h>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>
#include <sys/socket.h>
#include <unistd.h>

#include "device_enum.h"
#include "raylib.h"
#include "viture_device_carina.h"
#include "viture_glasses_provider.h"
#include "viture_protocol_public.h"
#include "viture_result.h"
#include "ground_corridor.hpp"
#include "stereo_perception.hpp"

namespace {

constexpr std::uint8_t kProtocolVersion = 1;
constexpr std::size_t kHeaderSize = 42;
constexpr std::size_t kRecordSize = 51;
constexpr std::uint8_t kAnchorValid = 1;
constexpr std::uint8_t kAdd = 0;
constexpr std::uint8_t kDelete = 2;
constexpr std::uint8_t kDeleteAll = 3;

struct Vec3 { float x = 0.0f, y = 0.0f, z = 0.0f; };
struct QuatF { float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f; };
struct Anchor { Vec3 position; QuatF rotation; std::uint16_t revision = 0; };
struct Mark {
    Vec3 a, b;
    float width = 0.067f;
    Color color = {234, 40, 49, 255};
    std::chrono::steady_clock::time_point expires;
};
struct Pose {
    Vec3 position;
    float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // SDK order: w, x, y, z
    bool stable = false;
};
struct Alignment { bool ready = false; float yaw = 0.0f; Vec3 offset; };
struct WirePacket {
    std::uint32_t sequence = 0;
    Anchor anchor;
    std::vector<std::pair<std::int32_t, Mark>> adds;
    std::vector<std::int32_t> deletes;
    bool delete_all = false;
};
struct PerceptionSnapshot {
    std::vector<Mark> marks;
    anda_viture::StereoStats stereo;
    anda_viture::CorridorStats corridor;
    std::size_t ground_plane_points = 0;
    std::chrono::steady_clock::time_point updated;
    std::string message = "Esperando el primer par estéreo de Carina...";
    bool has_frame = false;
    Pose capture_pose;
};

constexpr auto kStereoFreshness = std::chrono::milliseconds(450);

struct TimedPose { Pose pose; double timestamp = 0.0; };
struct PolledPose { Pose pose; std::chrono::steady_clock::time_point received; };
std::mutex g_stereo_mutex;
std::condition_variable g_stereo_cv;
anda_viture::StereoFrame g_latest_stereo_frame;
std::uint64_t g_stereo_sequence = 0;
std::mutex g_pose_history_mutex;
std::condition_variable g_pose_cv;
std::deque<TimedPose> g_pose_history;
std::deque<PolledPose> g_polled_poses;
std::mutex g_perception_mutex;
PerceptionSnapshot g_perception_snapshot;
std::atomic<bool> g_perception_running{false};
std::atomic<bool> g_reset_ground_plane{false};
std::atomic<double> g_eye_height{1.65};
volatile std::sig_atomic_t g_running = 1;
bool g_preview = false;
std::string g_debug_frame;

bool normalize_pose(Pose& pose)
{
    if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
        !std::isfinite(pose.position.z)) return false;
    const float norm = std::hypot(std::hypot(pose.q[0], pose.q[1]),
                                  std::hypot(pose.q[2], pose.q[3]));
    if (!std::isfinite(norm) || norm < 0.5f || norm > 1.5f) return false;
    for (float& value : pose.q) value /= norm;
    pose.stable = true;
    return true;
}

void export_debug_frame(const anda_viture::StereoFrame& frame, const std::string& detail,
                        const std::vector<anda_viture::DepthPoint>* depth = nullptr,
                        const std::vector<anda_viture::Vec3d>* world = nullptr,
                        const anda_viture::GroundPlane* ground = nullptr,
                        float pitch = 0.0f)
{
    if (g_debug_frame.empty()) return;
    static auto next = std::chrono::steady_clock::time_point{};
    const auto now = std::chrono::steady_clock::now();
    if (now < next) return;
    next = now + std::chrono::milliseconds(125);

    const int width = frame.width;
    const int height = frame.height;
    const int stride = width * 2;
    std::vector<std::uint8_t> image(static_cast<std::size_t>(stride) * height * 3);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < stride; ++x) {
            const auto intensity = x < width ? frame.left[y*width + x]
                                              : frame.right[y*width + x - width];
            const auto dst = (y*stride + x)*3;
            image[dst] = image[dst+1] = image[dst+2] = intensity;
        }
    }
    const auto paint = [&](int x, int y, int origin, const std::array<std::uint8_t, 3>& color) {
        for (int yy = std::max(0, y-1); yy <= std::min(height-1, y+1); ++yy) {
            for (int xx = std::max(0, x-1); xx <= std::min(width-1, x+1); ++xx) {
                const auto dst = (yy*stride + xx + origin)*3;
                std::copy(color.begin(), color.end(), image.begin() + dst);
            }
        }
    };
    std::size_t floor_count = 0, raised_count = 0;
    if (depth && world) {
        for (std::size_t i = 0; i < depth->size(); ++i) {
            std::array<std::uint8_t, 3> color{76, 178, 255};
            if (ground) {
                const auto& p = (*world)[i];
                const auto elevation = p.y - ground->height(p.x, p.z);
                if (std::abs(elevation) <= 0.06) {
                    color = {60, 255, 115};
                    ++floor_count;
                } else if (elevation >= 0.10 && elevation <= 2.3) {
                    color = {255, 80, 85};
                    ++raised_count;
                }
            }
            const auto& point = (*depth)[i];
            paint(point.left_x, point.left_y, 0, color);
            paint(point.right_x, point.right_y, width, color);
        }
    }
    const auto temp = g_debug_frame + ".tmp";
    std::ofstream output(temp, std::ios::binary);
    output << "P6\n# " << detail << '\n';
    if (depth) {
        output << "# Inclinación en la captura: " << pitch << "° | "
               << depth->size() << " puntos estéreo | "
               << floor_count << " suelo | " << raised_count << " elevados\n";
    }
    output << stride << ' ' << height << "\n255\n";
    output.write(reinterpret_cast<const char*>(image.data()), image.size());
    output.close();
    if (output) std::rename(temp.c_str(), g_debug_frame.c_str());
}

void carina_pose_callback(float* data, double timestamp)
{
    if (!data || !std::isfinite(timestamp)) return;
    TimedPose sample;
    sample.timestamp = timestamp;
    sample.pose.position = {data[0], data[1], data[2]};
    for (int i = 0; i < 4; ++i) sample.pose.q[i] = data[i + 3];
    if (!normalize_pose(sample.pose)) return;
    std::lock_guard<std::mutex> lock(g_pose_history_mutex);
    g_pose_history.push_back(sample);
    while (g_pose_history.size() > 32) g_pose_history.pop_front();
    g_pose_cv.notify_one();
}

void carina_stereo_callback(char* left0, char* right0, char*, char*,
                            double timestamp, int width, int height)
{
    if (!left0 || !right0 || width <= 0 || height <= 0 || !std::isfinite(timestamp)) return;
    const std::size_t count = static_cast<std::size_t>(width) * height;
    if (count > 8u * 1024u * 1024u) return;
    anda_viture::StereoFrame frame;
    frame.width = width;
    frame.height = height;
    frame.timestamp = timestamp;
    frame.received = std::chrono::steady_clock::now();
    frame.left.assign(reinterpret_cast<std::uint8_t*>(left0),
                      reinterpret_cast<std::uint8_t*>(left0) + count);
    frame.right.assign(reinterpret_cast<std::uint8_t*>(right0),
                       reinterpret_cast<std::uint8_t*>(right0) + count);
    std::lock_guard<std::mutex> lock(g_stereo_mutex);
    frame.sequence = ++g_stereo_sequence;
    g_latest_stereo_frame = std::move(frame);
    g_stereo_cv.notify_one();
}

bool take_new_stereo_frame(std::uint64_t& previous_sequence, anda_viture::StereoFrame& frame)
{
    std::lock_guard<std::mutex> lock(g_stereo_mutex);
    if (g_latest_stereo_frame.sequence <= previous_sequence) return false;
    frame = g_latest_stereo_frame;
    previous_sequence = frame.sequence;
    return true;
}

bool pose_at_camera_time(const anda_viture::StereoFrame& frame, Pose& pose)
{
    std::unique_lock<std::mutex> lock(g_pose_history_mutex);
    const auto find_capture_pose = [&] {
        const TimedPose* nearest = nullptr;
        double difference = 0.045;
        for (const auto& sample : g_pose_history) {
            const double delta = std::abs(sample.timestamp - frame.timestamp);
            if (delta < difference) { difference = delta; nearest = &sample; }
        }
        if (nearest) pose = nearest->pose;
        return nearest != nullptr;
    };
    if (g_pose_cv.wait_until(lock, frame.received + std::chrono::milliseconds(65),
                             find_capture_pose)) return true;

    // The camera callback and the SDK poll can also be paired by host arrival
    // time when a capture-time callback is missing. Limit the skew tightly.
    auto skew = std::chrono::steady_clock::duration(std::chrono::milliseconds(40));
    bool found = false;
    for (const auto& sample : g_polled_poses) {
        const auto delta = sample.received > frame.received ? sample.received - frame.received
                                                           : frame.received - sample.received;
        if (delta < skew) {
            skew = delta;
            pose = sample.pose;
            found = true;
        }
    }
    return found;
}

void report_skipped_frame(const anda_viture::StereoFrame& frame, const std::string& detail)
{
    export_debug_frame(frame, detail);
    std::lock_guard<std::mutex> lock(g_perception_mutex);
    const auto now = std::chrono::steady_clock::now();
    if (now - g_perception_snapshot.updated <= kStereoFreshness &&
        g_perception_snapshot.ground_plane_points > 0) return;
    g_perception_snapshot = {};
    g_perception_snapshot.message = detail;
    g_perception_snapshot.updated = now;
    g_perception_snapshot.has_frame = true;
}

void set_perception_message(const std::string& message)
{
    std::lock_guard<std::mutex> lock(g_perception_mutex);
    g_perception_snapshot.marks.clear();
    g_perception_snapshot.ground_plane_points = 0;
    g_perception_snapshot.stereo = {};
    g_perception_snapshot.capture_pose = {};
    g_perception_snapshot.message = message;
    g_perception_snapshot.updated = std::chrono::steady_clock::now();
    g_perception_snapshot.has_frame = true;
}

void handle_terminal_command(std::string command)
{
    while (!command.empty() && std::isspace(static_cast<unsigned char>(command.back())))
        command.pop_back();
    const auto first = std::find_if_not(command.begin(), command.end(), [](unsigned char c) {
        return std::isspace(c);
    });
    command.erase(command.begin(), first);
    std::transform(command.begin(), command.end(), command.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (command == "r" || command == "calibrar") {
        g_reset_ground_plane = true;
        set_perception_message("Reestimando el plano del suelo con la siguiente captura...");
        std::fprintf(stdout, "ANDA: recalibraré el suelo con el siguiente par estéreo.\n");
    } else if (command.rfind("altura ", 0) == 0) {
        const std::string value = command.substr(7);
        char* end = nullptr;
        const double height = std::strtod(value.c_str(), &end);
        if (end == value.c_str() || *end != '\0' || !std::isfinite(height) ||
            height < 1.0 || height > 2.4) {
            std::fprintf(stdout, "Uso: altura 1.70  (rango: 1.00 a 2.40 m)\n");
        } else {
            g_eye_height = height;
            g_reset_ground_plane = true;
            set_perception_message("Altura ocular " + std::to_string(height) +
                                   " m; reestimando el suelo...");
            std::fprintf(stdout, "ANDA: altura ocular %.2f m; recalibrando suelo.\n", height);
        }
    } else if (command == "camaras on" || command == "camaras off") {
        g_preview = command == "camaras on";
        std::printf("ANDA: vista estéreo %s.\n", g_preview ? "activa" : "oculta");
    } else if (command == "salir") {
        g_running = 0;
    } else if (command == "ayuda" || command == "help") {
        std::fprintf(stdout, "Comandos: calibrar, altura 1.70, camaras on/off, salir.\n");
    } else if (!command.empty()) {
        std::fprintf(stdout, "Comando no reconocido: %s. Escribe ayuda.\n", command.c_str());
    }
    std::fflush(stdout);
}

void poll_terminal_commands(int command_fd, std::string& pending)
{
    pollfd input{};
    input.fd = command_fd;
    input.events = POLLIN;
    if (::poll(&input, 1, 0) <= 0 || (input.revents & POLLIN) == 0) return;
    char bytes[256];
    const ssize_t count = ::read(command_fd, bytes, sizeof(bytes));
    if (count <= 0) return;
    for (ssize_t i = 0; i < count; ++i) {
        if (bytes[i] == '\n' || bytes[i] == '\r') {
            if (!pending.empty()) handle_terminal_command(std::move(pending));
            pending.clear();
        } else if (pending.size() < 256) {
            pending.push_back(bytes[i]);
        } else {
            pending.clear();
        }
    }
}

void perception_worker(const anda_viture::StereoMatcher& matcher)
{
    std::uint64_t previous_sequence = 0;
    anda_viture::GroundPlane tracked_ground;
    bool have_tracked_ground = false;
    while (g_perception_running.load()) {
        {
            std::unique_lock<std::mutex> lock(g_stereo_mutex);
            g_stereo_cv.wait_for(lock, std::chrono::milliseconds(100), [&previous_sequence] {
                return !g_perception_running.load() ||
                       g_latest_stereo_frame.sequence > previous_sequence;
            });
            if (!g_perception_running.load()) break;
            if (g_latest_stereo_frame.sequence <= previous_sequence) continue;
        }
        anda_viture::StereoFrame frame;
        if (!take_new_stereo_frame(previous_sequence, frame)) continue;
        if (g_reset_ground_plane.exchange(false)) have_tracked_ground = false;
        if (std::chrono::steady_clock::now() - frame.received > std::chrono::milliseconds(250)) {
            const std::string detail = "Se descartó un fotograma estéreo demasiado antiguo.";
            set_perception_message(detail);
            export_debug_frame(frame, detail);
            continue;
        }

        Pose capture_pose;
        if (!pose_at_camera_time(frame, capture_pose)) {
            const std::string detail = "Cámaras activas; esperando una pose 6DoF sincronizada.";
            report_skipped_frame(frame, detail);
            continue;
        }

        std::vector<anda_viture::DepthPoint> depth_points;
        anda_viture::StereoStats stereo_stats;
        std::string error;
        if (!matcher.process(frame, depth_points, stereo_stats, error)) {
            set_perception_message(error);
            export_debug_frame(frame, error);
            continue;
        }
        const anda_viture::Quatd head_rotation{
            capture_pose.q[1], capture_pose.q[2], capture_pose.q[3], capture_pose.q[0]};
        std::vector<anda_viture::Vec3d> world_points;
        world_points.reserve(depth_points.size());
        for (const auto& depth : depth_points) {
            const auto in_head = matcher.camera_to_head(depth.left_camera);
            const auto world = anda_viture::rotate(head_rotation, in_head);
            world_points.push_back({capture_pose.position.x + world.x,
                                    capture_pose.position.y + world.y,
                                    capture_pose.position.z + world.z});
        }

        const auto forward = anda_viture::rotate(head_rotation, {0.0, 0.0, -1.0});
        const anda_viture::Vec3d head_position{capture_pose.position.x, capture_pose.position.y,
                                                capture_pose.position.z};
        anda_viture::GroundPlane measured_ground;
        std::size_t plane_points = 0;
        const bool ground_found = anda_viture::estimate_ground_plane(
            world_points, head_position, forward, g_eye_height.load(), measured_ground, plane_points);
        anda_viture::CorridorStats corridor_stats;
        std::vector<anda_viture::GroundSegment> segments;
        if (ground_found) {
            if (!have_tracked_ground) {
                tracked_ground = measured_ground;
                have_tracked_ground = true;
            } else {
                constexpr double kGroundSmoothing = 0.18;
                tracked_ground.a += kGroundSmoothing * (measured_ground.a - tracked_ground.a);
                tracked_ground.b += kGroundSmoothing * (measured_ground.b - tracked_ground.b);
                tracked_ground.c += kGroundSmoothing * (measured_ground.c - tracked_ground.c);
            }
            segments = anda_viture::trace_ground_corridor(
                world_points, head_position, forward, tracked_ground, corridor_stats);
        }

        PerceptionSnapshot snapshot;
        snapshot.stereo = stereo_stats;
        snapshot.corridor = corridor_stats;
        snapshot.ground_plane_points = plane_points;
        snapshot.updated = frame.received;
        snapshot.has_frame = true;
        snapshot.capture_pose = capture_pose;
        if (!ground_found) {
            snapshot.message = "No se pudo confirmar el suelo; revisa calibración y altura ocular.";
        } else if (segments.empty()) {
            snapshot.message = "Suelo detectado; faltan puntos para dibujar marcas.";
        } else {
            snapshot.message = "Estéreo " + std::to_string(frame.width) + "x" +
                std::to_string(frame.height) + " | suelo " +
                std::to_string(corridor_stats.floor_points) + " | obstáculos " +
                std::to_string(corridor_stats.obstacle_points) + " | marcas " +
                std::to_string(segments.size());
        }
        const float capture_pitch = std::asin(std::clamp(forward.y, -1.0, 1.0)) * RAD2DEG;
        export_debug_frame(frame, snapshot.message, &depth_points, &world_points,
                           ground_found ? &tracked_ground : nullptr, capture_pitch);
        const auto expires = snapshot.updated + kStereoFreshness;
        snapshot.marks.reserve(segments.size());
        for (const auto& segment : segments) {
            Mark mark;
            mark.a = {static_cast<float>(segment.a.x), static_cast<float>(segment.a.y),
                      static_cast<float>(segment.a.z)};
            mark.b = {static_cast<float>(segment.b.x), static_cast<float>(segment.b.y),
                      static_cast<float>(segment.b.z)};
            mark.width = 0.067f;
            mark.color = {234, 40, 49, 255};
            mark.expires = expires;
            snapshot.marks.push_back(mark);
        }
        std::lock_guard<std::mutex> lock(g_perception_mutex);
        g_perception_snapshot = std::move(snapshot);
    }
}

void stop_signal(int) { g_running = 0; }

std::uint32_t read_u32(const std::uint8_t* bytes)
{
    std::uint32_t network = 0;
    std::memcpy(&network, bytes, sizeof(network));
    return ntohl(network);
}

std::uint16_t read_u16(const std::uint8_t* bytes)
{
    std::uint16_t network = 0;
    std::memcpy(&network, bytes, sizeof(network));
    return ntohs(network);
}

float read_f32(const std::uint8_t* bytes)
{
    const std::uint32_t bits = read_u32(bytes);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

Vec3 rotate(const QuatF& q, Vec3 v)
{
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 uv{u.y * v.z - u.z * v.y,
                  u.z * v.x - u.x * v.z,
                  u.x * v.y - u.y * v.x};
    const Vec3 uuv{u.y * uv.z - u.z * uv.y,
                   u.z * uv.x - u.x * uv.z,
                   u.x * uv.y - u.y * uv.x};
    return {v.x + 2.0f * (q.w * uv.x + uuv.x),
            v.y + 2.0f * (q.w * uv.y + uuv.y),
            v.z + 2.0f * (q.w * uv.z + uuv.z)};
}

QuatF pose_quaternion(const Pose& pose)
{
    return {pose.q[1], pose.q[2], pose.q[3], pose.q[0]};
}

Vec3 rotate_y(Vec3 v, float angle)
{
    const float c = std::cos(angle), s = std::sin(angle);
    return {c * v.x + s * v.z, v.y, -s * v.x + c * v.z};
}

Vec3 ros_to_gl(Vec3 v)
{
    // ROS (x forward, y left, z up) to OpenGL (x right, y up, z backward).
    return {-v.y, v.z, -v.x};
}

float heading_angle(Vec3 forward)
{
    if (std::hypot(forward.x, forward.z) < 1e-5f) return 0.0f;
    return std::atan2(-forward.x, -forward.z);
}

Alignment align_world(const Anchor& sim, const Pose& real)
{
    const Vec3 sim_forward_gl = ros_to_gl(rotate(sim.rotation, {1.0f, 0.0f, 0.0f}));
    const Vec3 real_forward = rotate(pose_quaternion(real), {0.0f, 0.0f, -1.0f});
    Alignment result;
    result.yaw = heading_angle(real_forward) - heading_angle(sim_forward_gl);
    const Vec3 sim_eye = rotate_y(ros_to_gl(sim.position), result.yaw);
    result.offset = {real.position.x - sim_eye.x,
                     real.position.y - sim_eye.y,
                     real.position.z - sim_eye.z};
    result.ready = true;
    return result;
}

Vec3 transform_point(const Alignment& alignment, Vec3 point)
{
    const Vec3 rotated = rotate_y(ros_to_gl(point), alignment.yaw);
    return {rotated.x + alignment.offset.x,
            rotated.y + alignment.offset.y,
            rotated.z + alignment.offset.z};
}

bool finite(Vec3 v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool parse_packet(const std::uint8_t* bytes, std::size_t size, WirePacket& packet)
{
    if (size < kHeaderSize || std::memcmp(bytes, "ANDA", 4) != 0 ||
        bytes[4] != kProtocolVersion || (bytes[5] & kAnchorValid) == 0)
        return false;

    packet.sequence = read_u32(bytes + 6);
    const std::uint16_t count = read_u16(bytes + 10);
    packet.anchor.revision = read_u16(bytes + 12);
    if (size != kHeaderSize + static_cast<std::size_t>(count) * kRecordSize)
        return false;

    packet.anchor.position = {read_f32(bytes + 14), read_f32(bytes + 18), read_f32(bytes + 22)};
    packet.anchor.rotation = {read_f32(bytes + 26), read_f32(bytes + 30),
                              read_f32(bytes + 34), read_f32(bytes + 38)};
    if (!finite(packet.anchor.position) || !std::isfinite(packet.anchor.rotation.x) ||
        !std::isfinite(packet.anchor.rotation.y) || !std::isfinite(packet.anchor.rotation.z) ||
        !std::isfinite(packet.anchor.rotation.w))
        return false;

    const auto now = std::chrono::steady_clock::now();
    packet.adds.clear();
    packet.deletes.clear();
    packet.delete_all = false;
    std::size_t offset = kHeaderSize;
    for (std::uint16_t i = 0; i < count; ++i, offset += kRecordSize) {
        const std::int32_t id = static_cast<std::int32_t>(read_u32(bytes + offset));
        const std::uint8_t action = bytes[offset + 4];
        if (action == kDeleteAll) {
            packet.delete_all = true;
            continue;
        }
        if (action == kDelete) {
            packet.deletes.push_back(id);
            continue;
        }
        if (action != kAdd) continue;

        float values[11];
        for (int j = 0; j < 11; ++j)
            values[j] = read_f32(bytes + offset + 5 + 4 * j);
        if (!std::all_of(std::begin(values), std::end(values), [](float v) {
                return std::isfinite(v);
            }))
            continue;
        const std::uint16_t ttl_ms = read_u16(bytes + offset + 49);
        Mark mark;
        mark.a = {values[0], values[1], values[2]};
        mark.b = {values[3], values[4], values[5]};
        mark.width = std::clamp(values[6], 0.005f, 0.5f);
        mark.color = {
            static_cast<unsigned char>(std::clamp(values[7], 0.0f, 1.0f) * 255.0f),
            static_cast<unsigned char>(std::clamp(values[8], 0.0f, 1.0f) * 255.0f),
            static_cast<unsigned char>(std::clamp(values[9], 0.0f, 1.0f) * 255.0f),
            static_cast<unsigned char>(std::clamp(values[10], 0.0f, 1.0f) * 255.0f)};
        if (!finite(mark.a) || !finite(mark.b) || !std::isfinite(mark.width)) continue;
        mark.expires = now + std::chrono::milliseconds(ttl_ms == 0 ? 65535 : ttl_ms);
        packet.adds.emplace_back(id, mark);
    }
    return true;
}

int make_udp_socket(std::uint16_t port)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(port);
    if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
        std::fprintf(stderr, "No se pudo abrir UDP %u: %s\n", port, std::strerror(errno));
        ::close(fd);
        return -1;
    }
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

bool connector_has_viture_edid(const std::string& connector)
{
    for (int card = 0; card < 8; ++card) {
        const std::string path = "/sys/class/drm/card" + std::to_string(card) +
                                 "-" + connector + "/edid";
        std::ifstream file(path, std::ios::binary);
        if (!file) continue;
        const std::string edid((std::istreambuf_iterator<char>(file)),
                               std::istreambuf_iterator<char>());
        if (edid.find("VITURE") != std::string::npos) return true;
    }
    return false;
}

bool viture_is_only_connected_drm_display()
{
    glob_t paths{};
    if (glob("/sys/class/drm/card*-*/status", 0, nullptr, &paths) != 0) return false;
    int connected = 0;
    int viture = 0;
    for (std::size_t i = 0; i < paths.gl_pathc; ++i) {
        const std::string status_path(paths.gl_pathv[i]);
        std::ifstream status_file(status_path);
        std::string status;
        status_file >> status;
        if (status != "connected") continue;
        ++connected;
        std::string edid_path = status_path.substr(0, status_path.size() - 6) + "edid";
        std::ifstream edid_file(edid_path, std::ios::binary);
        const std::string edid((std::istreambuf_iterator<char>(edid_file)),
                               std::istreambuf_iterator<char>());
        if (edid.find("VITURE") != std::string::npos) ++viture;
    }
    globfree(&paths);
    // Raylib's DRM backend selects the first connected KMS connector. Proceed
    // only when that choice can only be the VITURE panel.
    return connected == 1 && viture == 1;
}

int find_viture_monitor()
{
    for (int i = 0; i < GetMonitorCount(); ++i) {
        std::string name = GetMonitorName(i);
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) {
            return static_cast<char>(std::toupper(c));
        });
        if (name.find("VITURE") != std::string::npos) return i;
        if (name == "DP-1" && connector_has_viture_edid(name)) return i;
    }
    return -1;
}

XRDeviceProviderHandle connect_carina(int& pid_out)
{
    const std::vector<int> devices = find_viture_devices();
    XRDeviceProviderHandle selected = nullptr;
    for (int pid : devices) {
        XRDeviceProviderHandle handle = xr_device_provider_create(pid);
        if (!handle) continue;
        const int type = xr_device_provider_get_device_type(handle);
        if (type != XR_DEVICE_TYPE_VITURE_CARINA) {
            xr_device_provider_destroy(handle);
            continue;
        }
        if (selected) {
            xr_device_provider_destroy(handle);
            xr_device_provider_destroy(selected);
            std::fprintf(stderr, "Hay más de un dispositivo Carina conectado.\n");
            return nullptr;
        }
        selected = handle;
        pid_out = pid;
    }
    if (!selected) {
        std::fprintf(stderr, "No se encontró una VITURE Luma Ultra con Carina.\n");
        return nullptr;
    }

    if (xr_device_provider_set_dof_type_carina(selected, 1) != VITURE_GLASSES_SUCCESS ||
        xr_device_provider_initialize(selected, nullptr, nullptr) != VITURE_GLASSES_SUCCESS) {
        std::fprintf(stderr,
                     "No se pudo inicializar Carina 6DoF. El SDK detecta la VITURE, pero no puede abrir el USB; revisa la regla udev para 35ca:1104.\n");
        xr_device_provider_destroy(selected);
        return nullptr;
    }
    const int callback_rc = xr_device_provider_register_callbacks_carina(
        selected, carina_pose_callback, nullptr, nullptr, carina_stereo_callback);
    if (callback_rc != VITURE_GLASSES_SUCCESS) {
        std::fprintf(stderr, "No se pudo registrar el callback de cámara Carina.\n");
        xr_device_provider_shutdown(selected);
        xr_device_provider_destroy(selected);
        return nullptr;
    }
    if (xr_device_provider_start(selected) != VITURE_GLASSES_SUCCESS) {
        std::fprintf(stderr, "No se pudo iniciar Carina.\n");
        xr_device_provider_shutdown(selected);
        xr_device_provider_destroy(selected);
        return nullptr;
    }
    return selected;
}

void draw_mark(const Mark& mark, const Alignment& alignment, bool coordinates_are_world = false)
{
    const Vec3 a = coordinates_are_world ? mark.a : transform_point(alignment, mark.a);
    const Vec3 b = coordinates_are_world ? mark.b : transform_point(alignment, mark.b);
    Vec3 direction{b.x - a.x, 0.0f, b.z - a.z};
    const float length = std::hypot(direction.x, direction.z);
    if (length < 1e-5f) return;
    direction.x /= length;
    direction.z /= length;
    const Vec3 side{-direction.z * mark.width * 0.5f, 0.0f,
                    direction.x * mark.width * 0.5f};
    const Vector3 a1{a.x + side.x, a.y, a.z + side.z};
    const Vector3 a2{a.x - side.x, a.y, a.z - side.z};
    const Vector3 b1{b.x + side.x, b.y, b.z + side.z};
    const Vector3 b2{b.x - side.x, b.y, b.z - side.z};
    DrawTriangle3D(a1, b1, a2, mark.color);
    DrawTriangle3D(a2, b1, b2, mark.color);
}

bool update_pose(XRDeviceProviderHandle handle, Pose& pose)
{
    float data[7] = {};
    int status = 1;
    const int rc = xr_device_provider_get_gl_pose_carina(handle, data, 0.0, &status);
    if (rc != VITURE_GLASSES_SUCCESS || status != 0) return false;
    Pose sample;
    sample.position = {data[0], data[1], data[2]};
    for (int i = 0; i < 4; ++i) sample.q[i] = data[i + 3];
    if (!normalize_pose(sample)) return false;
    pose = sample;
    std::lock_guard<std::mutex> lock(g_pose_history_mutex);
    g_polled_poses.push_back({sample, std::chrono::steady_clock::now()});
    while (g_polled_poses.size() > 32) g_polled_poses.pop_front();
    return true;
}

void update_texture(Texture2D& texture, std::vector<std::uint8_t>& pixels, int width, int height)
{
    if (texture.id && (texture.width != width || texture.height != height)) {
        UnloadTexture(texture);
        texture = {};
    }
    if (texture.id) {
        UpdateTexture(texture, pixels.data());
    } else {
        const Image image{pixels.data(), width, height, 1, PIXELFORMAT_UNCOMPRESSED_GRAYSCALE};
        texture = LoadTextureFromImage(image);
    }
}

}  // namespace

int main(int argc, char** argv)
{
    std::uint16_t port = 45454;
    bool udp_mode = false;
    int command_fd = STDIN_FILENO;
    std::string calibration_path = ANDA_VITURE_CALIBRATION_DEFAULT;
    double eye_height = 1.65;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--udp") == 0) {
            udp_mode = true;
        } else if (std::strcmp(argv[i], "--control-fd") == 0 && i + 1 < argc) {
            command_fd = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--debug-frame") == 0 && i + 1 < argc) {
            g_debug_frame = argv[++i];
        } else if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            const long value = std::strtol(argv[++i], nullptr, 10);
            if (value < 1 || value > 65535) {
                std::fprintf(stderr, "El puerto debe estar entre 1 y 65535.\n");
                return 2;
            }
            port = static_cast<std::uint16_t>(value);
        } else if (std::strcmp(argv[i], "--calibration") == 0 && i + 1 < argc) {
            calibration_path = argv[++i];
        } else if (std::strcmp(argv[i], "--eye-height") == 0 && i + 1 < argc) {
            eye_height = std::strtod(argv[++i], nullptr);
            if (!std::isfinite(eye_height) || eye_height < 1.0 || eye_height > 2.4) {
                std::fprintf(stderr, "La altura ocular debe estar entre 1,0 y 2,4 metros.\n");
                return 2;
            }
        }
    }

    anda_viture::StereoCalibration stereo_calibration;
    std::string calibration_error;
    if (!stereo_calibration.load(calibration_path, calibration_error)) {
        std::fprintf(stderr, "%s\n", calibration_error.c_str());
        return 2;
    }
    if (!stereo_calibration.verified_for_this_device)
        std::fprintf(stderr, "AVISO: calibración estéreo inicial no validada físicamente en estas gafas: %s\n",
                     calibration_path.c_str());
    anda_viture::StereoMatcher stereo_matcher(std::move(stereo_calibration));

    std::signal(SIGINT, stop_signal);
    std::signal(SIGTERM, stop_signal);
    xr_device_provider_set_log_level(LOG_LEVEL_ERROR);
    SetTraceLogLevel(LOG_WARNING);
#if defined(ANDA_PLATFORM_DRM)
    if (!viture_is_only_connected_drm_display()) {
        std::fprintf(stderr, "No se inició el visor: VITURE debe ser la única pantalla DRM conectada.\n");
        return 2;
    }
    InitWindow(1920, 1200, "ANDA VITURE");
#else
    SetConfigFlags(FLAG_WINDOW_HIDDEN);
    InitWindow(1280, 720, "ANDA VITURE");
#endif
    if (!IsWindowReady()) {
#if defined(ANDA_PLATFORM_DRM)
        std::fprintf(stderr, "No se pudo abrir DRM/KMS en /dev/dri/card0. Comprueba el acceso del usuario al dispositivo.\n");
#else
        const char* display = std::getenv("DISPLAY");
        std::fprintf(stderr, "No se pudo abrir la sesión gráfica DISPLAY=%s. "
                             "El visor necesita el X local conectado a las VITURE.\n",
                     display ? display : "(vacío)");
#endif
        return 2;
    }
#if defined(ANDA_PLATFORM_DRM)
    const int width = GetMonitorWidth(0);
    const int height = GetMonitorHeight(0);
    if (width <= 0 || height <= 0) {
        std::fprintf(stderr, "DRM/KMS no informó el tamaño de la pantalla VITURE.\n");
        CloseWindow();
        return 2;
    }
#else
    const int monitor = find_viture_monitor();
    if (monitor < 0) {
        const char* display = std::getenv("DISPLAY");
        std::fprintf(stderr,
                     "No se identificó la pantalla VITURE en DISPLAY=%s; monitores visibles:\n",
                     display ? display : "(vacío)");
        for (int i = 0; i < GetMonitorCount(); ++i)
            std::fprintf(stderr, "  %s\n", GetMonitorName(i));
        std::fprintf(stderr, "El visor no se abrirá en otra pantalla.\n");
        CloseWindow();
        return 2;
    }
    const int width = GetMonitorWidth(monitor);
    const int height = GetMonitorHeight(monitor);
    SetWindowSize(width, height);
    SetWindowMonitor(monitor);
    SetWindowState(FLAG_FULLSCREEN_MODE);
    ClearWindowState(FLAG_WINDOW_HIDDEN);
#endif
    SetTargetFPS(60);

    const int socket_fd = udp_mode ? make_udp_socket(port) : -1;
    if (udp_mode && socket_fd < 0) {
        CloseWindow();
        return 2;
    }

    int pid = -1;
    XRDeviceProviderHandle handle = connect_carina(pid);
    std::thread perception_thread;
    if (handle) {
        std::fprintf(stdout, "Carina activo (PID 0x%04X); cámara estéreo y pose sincronizadas.\n", pid);
        std::fprintf(stdout, "Control: calibrar | altura 1.70 | camaras on/off | salir\n");
        g_eye_height = eye_height;
        g_perception_running = true;
        perception_thread = std::thread([&stereo_matcher] {
            perception_worker(stereo_matcher);
        });
    }

    Camera3D camera{};
    camera.fovy = 2.0f * std::atan(std::tan(52.0f * DEG2RAD * 0.5f) /
                                   std::hypot(static_cast<float>(width) / height, 1.0f)) * RAD2DEG;
    camera.projection = CAMERA_PERSPECTIVE;
    std::unordered_map<std::int32_t, Mark> marks;
    Anchor sim_anchor;
    bool have_anchor = false;
    bool needs_alignment = true;
    Alignment alignment;
    std::uint16_t aligned_revision = 0;
    bool have_sequence = false;
    std::uint32_t last_sequence = 0;
    Pose pose;
    auto last_stable_pose = std::chrono::steady_clock::time_point{};
    auto next_status = last_stable_pose;
    auto next_preview = last_stable_pose;
    auto preview_received = last_stable_pose;
    auto last_inclination = last_stable_pose;
    float pitch = 0.0f;
    bool looking_down = false;
    Texture2D left_texture{}, right_texture{};
    std::uint64_t preview_sequence = 0;
    std::array<std::uint8_t, 65536> bytes{};
    std::string terminal_input;

    while (!WindowShouldClose() && g_running) {
        poll_terminal_commands(command_fd, terminal_input);
        if (!g_running) break;
        if (IsKeyPressed(KEY_Q) || IsKeyPressed(KEY_ESCAPE)) break;
        if (IsKeyPressed(KEY_R)) {
            needs_alignment = true;
            alignment.ready = false;
            g_reset_ground_plane = true;
        }

        if (socket_fd >= 0) {
            for (;;) {
                const ssize_t received = recvfrom(socket_fd, bytes.data(), bytes.size(), 0, nullptr, nullptr);
                if (received < 0) {
                    if (errno != EAGAIN && errno != EWOULDBLOCK)
                        std::fprintf(stderr, "Error UDP: %s\n", std::strerror(errno));
                    break;
                }
                WirePacket packet;
                if (!parse_packet(bytes.data(), static_cast<std::size_t>(received), packet)) continue;
                if (have_sequence && static_cast<std::int32_t>(packet.sequence - last_sequence) <= 0) continue;
                have_sequence = true;
                last_sequence = packet.sequence;
                if (!have_anchor || packet.anchor.revision != sim_anchor.revision) {
                    sim_anchor = packet.anchor;
                    have_anchor = true;
                    marks.clear();
                    needs_alignment = true;
                    alignment.ready = false;
                }
                if (packet.delete_all) marks.clear();
                for (const auto id : packet.deletes) marks.erase(id);
                for (const auto& item : packet.adds) marks[item.first] = item.second;
            }
        }

        if (handle && update_pose(handle, pose))
            last_stable_pose = std::chrono::steady_clock::now();
        const auto now = std::chrono::steady_clock::now();
        PerceptionSnapshot perception;
        {
            std::lock_guard<std::mutex> lock(g_perception_mutex);
            perception = g_perception_snapshot;
        }
        const bool perception_fresh = perception.has_frame && now - perception.updated <= kStereoFreshness;
        const bool tracked_pose = pose.stable && now - last_stable_pose <= std::chrono::milliseconds(500);
        const bool capture_pose = !tracked_pose && perception_fresh && perception.capture_pose.stable;
        const bool pose_fresh = tracked_pose || capture_pose;
        const Pose& render_pose = capture_pose ? perception.capture_pose : pose;
        if (tracked_pose && have_anchor && (needs_alignment || aligned_revision != sim_anchor.revision)) {
            alignment = align_world(sim_anchor, pose);
            aligned_revision = sim_anchor.revision;
            needs_alignment = false;
            std::fprintf(stdout, "Ancla ANDA alineada con la pose Carina.\n");
        }

        camera.position = {render_pose.position.x, render_pose.position.y, render_pose.position.z};
        const QuatF q = pose_quaternion(render_pose);
        const Vec3 forward = rotate(q, {0.0f, 0.0f, -1.0f});
        if (pose_fresh) {
            pitch = std::asin(std::clamp(forward.y, -1.0f, 1.0f)) * RAD2DEG;
            last_inclination = now;
        }
        // Hold only the inclination gate through a short gap between poses.
        // Rendering still requires a fresh pose and a fresh stereo result.
        const bool inclination_fresh = now - last_inclination <= std::chrono::milliseconds(750);
        const bool down_now = inclination_fresh && pitch <= (looking_down ? -17.0f : -20.0f);
        if (down_now != looking_down) {
            looking_down = down_now;
            std::printf("ANDA: inclinación %.1f°, marcas %s.\n", pitch,
                        looking_down ? "habilitadas" : "ocultas");
        }
        const Vec3 up = rotate(q, {0.0f, 1.0f, 0.0f});
        camera.target = {camera.position.x + forward.x,
                         camera.position.y + forward.y,
                         camera.position.z + forward.z};
        camera.up = {up.x, up.y, up.z};

        for (auto it = marks.begin(); it != marks.end();) {
            if (it->second.expires <= now) it = marks.erase(it);
            else ++it;
        }

        std::uint64_t pair_count;
        {
            std::lock_guard<std::mutex> lock(g_stereo_mutex);
            pair_count = g_stereo_sequence;
        }
        if (now >= next_status) {
            std::printf("@estado %d %.3f %d %llu %zu %zu %d %zu %lld %s\t%s\n",
                        inclination_fresh, pitch, looking_down,
                        static_cast<unsigned long long>(pair_count),
                        perception_fresh ? perception.ground_plane_points : 0,
                        perception_fresh ? perception.marks.size() : 0, g_preview,
                        perception.stereo.matches,
                        perception.has_frame ? static_cast<long long>(
                            std::chrono::duration_cast<std::chrono::milliseconds>(
                                now - perception.updated).count()) : -1,
                        tracked_pose ? "6dof" : capture_pose ? "captura" :
                        inclination_fresh ? "reciente" : "ninguna",
                        perception.message.c_str());
            std::fflush(stdout);
            next_status = now + std::chrono::milliseconds(100);
        }
        if (g_preview && now >= next_preview) {
            anda_viture::StereoFrame frame;
            if (take_new_stereo_frame(preview_sequence, frame)) {
                update_texture(left_texture, frame.left, frame.width, frame.height);
                update_texture(right_texture, frame.right, frame.width, frame.height);
                preview_received = frame.received;
            }
            next_preview = now + std::chrono::milliseconds(100);
        }

        BeginDrawing();
        ClearBackground(BLACK);
        if (g_preview) {
            DrawText("Carina: izquierda / derecha", 25, 25, 26, RAYWHITE);
            if (left_texture.id && right_texture.id &&
                now - preview_received < std::chrono::milliseconds(500)) {
                const float scale = std::min((width * 0.47f) / left_texture.width,
                                             (height * 0.78f) / left_texture.height);
                DrawTextureEx(left_texture, {width * 0.02f, height * 0.12f}, 0, scale, WHITE);
                DrawTextureEx(right_texture, {width * 0.51f, height * 0.12f}, 0, scale, WHITE);
            } else {
                DrawText("Esperando el par estereo...", 25, 70, 22, LIGHTGRAY);
            }
        } else if (pose_fresh) {
            BeginMode3D(camera);
            if (tracked_pose && alignment.ready)
                for (const auto& entry : marks) draw_mark(entry.second, alignment);
            if (looking_down && perception_fresh)
                for (const auto& mark : perception.marks)
                    if (mark.expires > now) draw_mark(mark, alignment, true);
            EndMode3D();
            DrawText("ANDA · detección estéreo de suelo y obstáculos", 20, 20, 24, RAYWHITE);
            DrawText(perception_fresh ? perception.message.c_str() :
                     (handle ? "Esperando cámara estéreo Carina..." :
                               "Carina sin acceso USB; revisa la regla udev."),
                     20, 54, 18, LIGHTGRAY);
            if (udp_mode) {
                DrawText(alignment.ready ? "Ancla ROS/UDP alineada" :
                         "Esperando ancla ANDA por UDP...", 20, 82, 18, LIGHTGRAY);
            }
            if (!stereo_matcher.calibration_verified())
                DrawText("Calibración inicial sin validar para esta unidad", 20, 110, 18, ORANGE);
            DrawText(TextFormat("Inclinacion: %.1f grados", pitch), 20, height - 38, 18, LIGHTGRAY);
            if (capture_pose)
                DrawText("Pose de la captura; anclaje continuo no disponible", 20, 140, 18, ORANGE);
        } else {
            DrawText(handle ? "Buscando pose Carina estable..." :
                     "Carina sin acceso USB; revisa la regla udev.", 30, 30, 24, RAYWHITE);
            DrawText("La percepción estéreo necesita pose 6DoF estable.", 30, 68, 20, LIGHTGRAY);
        }
        EndDrawing();
    }

    marks.clear();
    if (handle) {
        xr_device_provider_stop(handle);
        g_perception_running = false;
        g_stereo_cv.notify_all();
        if (perception_thread.joinable()) perception_thread.join();
        xr_device_provider_shutdown(handle);
        xr_device_provider_destroy(handle);
    } else if (perception_thread.joinable()) {
        g_perception_running = false;
        g_stereo_cv.notify_all();
        perception_thread.join();
    }
    if (socket_fd >= 0) ::close(socket_fd);
    if (left_texture.id) UnloadTexture(left_texture);
    if (right_texture.id) UnloadTexture(right_texture);
    CloseWindow();
    return 0;
}
