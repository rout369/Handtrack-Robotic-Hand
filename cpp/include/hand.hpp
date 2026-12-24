#pragma once
#include <array>
#include <string>
#include <vector>
 
#include "vector3.hpp"
 
namespace handtrack {
 
constexpr int kNumLandmarks = 21;
 
// MediaPipe hand landmark indices.
enum Landmark : int {
    WRIST = 0,
    THUMB_CMC, THUMB_MCP, THUMB_IP, THUMB_TIP,          // 1-4
    INDEX_MCP, INDEX_PIP, INDEX_DIP, INDEX_TIP,         // 5-8
    MIDDLE_MCP, MIDDLE_PIP, MIDDLE_DIP, MIDDLE_TIP,     // 9-12
    RING_MCP, RING_PIP, RING_DIP, RING_TIP,             // 13-16
    PINKY_MCP, PINKY_PIP, PINKY_DIP, PINKY_TIP          // 17-20
};
 
struct Hand {
    std::string label;  // "Left" or "Right"
    double score{0.0};  // handedness confidence
    // Image landmarks: x,y normalized to image width/height (distorted aspect).
    std::array<Vector3, kNumLandmarks> landmarks{};
    // World landmarks: real 3D coordinates in meters, origin near the hand centre.
    // Use these for angles and distances. Only valid if has_world is true.
    std::array<Vector3, kNumLandmarks> world{};
    bool has_world{false};
 
    const Vector3& operator[](Landmark i) const { return landmarks[i]; }
    Vector3& operator[](Landmark i) { return landmarks[i]; }
    const Vector3& w(Landmark i) const { return world[i]; }
};
 
struct Frame {
    long frame_id{0};
    double t_ms{0.0};
    long long t_capture_ns{0};  // wall-clock time the camera frame was captured (0 = unknown)
    long long t_send_ns{0};     // wall-clock time Python wrote this line (0 = unknown)
    double infer_ms{0.0};       // MediaPipe inference time reported by Python
    std::vector<Hand> hands;
};
 
}  // namespace handtrack
 