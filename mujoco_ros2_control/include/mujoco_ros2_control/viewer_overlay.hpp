// Copyright (c) 2026 Wei-Hsuan Cheng
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#ifndef MUJOCO_ROS2_CONTROL__VIEWER_OVERLAY_HPP_
#define MUJOCO_ROS2_CONTROL__VIEWER_OVERLAY_HPP_

#include <string>

namespace mujoco_ros2_control
{

// What the viewer's keys switch in the extra geoms simulated sensors draw into its scene.
struct ViewerOverlay
{
  // How lidar returns are colored: world height, the ray's elevation in the sensor frame
  // (which part of the scan it came from), its firing time within the frame, or its laser line.
  enum class LidarColor
  {
    kHeight,
    kElevation,
    kTime,
    kLine,
  };
  static constexpr int kLidarColorCount = 4;

  bool lidar_points{true};  // L
  LidarColor lidar_color{LidarColor::kHeight};  // Shift+L cycles
};

inline const char *to_string(ViewerOverlay::LidarColor color)
{
  switch (color)
  {
    case ViewerOverlay::LidarColor::kHeight:
      return "height";
    case ViewerOverlay::LidarColor::kElevation:
      return "elevation";
    case ViewerOverlay::LidarColor::kTime:
      return "time";
    case ViewerOverlay::LidarColor::kLine:
      return "line";
  }
  return "height";
}

inline bool parse_lidar_color(const std::string &name, ViewerOverlay::LidarColor &color)
{
  for (int i = 0; i < ViewerOverlay::kLidarColorCount; ++i)
  {
    const auto candidate = static_cast<ViewerOverlay::LidarColor>(i);
    if (name == to_string(candidate))
    {
      color = candidate;
      return true;
    }
  }
  return false;
}

}  // namespace mujoco_ros2_control

#endif  // MUJOCO_ROS2_CONTROL__VIEWER_OVERLAY_HPP_
