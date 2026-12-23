#pragma once
#include <array>
#include <cstdint>
#include <vector>
#include <nuvo/client.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include <std_msgs/msg/header.hpp>
namespace nuvo_camera {
struct Images {
  sensor_msgs::msg::Image depth, validity;
  sensor_msgs::msg::CameraInfo camera_info;
};
class RayTable {
 public:
  RayTable() = default;

 private:
  std::uint32_t width{};
  std::uint32_t height{};
  unsigned stride{};
  std::array<double, 4> intrinsics{};
  std::vector<float> x_ray;
  std::vector<float> y_ray;

  friend sensor_msgs::msg::PointCloud2 cloud(const Images&, unsigned,
                                             RayTable&);
  friend sensor_msgs::msg::PointCloud2 cloud(const nuvo::client::Frame&,
                                             const std_msgs::msg::Header&,
                                             unsigned, RayTable&);
};
[[nodiscard]] Images convert(const nuvo::client::Frame& frame,
                             const std_msgs::msg::Header& header);
struct RectifiedImage {
  sensor_msgs::msg::Image image;
  sensor_msgs::msg::CameraInfo camera_info;
};
// The image's calibrated grid, which may differ from the matching/depth grid.
// gray8, rgb8 and bgr8 are preserved; the copy establishes ROS message ownership.
[[nodiscard]] RectifiedImage rectified_image(
    const nuvo::client::Frame& frame, const std_msgs::msg::Header& header,
    bool right = false);
// ROS disparity removes the left/right principal-point offset from the native
// matching-grid disparity. Producer range, ROI, quantization and matching
// validity are required; every rejected sample is NaN in the ROS image.
[[nodiscard]] stereo_msgs::msg::DisparityImage disparity(
    const nuvo::client::Frame& frame, const std_msgs::msg::Header& header);
// A calibrated 32FC1 little-endian image, as returned by convert(). Padded
// depth rows are accepted; nonpositive or nonfinite XYZ values become NaN.
[[nodiscard]] sensor_msgs::msg::PointCloud2 cloud(const Images& images,
                                                unsigned stride = 2);
[[nodiscard]] sensor_msgs::msg::PointCloud2 cloud(const Images& images,
                                                unsigned stride,
                                                RayTable& cache);
// Zero-copy PointCloud2 generation directly from a validated Frame without
// allocating intermediate ROS depth/validity Image buffers.
[[nodiscard]] sensor_msgs::msg::PointCloud2 cloud(
    const nuvo::client::Frame& frame, const std_msgs::msg::Header& header,
    unsigned stride, RayTable& cache);
}  // namespace nuvo_camera
