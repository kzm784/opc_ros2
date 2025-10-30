#ifndef OPC_MAP_CREATER__OPC_PUBLISHER_HPP_
#define OPC_MAP_CREATER__OPC_PUBLISHER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

#include "opc_ros2/point_xyz_bloom.hpp"
#include "opc_ros2/bloom_utils.hpp"

namespace opc {

// Subscribe to /pcl_pose, publish visible points for current grid.
class OpcPublisher : public rclcpp::Node {
public:
  explicit OpcPublisher(const rclcpp::NodeOptions& options);

private:
  // callbacks
  void poseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  // utils
  inline std::uint32_t linearId(int ix, int iy) const {
    return static_cast<std::uint32_t>(ix + nx_ * iy);
  }
  inline std::uint32_t gridOf(double x, double y) const {
    int gx = static_cast<int>(std::floor((x - min_x_ - eps_) / grid_size_));
    int gy = static_cast<int>(std::floor((y - min_y_ - eps_) / grid_size_));
    gx = std::clamp(gx, 0, nx_ - 1);
    gy = std::clamp(gy, 0, ny_ - 1);
    return linearId(gx, gy);
  }

  // params
  std::string pose_topic_{"/pcl_pose"};
  std::string map_pcd_path_{};
  std::string frame_id_{"map"};
  double grid_size_{30.0};
  double min_x_{0.0}, min_y_{0.0};
  int nx_{1}, ny_{1};
  double eps_{1e-6};

  // bloom config
  int bloom_m_bits_{32};
  int bloom_k_hash_{3};

  // optional runtime filter
  double max_range_{-1.0};

  // data
  pcl::PointCloud<PointXYZBloom>::Ptr map_{new pcl::PointCloud<PointXYZBloom>()};

  // io
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
};

} // namespace opc


#endif  // OPC_MAP_CREATER__OPC_PUBLISHER_HPP_