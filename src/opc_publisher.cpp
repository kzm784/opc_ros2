#include "opc_ros2/opc_publisher.hpp"

namespace opc {

OpcPublisher::OpcPublisher(const rclcpp::NodeOptions& options)
: Node("opc_visible_publisher", options)
{
  // params
  declare_parameter<std::string>("pose_topic", pose_topic_);
  declare_parameter<std::string>("map_pcd_path", map_pcd_path_);
  declare_parameter<std::string>("frame_id", frame_id_);
  declare_parameter<double>("grid_size", grid_size_);
  declare_parameter<double>("min_x", min_x_);
  declare_parameter<double>("min_y", min_y_);
  declare_parameter<int>("nx", nx_);
  declare_parameter<int>("ny", ny_);
  declare_parameter<double>("eps", eps_);
  declare_parameter<int>("bloom_m_bits", bloom_m_bits_);
  declare_parameter<int>("bloom_k_hash", bloom_k_hash_);
  declare_parameter<double>("max_range", max_range_);

  get_parameter("pose_topic", pose_topic_);
  get_parameter("map_pcd_path", map_pcd_path_);
  get_parameter("frame_id", frame_id_);
  get_parameter("grid_size", grid_size_);
  get_parameter("min_x", min_x_);
  get_parameter("min_y", min_y_);
  get_parameter("nx", nx_);
  get_parameter("ny", ny_);
  get_parameter("eps", eps_);
  get_parameter("bloom_m_bits", bloom_m_bits_);
  get_parameter("bloom_k_hash", bloom_k_hash_);
  get_parameter("max_range", max_range_);

  if (bloom_m_bits_ != 128) {
    RCLCPP_WARN(get_logger(), "[Bloom] Only 128 bits supported. override m_bits=%d -> 128", bloom_m_bits_);
    bloom_m_bits_ = 128;
  }

  if (map_pcd_path_.empty()) {
    RCLCPP_FATAL(get_logger(), "param 'map_pcd_path' is empty.");
    throw std::runtime_error("map_pcd_path is required");
  }

  // load single PCD with vis_bloom128[4] (128-bit)
  if (pcl::io::loadPCDFile(map_pcd_path_, *map_) < 0) {
    RCLCPP_FATAL(get_logger(), "Failed to load PCD: %s", map_pcd_path_.c_str());
    throw std::runtime_error("loadPCD failed");
  }
  RCLCPP_INFO(get_logger(), "[Map] loaded %zu points", map_->size());

  pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("map", rclcpp::QoS(1).transient_local());
  sub_pose_  = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    pose_topic_, rclcpp::SensorDataQoS(), std::bind(&OpcPublisher::poseCallback, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "opc_visible_publisher ready. pose_topic=%s frame_id=%s", pose_topic_.c_str(), frame_id_.c_str());
}

void OpcPublisher::poseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  const double x = msg->pose.pose.position.x;
  const double y = msg->pose.pose.position.y;
  const std::uint32_t G = gridOf(x, y);

  // build visible cloud
  pcl::PointCloud<pcl::PointXYZ> out;
  out.reserve(map_->size() / 20 + 10);

  const bool use_range = (max_range_ > 0.0);
  const double max_r2 = max_range_ * max_range_;

  // Bloom mask (hash計算は1回)
  const auto mask = opc::bloom_mask128_for_gid(G, /*m=*/128, bloom_k_hash_);

  for (const auto& q : map_->points) {
    // optional distance gate
    if (use_range) {
      const double dx = q.x - x;
      const double dy = q.y - y;
      if (dx*dx + dy*dy > max_r2) continue;
    }

    const uint32_t b0 = q.vis_bloom128[0];
    const uint32_t b1 = q.vis_bloom128[1];
    const uint32_t b2 = q.vis_bloom128[2];
    const uint32_t b3 = q.vis_bloom128[3];

    if ( ((b0 & mask[0]) == mask[0]) &&
         ((b1 & mask[1]) == mask[1]) &&
         ((b2 & mask[2]) == mask[2]) &&
         ((b3 & mask[3]) == mask[3]) ) {
      out.emplace_back(q.x, q.y, q.z);
    }
  }

  sensor_msgs::msg::PointCloud2 msg_out;
  pcl::toROSMsg(out, msg_out);
  msg_out.header.stamp = msg->header.stamp;
  msg_out.header.frame_id = frame_id_;
  pub_cloud_->publish(msg_out);

  RCLCPP_DEBUG(get_logger(), "[Publish] grid=%u points=%zu", G, out.size());
}

} // namespace opc

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(opc::OpcPublisher)
