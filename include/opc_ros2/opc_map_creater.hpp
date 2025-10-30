#ifndef OPC_MAP_CREATER__OPC_MAP_CREATER_HPP_
#define OPC_MAP_CREATER__OPC_MAP_CREATER_HPP_

#include <rclcpp/rclcpp.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/progressive_morphological_filter.h>
#include <pcl/io/pcd_io.h>

#include <open3d/geometry/PointCloud.h>
#include <Eigen/Core>

#include <vector>
#include <string>

namespace opc
{

class OpcMapCreater : public rclcpp::Node
{
public:
  explicit OpcMapCreater(const rclcpp::NodeOptions & options);

private:
  void run();
  void prepareInput();
  void buildOpen3D();
  void computeGridXY(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud);
  std::vector<std::uint32_t> processLocalGridIDs(const pcl::PointCloud<pcl::PointXYZ>::Ptr& local) const;
  void learnBloomFromAllCells(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_for_cells);
  void writeSinglePCDAndMeta();

  inline std::uint32_t linearId(int ix, int iy) const
  { return static_cast<std::uint32_t>(ix + nx_ * iy); }

  // parameters
  std::string input_pcd_path_{};
  std::string output_dir_{"output"};
  double grid_size_{30.0};
  double voxel_leaf_size_{1.0};
  double hpr_radius_{50.0};
  double hpr_radius_scale_{100.0};
  bool use_sor_{true};
  int  sor_mean_k_{50};
  double sor_stddev_{1.0};
  bool  extract_ground_{true};
  int   pmf_max_win_{20};
  float pmf_slope_{1.0f};
  float pmf_init_dist_{0.5f};
  float pmf_max_dist_{3.0f};
  
  // Bloom
  int bloom_m_bits_{32};
  int bloom_k_hash_{3};

  // data
  pcl::PointCloud<pcl::PointXYZ>::Ptr original_{new pcl::PointCloud<pcl::PointXYZ>};
  pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_{new pcl::PointCloud<pcl::PointXYZ>};
  pcl::PointCloud<pcl::PointXYZ>::Ptr ground_{new pcl::PointCloud<pcl::PointXYZ>};
  open3d::geometry::PointCloud o3d_global_;
  pcl::PointXYZ min_pt_{}, max_pt_{};
  int nx_{0}, ny_{0};
  const double eps_{1e-6};
  using Bloom128Atomic = std::array<std::atomic<uint32_t>, 4>;
  std::unique_ptr<Bloom128Atomic[]> vis_bloom_of_id_;
  std::size_t bloom_size_ = 0;
};

}  // namespace opc

#endif  // OPC_MAP_CREATER__OPC_MAP_CREATER_HPP_