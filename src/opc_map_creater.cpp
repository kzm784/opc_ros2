#include "opc_ros2/opc_map_creater.hpp"
#include "opc_ros2/bloom_utils.hpp"
#include "opc_ros2/point_xyz_bloom.hpp"

#include <filesystem>
#include <fstream>
#include <unordered_set>
#include <cmath>

namespace opc
{

OpcMapCreater::OpcMapCreater(const rclcpp::NodeOptions & options)
: Node("opc_map_creater", options)
{
  // params
  declare_parameter<std::string>("input_pcd_path", "");
  declare_parameter<std::string>("output_dir", "output");
  declare_parameter<double>("grid_size", 30.0);
  declare_parameter<double>("voxel_leaf_size", 1.0);
  declare_parameter<double>("hpr_radius", 50.0);
  declare_parameter<double>("hpr_radius_scale", 100.0);

  declare_parameter<bool>("use_sor", true);
  declare_parameter<int>("sor_mean_k", 50);
  declare_parameter<double>("sor_stddev", 1.0);
  declare_parameter<bool>("extract_ground", true);
  declare_parameter<int>("pmf_max_win", 20);
  declare_parameter<double>("pmf_slope", 1.0);
  declare_parameter<double>("pmf_init_dist", 0.5);
  declare_parameter<double>("pmf_max_dist", 3.0);
  declare_parameter<int>("bloom_m_bits", 128);
  declare_parameter<int>("bloom_k_hash", 3);

  // get params
  get_parameter("input_pcd_path", input_pcd_path_);
  get_parameter("output_dir",     output_dir_);
  get_parameter("grid_size",      grid_size_);
  get_parameter("voxel_leaf_size",voxel_leaf_size_);
  get_parameter("hpr_radius",     hpr_radius_);
  get_parameter("hpr_radius_scale", hpr_radius_scale_);
  get_parameter("use_sor",        use_sor_);
  get_parameter("sor_mean_k",     sor_mean_k_);
  get_parameter("sor_stddev",     sor_stddev_);
  get_parameter("extract_ground", extract_ground_);
  get_parameter("pmf_max_win",    pmf_max_win_);
  get_parameter("pmf_slope",      pmf_slope_);
  get_parameter("pmf_init_dist",  pmf_init_dist_);
  get_parameter("pmf_max_dist",   pmf_max_dist_);
  get_parameter("bloom_m_bits",   bloom_m_bits_);
  get_parameter("bloom_k_hash",   bloom_k_hash_);

  if (bloom_m_bits_ != 128) {
    RCLCPP_WARN(get_logger(), "[Bloom] Only 128 bits supported. override m_bits=%d -> 128", bloom_m_bits_);
    bloom_m_bits_ = 128;
  }

  RCLCPP_INFO(get_logger(), "[Init] input=%s", input_pcd_path_.c_str());
  RCLCPP_INFO(get_logger(), "[Init] outdir=%s", output_dir_.c_str());
  RCLCPP_INFO(get_logger(), "[Init] grid=%.2f voxel=%.2f hpr=%.2f", grid_size_, voxel_leaf_size_, hpr_radius_);
  RCLCPP_INFO(get_logger(), "[Init] SOR=%d (K=%d,std=%.2f) Ground=%d", use_sor_, sor_mean_k_, sor_stddev_, extract_ground_);
  RCLCPP_INFO(get_logger(), "[Init] Bloom m=%d k=%d", bloom_m_bits_, bloom_k_hash_);

  std::filesystem::create_directories(output_dir_);

  run(); // execute pipeline
}

// pipeline
void OpcMapCreater::run() {
  prepareInput();
  buildOpen3D();
  computeGridXY(extract_ground_ ? ground_ : filtered_);
  learnBloomFromAllCells(extract_ground_ ? ground_ : filtered_);
  writeSinglePCDAndMeta();
}

// load -> SOR -> ground(optional)
void OpcMapCreater::prepareInput() {
  if (pcl::io::loadPCDFile(input_pcd_path_, *original_) < 0) {
    RCLCPP_FATAL(get_logger(), "Failed to load PCD: %s", input_pcd_path_.c_str());
    throw std::runtime_error("loadPCD failed");
  }
  RCLCPP_INFO(get_logger(), "[Load] original=%zu", original_->size());

  if (use_sor_) {
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(original_);
    sor.setMeanK(sor_mean_k_);
    sor.setStddevMulThresh(sor_stddev_);
    sor.filter(*filtered_);
  } else {
    *filtered_ = *original_;
  }
  RCLCPP_INFO(get_logger(), "[SOR] filtered=%zu", filtered_->size());

  if (extract_ground_) {
    std::vector<int> idx;
    pcl::ProgressiveMorphologicalFilter<pcl::PointXYZ> pmf;
    pmf.setInputCloud(filtered_);
    pmf.setMaxWindowSize(pmf_max_win_);
    pmf.setSlope(static_cast<float>(pmf_slope_));
    pmf.setInitialDistance(static_cast<float>(pmf_init_dist_));
    pmf.setMaxDistance(static_cast<float>(pmf_max_dist_));
    pmf.extract(idx);

    ground_.reset(new pcl::PointCloud<pcl::PointXYZ>());
    ground_->reserve(idx.size());
    for (int i : idx) {
      if (i >= 0 && i < static_cast<int>(filtered_->size()))
        ground_->push_back(filtered_->points[i]);
    }
    RCLCPP_INFO(get_logger(), "[PMF] ground=%zu", ground_->size());
  }
}

// original_ -> Open3D
void OpcMapCreater::buildOpen3D() {
  o3d_global_.Clear();
  o3d_global_.points_.reserve(original_->size());
  for (const auto& p : original_->points) {
    o3d_global_.points_.emplace_back(p.x, p.y, p.z);
  }

  if (hpr_radius_ <= 0.0) {
    pcl::PointXYZ minP, maxP;
    pcl::getMinMax3D(*original_, minP, maxP);
    const double dx = maxP.x - minP.x;
    const double dy = maxP.y - minP.y;
    const double dz = maxP.z - minP.z;
    const double dia = std::sqrt(dx*dx + dy*dy + dz*dz);
    hpr_radius_ = dia * hpr_radius_scale_;
    RCLCPP_INFO(get_logger(),
      "[HPR] auto radius: diagonal=%.3f * scale=%.3f -> hpr_radius=%.3f",
      dia, hpr_radius_scale_, hpr_radius_);
  } else {
    RCLCPP_INFO(get_logger(), "[HPR] use provided radius=%.3f", hpr_radius_);
  }
}

// compute grid meta
void OpcMapCreater::computeGridXY(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
  pcl::getMinMax3D(*cloud, min_pt_, max_pt_);
  nx_ = std::max(1, static_cast<int>(std::ceil((max_pt_.x - min_pt_.x) / grid_size_)));
  ny_ = std::max(1, static_cast<int>(std::ceil((max_pt_.y - min_pt_.y) / grid_size_)));
  RCLCPP_INFO(get_logger(), "[Grid] nx=%d ny=%d min(%.2f,%.2f) max(%.2f,%.2f)", nx_, ny_, min_pt_.x, min_pt_.y, max_pt_.x, max_pt_.y);

  // 128bit Bloom 配列の再確保＆ゼロ初期化
  bloom_size_ = original_->size();
  vis_bloom_of_id_.reset(new Bloom128Atomic[bloom_size_]);
  for (std::size_t i = 0; i < bloom_size_; ++i) {
    for (auto& w : vis_bloom_of_id_[i]) {
      w.store(0u, std::memory_order_relaxed);
    }
  }
}

// HPR per cell -> visible original indices
std::vector<std::uint32_t> OpcMapCreater::processLocalGridIDs(const pcl::PointCloud<pcl::PointXYZ>::Ptr& local) const {
  pcl::PointCloud<pcl::PointXYZ>::Ptr vg(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::VoxelGrid<pcl::PointXYZ> down;
  down.setInputCloud(local);
  down.setLeafSize(static_cast<float>(voxel_leaf_size_), static_cast<float>(voxel_leaf_size_), static_cast<float>(voxel_leaf_size_));
  down.filter(*vg);
  if (vg->empty()) return {};

  std::unordered_set<std::uint32_t> vis;
  vis.reserve(vg->size() * 4);

  for (size_t i = 0; i < vg->size(); ++i) {
    const auto& vp = vg->points[i];
    try {
      // 必要時のみミューテックスで囲む（通常は不要）
      // std::lock_guard<std::mutex> lk(hpr_mtx_);
      auto [mesh, indices] = o3d_global_.HiddenPointRemoval(Eigen::Vector3d(vp.x, vp.y, vp.z + 1.0), hpr_radius_);
      for (size_t id : indices) {
        if (id < original_->size()) vis.insert(static_cast<std::uint32_t>(id));
      }
    } catch (...) {
      // ignore
    }
  }
  std::vector<std::uint32_t> out;
  out.reserve(vis.size());
  for (auto id : vis) out.push_back(id);
  return out;
}

// learn bloom for all cells
void OpcMapCreater::learnBloomFromAllCells(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_for_cells)
{
#ifdef USE_OPENMP
  #pragma omp parallel for collapse(2) schedule(dynamic)
#endif
  for (int ix = 0; ix < nx_; ++ix) {
    for (int iy = 0; iy < ny_; ++iy) {
      Eigen::Vector4f min_box(min_pt_.x + ix*grid_size_,
                              min_pt_.y + iy*grid_size_,
                              min_pt_.z - 1.0f, 1.0f);
      Eigen::Vector4f max_box(min_pt_.x + (ix+1)*grid_size_,
                              min_pt_.y + (iy+1)*grid_size_,
                              max_pt_.z + 1.0f, 1.0f);

      pcl::CropBox<pcl::PointXYZ> crop;
      crop.setInputCloud(cloud_for_cells);
      crop.setMin(min_box);
      crop.setMax(max_box);

      pcl::PointCloud<pcl::PointXYZ>::Ptr local(new pcl::PointCloud<pcl::PointXYZ>());
      crop.filter(*local);
      if (local->size() < 3) continue;

      auto visible_ids = processLocalGridIDs(local);
      const std::uint32_t G = linearId(ix, iy);

      for (std::uint32_t pid : visible_ids) {
        if (pid < bloom_size_) {
          opc::bloom_add128_atomic(vis_bloom_of_id_[pid], G, /*m=*/128, bloom_k_hash_);
        }
      }

      // RCLCPP_DEBUG(get_logger(), "[Bloom] cell(%d,%d) learned %zu ids", ix, iy, visible_ids.size());
    }
  }
}

// write output PCD + yaml
void OpcMapCreater::writeSinglePCDAndMeta() {
  pcl::PointCloud<PointXYZBloom> out;
  out.reserve(original_->size());

  for (size_t id = 0; id < original_->size(); ++id) {
    const auto& p = original_->points[id];
    PointXYZBloom q;
    q.x = p.x; q.y = p.y; q.z = p.z;
    q.vis_bloom128[0] = vis_bloom_of_id_[id][0].load(std::memory_order_relaxed);
    q.vis_bloom128[1] = vis_bloom_of_id_[id][1].load(std::memory_order_relaxed);
    q.vis_bloom128[2] = vis_bloom_of_id_[id][2].load(std::memory_order_relaxed);
    q.vis_bloom128[3] = vis_bloom_of_id_[id][3].load(std::memory_order_relaxed);
    out.push_back(q);
  }

  std::filesystem::create_directories(output_dir_);
  const std::string pcd_path = output_dir_ + "/global_opc_bloom.pcd";
  pcl::io::savePCDFileBinary(pcd_path, out);
  RCLCPP_INFO(get_logger(), "[Out] wrote %s (%zu pts)", pcd_path.c_str(), out.size());

  const std::string yaml_path = output_dir_ + "/grid_meta_data.yaml";
  std::ofstream ofs(yaml_path);
  ofs << "grid_size: " << grid_size_ << "\n";
  ofs << "nx: " << nx_ << "\n";
  ofs << "ny: " << ny_ << "\n";
  ofs << "min_pt:\n";
  ofs << "  x: " << min_pt_.x << "\n";
  ofs << "  y: " << min_pt_.y << "\n";
  ofs << "max_pt:\n";
  ofs << "  x: " << max_pt_.x << "\n";
  ofs << "  y: " << max_pt_.y << "\n";
  ofs << "eps: " << eps_ << "\n";
  ofs << "bloom:\n";
  ofs << "  m_bits: " << bloom_m_bits_ << "\n";
  ofs << "  k_hash: " << bloom_k_hash_ << "\n";
  ofs.close();
  RCLCPP_INFO(get_logger(), "[Out] wrote %s", yaml_path.c_str());
}

} // namespace opc

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(opc::OpcMapCreater)
