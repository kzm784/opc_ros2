#ifndef OPC_MAP_CREATER__POINT_XYZ_BLOOM_HPP_
#define OPC_MAP_CREATER__POINT_XYZ_BLOOM_HPP_

#include <pcl/point_types.h>
#include <pcl/impl/point_types.hpp>
#include <cstdint>

struct EIGEN_ALIGN16 PointXYZBloom {
    PCL_ADD_POINT4D;
    std::uint32_t vis_bloom128[4];
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
}   EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT (
    PointXYZBloom,
    (float, x, x)(float, y, y)(float, z, z)
    (std::uint32_t[4], vis_bloom128, vis_bloom128)
)

#endif  // OPC_MAP_CREATER__POINT_XYZ_BLOOM_HPP_