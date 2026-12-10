#ifndef FEATURE_POINT_HPP
#define FEATURE_POINT_HPP

#include "tools.hpp"
#include <cstring>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#ifdef VOXELSLAM_WITH_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

typedef pcl::PointXYZINormal PointType;
using namespace std;

enum LID_TYPE{LIVOX, VELODYNE, OUSTER, HESAI, ROBOSENSE, TARTANAIR, LIVOX_PC2};

namespace velodyne_ros {
  struct EIGEN_ALIGN16 Point {
      PCL_ADD_POINT4D;
      // float intensity;
      float time;
      std::uint16_t ring;
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    // (float, intensity, intensity)
    (float, time, time)
    (std::uint16_t, ring, ring)
)

namespace ouster_ros
{
  struct EIGEN_ALIGN16 Point
  {
    PCL_ADD_POINT4D;
    float intensity;
    uint32_t t;
    uint16_t reflectivity;
    uint8_t  ring;
    // uint16_t ambient;
    uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}
POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  // use std::uint32_t to avoid conflicting with pcl::uint32_t
  (std::uint32_t, t, t)
  // (std::uint16_t, reflectivity, reflectivity)
  // (std::uint8_t, ring, ring)
  // (std::uint16_t, ambient, ambient)
  // (std::uint32_t, range, range)
)

namespace xt32_ros {
  struct EIGEN_ALIGN16 Point {
      PCL_ADD_POINT4D;
      float intensity;
      double timestamp;
      uint16_t ring;
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(xt32_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (double, timestamp, timestamp)
    (std::uint16_t, ring, ring)
)


namespace rslidar_ros {
  struct EIGEN_ALIGN16 Point {
      PCL_ADD_POINT4D;
      float intensity;
      std::uint16_t ring;
      double timestamp;
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}
POINT_CLOUD_REGISTER_POINT_STRUCT(rslidar_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (std::uint16_t, ring, ring)
    (double, timestamp, timestamp)
)

class Features
{
public:
  int lidar_type, point_filter_num;
  double blind = 1;
  double omega_l = 3610;

#ifdef VOXELSLAM_WITH_LIVOX
  double process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    livox_handler(msg, pl_full);
    return toSec(msg->header.stamp);
  }
#endif

  double process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    double t0 = toSec(msg->header.stamp);
    switch(lidar_type)
    {
    case LIVOX_PC2:
      return livox_pc2_handler(*msg, pl_full);
    case VELODYNE:
      velodyne_handler(msg, pl_full);
      break;

    case OUSTER:
      ouster_handler(msg, pl_full);
      break;

    case HESAI:
      hesai_handler(msg, pl_full);
      break;

    case ROBOSENSE:
      t0 = robosense_handler(msg, pl_full);
      break;

    case TARTANAIR:
      tartanair_handler(msg, pl_full);
      break;

    default:
      printf("Lidar Type Error\n");
      exit(0);
    }

    return t0;
  }

#ifdef VOXELSLAM_WITH_LIVOX
  void livox_handler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    if(msg->point_num != msg->points.size()) return;
    int plsize = msg->point_num;
    pl_full.reserve(plsize);

    for(int i=0; i<plsize; i++)
    {
      PointType ap;
      ap.x = msg->points[i].x;
      ap.y = msg->points[i].y;
      ap.z = msg->points[i].z;
      ap.intensity = msg->points[i].reflectivity;
      if(!std::isfinite(ap.x) || !std::isfinite(ap.y) || !std::isfinite(ap.z)) continue;
      ap.curvature = msg->points[i].offset_time / float(1000000000); // s

      if(i % point_filter_num == 0)
      {
        if(ap.x*ap.x + ap.y*ap.y + ap.z*ap.z > blind)
        {
          pl_full.push_back(ap);
        }
      }

    }

  }
#endif

private:
  double last_livox_pc2_point_ns = -1;

  double livox_pc2_handler(const sensor_msgs::msg::PointCloud2 &msg,
                           pcl::PointCloud<PointType> &cloud)
  {
    using Field = sensor_msgs::msg::PointField;
    const auto has_field = [&msg](const char *name, uint32_t offset, uint8_t type) {
      return std::any_of(msg.fields.begin(), msg.fields.end(), [&](const Field &field) {
        return field.name == name && field.offset == offset &&
               field.datatype == type && field.count == 1;
      });
    };
    // Livox ROS driver 2 publishes tightly packed, little-endian points.
    constexpr size_t step = 26;
    if(msg.is_bigendian || msg.point_step != step || msg.width == 0 || msg.height == 0 ||
       msg.row_step < size_t(msg.width) * step ||
       msg.data.size() < size_t(msg.row_step) * msg.height ||
       !has_field("x", 0, Field::FLOAT32) || !has_field("y", 4, Field::FLOAT32) ||
       !has_field("z", 8, Field::FLOAT32) || !has_field("intensity", 12, Field::FLOAT32) ||
       !has_field("timestamp", 18, Field::FLOAT64))
      return -1;

    const double header_ns = double(int64_t(msg.header.stamp.sec) * 1000000000 +
                                    msg.header.stamp.nanosec);
    // Consecutive Livox messages may overlap by less than one millisecond.
    // The deskewer works forward from the previous scan end, so discard only
    // the overlapping prefix in time. Reject larger overlaps as invalid input.
    if(last_livox_pc2_point_ns - header_ns > 1e6)
      return -1;
    const double start_ns = std::max(header_ns, last_livox_pc2_point_ns);
    double end_ns = start_ns;
    size_t index = 0;
    cloud.reserve(size_t(msg.width) * msg.height / point_filter_num + 1);
    for(size_t row = 0; row < msg.height; ++row)
    {
      const uint8_t *data = msg.data.data() + row * msg.row_step;
      for(size_t col = 0; col < msg.width; ++col, ++index, data += step)
      {
        double time_ns;
        std::memcpy(&time_ns, data + 18, sizeof(time_ns));
        if(!std::isfinite(time_ns) || time_ns < start_ns)
          continue;
        // Check absolute-nanosecond semantics before converting to float seconds.
        if(time_ns - header_ns > 0.11 * 1e9)
        {
          cloud.clear();
          return -1;
        }
        end_ns = std::max(end_ns, time_ns);
        if(index % point_filter_num != 0)
          continue;
        PointType point;
        std::memcpy(&point.x, data, sizeof(float));
        std::memcpy(&point.y, data + 4, sizeof(float));
        std::memcpy(&point.z, data + 8, sizeof(float));
        std::memcpy(&point.intensity, data + 12, sizeof(float));
        if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
          continue;
        if(point.x*point.x + point.y*point.y + point.z*point.z <= blind)
          continue;
        point.curvature = static_cast<float>((time_ns - start_ns) * 1e-9);
        cloud.push_back(point);
      }
    }
    last_livox_pc2_point_ns = end_ns;
    return start_ns / 1e9;
  }

public:
  void velodyne_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);

    int plsize = pl_orig.size();
    if(plsize == 0) return;
    if(pl_orig.back().time > 0.01 && pl_orig.back().time < 0.12)
    {
      // for(velodyne_ros::Point &iter : pl_orig.points)
      for(int i=0; i<plsize; i++)
      {
        velodyne_ros::Point &iter = pl_orig[i];
        PointType ap;
        ap.x = iter.x; ap.y = iter.y; ap.z = iter.z;

        // ap.intensity = iter.intensity;
        // ap.curvature = iter.time * 1e-3; // ms
        // ap.curvature = iter.time * 1e-6;
        ap.curvature = iter.time;

        if(i % point_filter_num == 0)
        {
          if(ap.x*ap.x + ap.y*ap.y + ap.z*ap.z > blind)
          {
            pl_full.push_back(ap);
          }
        }
      }

    }
    else
    {
      // lidar clockwise rotate
      bool first_point = true;
      double yaw_first = 0;
      double yaw_last = 0;
      double yaw_bias = 0;
      int cool = 0;
      float max_ang = 0;
      for(int i=0; i<plsize; i++)
      {
        cool--;
        velodyne_ros::Point &iter = pl_orig[i];
        PointType ap;
        ap.x = iter.x; ap.y = iter.y; ap.z = iter.z;

        if(fabs(ap.x) < 0.1)
          continue;

        double yaw_angle = atan2(ap.y, ap.x) * 57.2957 - yaw_bias;
        if(first_point)
        {
          yaw_first = yaw_angle;
          yaw_last  = yaw_angle;
          first_point = false;
        }

        if(ap.x*ap.x + ap.y*ap.y + ap.z*ap.z < blind)
          continue;

        if(yaw_angle - yaw_last > 180 && cool <= 0)
        {
          yaw_bias += 360; yaw_angle-= 360; cool = 1000;
        }

        if(fabs(yaw_angle - yaw_last) > 180)
        {
          yaw_angle += 360;
        }

        ap.curvature = (yaw_first - yaw_angle) / omega_l;
        yaw_last = yaw_angle;

        if(ap.curvature > max_ang)
          max_ang = ap.curvature;

        if(ap.curvature >= 0 && ap.curvature < 0.1)
          if(i % point_filter_num == 0)
            pl_full.push_back(ap);
      }

      // printf("maxang: %f\n", max_ang);
    }

  }

  void ouster_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);

    int plsize = pl_orig.points.size();
    pl_full.reserve(plsize);
    for(int i=0; i<plsize; i++)
    {
      PointType ap;
      ap.x = pl_orig.points[i].x;
      ap.y = pl_orig.points[i].y;
      ap.z = pl_orig.points[i].z;
      ap.intensity = pl_orig[i].intensity;
      // ap.curvature = pl_orig[i].t / float(1e6); // ms
      ap.curvature = pl_orig[i].t / float(1e9); // s

      if(i % point_filter_num == 0)
      {
        if(ap.x*ap.x + ap.y*ap.y + ap.z*ap.z > blind)
        {
          pl_full.points.push_back(ap);
        }
      }

    }

  }

  void hesai_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    pcl::PointCloud<xt32_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);

    int plsize = pl_orig.points.size();
    pl_full.reserve(plsize);
    if(!plsize) return;
    double time_head = pl_orig.points[0].timestamp;
    for(int i=0; i<plsize; i++)
    {
      PointType added_pt;

      added_pt.normal_x = 0;
      added_pt.normal_y = 0;
      added_pt.normal_z = 0;
      added_pt.x = pl_orig.points[i].x;
      added_pt.y = pl_orig.points[i].y;
      added_pt.z = pl_orig.points[i].z;
      added_pt.intensity = pl_orig.points[i].intensity;
      added_pt.curvature = (pl_orig.points[i].timestamp - time_head);

      if (i % point_filter_num == 0)
      {
        if (added_pt.x*added_pt.x+added_pt.y*added_pt.y+added_pt.z*added_pt.z > blind)
        {
          pl_full.points.push_back(added_pt);
        }
      }


    }

  }

  double robosense_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    pcl::PointCloud<rslidar_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);

    int plsize = pl_orig.points.size();
    pl_full.reserve(plsize);
    if(!plsize) return toSec(msg->header.stamp);
    double t0 = pl_orig[0].timestamp;
    for(int i=0; i<plsize; i++)
    {
      PointType ap;
      ap.x = pl_orig.points[i].x;
      ap.y = pl_orig.points[i].y;
      ap.z = pl_orig.points[i].z;
      ap.intensity = pl_orig.points[i].intensity;
      // ap.curvature = (pl_orig[i].timestamp - t0) * float(1e3); //
      ap.curvature = (pl_orig[i].timestamp - t0);

      if(i % point_filter_num == 0)
      {
        if(ap.x*ap.x + ap.y*ap.y + ap.z*ap.z > blind)
        {
          pl_full.points.push_back(ap);
        }
      }

    }

    return t0;
  }

  void tartanair_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    pcl::PointCloud<pcl::PointXYZ> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    pl_full.reserve(pl_orig.size());

    PointType pp; pp.curvature = 0;
    for(pcl::PointXYZ &ap: pl_orig.points)
    {
      pp.x = ap.x;
      pp.y = ap.y;
      pp.z = ap.z;
      pl_full.push_back(pp);
    }

    return;
  }

};

#endif
