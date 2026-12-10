#ifndef FEATURE_POINT_HPP
#define FEATURE_POINT_HPP

#include "tools.hpp"
#include <cstring>
#include <algorithm>
#include <limits>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#ifdef VOXELSLAM_WITH_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif
#ifdef VOXELSLAM_WITH_LEGACY_LIVOX
#include <livox_interfaces/msg/custom_msg.hpp>
#endif

typedef pcl::PointXYZINormal PointType;
using namespace std;

enum LID_TYPE{LIVOX, VELODYNE, OUSTER, HESAI, ROBOSENSE, TARTANAIR, LIVOX_PC2, LIVOX_LEGACY};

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
  int reject_tag_mask=0;
  bool verify_timebase=true;
  double blind = 1;
  double omega_l = 3610;
  double frame_end_time = -1; // raw scan end, independent of point selection
  double max_scan_duration = 0.11, max_overlap_s = 0.001;
  int timebase_tolerance_ns=1000;
  std::string pc2_time_field="timestamp", pc2_time_format="absolute_ns";
  uint64_t last_custom_end_ns=0;

#ifdef VOXELSLAM_WITH_LIVOX
  double process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    frame_end_time = -1;
    return livox_handler(msg, pl_full);
  }
#endif
#ifdef VOXELSLAM_WITH_LEGACY_LIVOX
  double process(const livox_interfaces::msg::CustomMsg::ConstSharedPtr &msg,pcl::PointCloud<PointType> &cloud)
  { frame_end_time=-1; return livox_handler(msg,cloud); }
#endif

  double process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, pcl::PointCloud<PointType> &pl_full)
  {
    frame_end_time = -1;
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
      return -1;
    }

    return t0;
  }

  // All CustomMsg variants use the same field schema and relative ns offsets.
  template<class Msg>
  double livox_handler(const Msg &msg,pcl::PointCloud<PointType> &cloud)
  {
    if(msg->point_num!=msg->points.size() || msg->points.empty() ||
       msg->header.stamp.sec<0 || msg->header.stamp.nanosec>=1000000000u ||
       point_filter_num<=0) return -1;
    const uint64_t header_ns=uint64_t(msg->header.stamp.sec)*1000000000ULL+
                              msg->header.stamp.nanosec;
    const uint64_t base=msg->timebase;
    const uint64_t discrepancy=header_ns>base ? header_ns-base : base-header_ns;
    if(verify_timebase && discrepancy>uint64_t(timebase_tolerance_ns)) return -1;
    // Header is the explicitly chosen scan time reference, matching the original
    // estimator. A tolerance accommodates integer/double conversion in old drivers.
    if(last_custom_end_ns>header_ns && double(last_custom_end_ns-header_ns)>max_overlap_s*1e9)
      return -1;
    const uint64_t start_ns=std::max(header_ns,last_custom_end_ns);
    uint64_t end_ns=start_ns;
    cloud.reserve(msg->points.size()/point_filter_num+1);
    for(size_t i=0;i<msg->points.size();++i) {
      const auto &p=msg->points[i];
      if(double(p.offset_time)>max_scan_duration*1e9) {cloud.clear();return -1;}
      const uint64_t t=header_ns+uint64_t(p.offset_time);
      if(t<start_ns) continue;
      end_ns=std::max(end_ns,t);
      if(i%point_filter_num || (p.tag&reject_tag_mask)) continue;
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z) ||
         p.x*p.x+p.y*p.y+p.z*p.z<=blind) continue;
      PointType ap{}; ap.x=p.x;ap.y=p.y;ap.z=p.z;ap.intensity=p.reflectivity;
      ap.curvature=float(double(t-start_ns)*1e-9);cloud.push_back(ap);
    }
    if(cloud.empty() || !(end_ns>start_ns)) {cloud.clear();return -1;}
    last_custom_end_ns=end_ns;
    frame_end_time=double(end_ns)*1e-9;
    return double(start_ns)*1e-9;
  }

  // Explicit time field and unit; never infer a timestamp from point index.
  // Field offsets are discovered once per message; no per-point field lookup.
private:
  double last_livox_pc2_point_ns=-1;
  double livox_pc2_handler(const sensor_msgs::msg::PointCloud2 &msg,
                           pcl::PointCloud<PointType> &cloud)
  {
    using Field=sensor_msgs::msg::PointField;
    const size_t step=msg.point_step;
    if(msg.is_bigendian || !step || !msg.width || !msg.height ||
       msg.row_step<size_t(msg.width)*step ||
       msg.height>msg.data.size()/msg.row_step || point_filter_num<=0)
      return -1;
    const auto offset=[&](const char *name,uint8_t type,size_t bytes)->int64_t {
      for(const auto &field:msg.fields)
        if(field.name==name && field.datatype==type && field.count==1 &&
           size_t(field.offset)<=step && bytes<=step-size_t(field.offset))
          return field.offset;
      return -1;
    };
    const auto ox=offset("x",Field::FLOAT32,4), oy=offset("y",Field::FLOAT32,4),
               oz=offset("z",Field::FLOAT32,4), oi=offset("intensity",Field::FLOAT32,4),
               tag=offset("tag",Field::UINT8,1);
    const bool relative=pc2_time_format=="relative_ns" || pc2_time_format=="relative_s";
    const double time_scale=(pc2_time_format=="relative_s" || pc2_time_format=="absolute_s") ? 1e9 : 1.0;
    const auto od=offset(pc2_time_field.c_str(),Field::FLOAT64,8);
    const auto of=pc2_time_format=="relative_s" ? offset(pc2_time_field.c_str(),Field::FLOAT32,4) : -1;
    const auto ou=pc2_time_format=="relative_ns" ? offset(pc2_time_field.c_str(),Field::UINT32,4) : -1;
    if(ox<0 || oy<0 || oz<0 || oi<0 || (od<0 && of<0 && ou<0) || (reject_tag_mask && tag<0)) return -1;
    const double header_ns=double(int64_t(msg.header.stamp.sec)*1000000000LL+
                                  msg.header.stamp.nanosec);
    if(header_ns<0 || msg.header.stamp.nanosec>=1000000000u ||
       last_livox_pc2_point_ns-header_ns>max_overlap_s*1e9) return -1;
    const double start_ns=std::max(header_ns,last_livox_pc2_point_ns);
    double end_ns=start_ns;
    size_t index=0;
    cloud.reserve(size_t(msg.width)*msg.height/point_filter_num+1);
    for(size_t row=0;row<msg.height;++row) {
      const uint8_t *data=msg.data.data()+row*msg.row_step;
      for(size_t col=0;col<msg.width;++col,++index,data+=step) {
        double t;
        if(od>=0) std::memcpy(&t,data+od,sizeof(t));
        else if(of>=0) { float value;std::memcpy(&value,data+of,4);t=value; }
        else { uint32_t value;std::memcpy(&value,data+ou,4);t=value; }
        if(!std::isfinite(t)) continue;
        t=t*time_scale+(relative ? header_ns : 0.0);
        if(!std::isfinite(t)) {cloud.clear();return -1;}
        if(t<header_ns-max_overlap_s*1e9 || t-header_ns>max_scan_duration*1e9) {
          cloud.clear(); return -1;
        }
        if(t<start_ns) continue;
        end_ns=std::max(end_ns,t);
        if(index%point_filter_num || (reject_tag_mask && (data[tag]&reject_tag_mask))) continue;
        PointType p{};
        std::memcpy(&p.x,data+ox,4); std::memcpy(&p.y,data+oy,4);
        std::memcpy(&p.z,data+oz,4); std::memcpy(&p.intensity,data+oi,4);
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
           !std::isfinite(p.intensity)||p.x*p.x+p.y*p.y+p.z*p.z<=blind) continue;
        p.curvature=float((t-start_ns)*1e-9);
        cloud.push_back(p);
      }
    }
    if(cloud.empty() || !(end_ns>start_ns)) { cloud.clear(); return -1; }
    last_livox_pc2_point_ns=end_ns;
    frame_end_time=end_ns*1e-9;
    return start_ns*1e-9;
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
