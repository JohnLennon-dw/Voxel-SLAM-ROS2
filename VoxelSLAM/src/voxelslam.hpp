#pragma once

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <limits>
#include <pcl/pcl_macros.h>
#include "tools.hpp"
#include "ekf_imu.hpp"
#include "voxel_map.hpp"
#include "feature_point.hpp"
#include "loop_refine.hpp"
#include <mutex>
#include <Eigen/Eigenvalues>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#ifdef VOXELSLAM_WITH_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <malloc.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <Eigen/Sparse>
#include <Eigen/SparseQR>
#include "BTC.h"

using namespace std;

using PubCloud = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;
rclcpp::Node::SharedPtr g_node;
std::shared_ptr<tf2_ros::TransformBroadcaster> g_tf_br;
PubCloud pub_scan, pub_cmap, pub_init, pub_pmap, pub_final_map;
int final_map_max_points=1000000;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom;
rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu;
rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl;
#ifdef VOXELSLAM_WITH_LIVOX
rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox;
#endif
#ifdef VOXELSLAM_WITH_LEGACY_LIVOX
rclcpp::Subscription<livox_interfaces::msg::CustomMsg>::SharedPtr sub_pcl_livox_legacy;
#endif
#include <atomic>
#include <filesystem>
#include <std_msgs/msg/string.hpp>
#include "input_contract.hpp"
#include "frame_math.hpp"
bool correct_covariance=true;

const std::string g_world_frame = "map";

rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status;
inline void report_status(const std::string &value, bool force = false)
{
  // Called only by the odometry thread. Steady clock also works on a paused bag.
  static double last = -1e12;
  static std::string previous;
  double now = get_time_sec();
  if(!force && previous == value && now-last < 1.0) return;
  last = now; previous = value;
  if(pub_status && rclcpp::ok()) {
    std_msgs::msg::String out; out.data = value; pub_status->publish(out);
  }
}

inline bool wanted(const PubCloud &pub)
{
  return rclcpp::ok() && pub && pub->get_subscription_count() > 0;
}
template <typename T>
void pub_pl_func(T &pl, PubCloud &pub, double stamp = -1)
{
  // Guard against the shutdown window: worker threads may still call this
  // after the context is invalidated by a SIGINT/SIGTERM handler.
  if(!wanted(pub)) return;
  pl.height = 1; pl.width = pl.size();
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = g_world_frame;
  if(stamp >= 0) fromSec(output.header.stamp, stamp);
  else output.header.stamp = g_node->now();
  pub->publish(output);
}

// ROS2 replacement for ros::NodeHandle::param<T>(name, val, default).
// Nested YAML keys are addressed with '.' in ROS2, so "General/lid_topic"
// is translated to "General.lid_topic" before declaring/getting.
template<typename T>
void get_param(const rclcpp::Node::SharedPtr &n, const std::string &name, T &val, const T &def)
{
  std::string key = name;
  std::replace(key.begin(), key.end(), '/', '.');
  if(!n->has_parameter(key))
    n->declare_parameter<T>(key, def);
  n->get_parameter(key, val);
}

#include "navigation.hpp"
#include "timings.hpp"
mutex mBuf;
Features feat;
deque<sensor_msgs::msg::Imu::SharedPtr> imu_buf;
struct LidarFrame { pcl::PointCloud<PointType>::Ptr cloud; double begin, end; };
deque<LidarFrame> pcl_buf;

double imu_last_time = -1;
int point_notime = 0;
double last_pcl_time = -1;


using ImuPtr = sensor_msgs::msg::Imu::SharedPtr;
double max_imu_gap_s = 0.02;
double max_scan_s = 0.11;
// Wall-clock diagnostics only: a paused bag must not manufacture motion.
double stream_timeout_s = 1.0;
std::string input_fault;
size_t backlog = 0;
void imu_handler(const sensor_msgs::msg::Imu::ConstSharedPtr &m)
{
  const auto &a=m->linear_acceleration, &w=m->angular_velocity;
  const double t = toSec(m->header.stamp);
  std::lock_guard<std::mutex> guard(mBuf);
  if(!input_fault.empty()) return;
  if(t < 0 || m->header.stamp.nanosec >= 1000000000u ||
     !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
     !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z))
    input_fault="invalid_imu";
  else if(t <= imu_last_time) input_fault="imu_time_regression";
  else if(imu_buf.size() >= 800) input_fault="imu_overflow";
  else { imu_last_time=t; imu_buf.push_back(std::make_shared<sensor_msgs::msg::Imu>(*m)); }
}

template<class T>
void pcl_handler(T &msg)
{
  review::StageTimer timer(review::Timings::Intake);
  pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
  const double start = feat.process(msg,*cloud);
  auto &points = cloud->points;
  points.erase(std::remove_if(points.begin(),points.end(),[](const PointType &p){
    return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
           !std::isfinite(p.curvature) || p.curvature < 0 || p.curvature > max_scan_s;
  }),points.end());
  cloud->width = points.size(); cloud->height=1;
  std::sort(points.begin(),points.end(),[](const PointType &a,const PointType &b){
    return a.curvature < b.curvature;
  });
  std::lock_guard<std::mutex> guard(mBuf);
  if(!input_fault.empty()) return;
  if(points.empty() || !std::isfinite(start) || start<0 || msg->header.stamp.nanosec>=1000000000u)
    input_fault="invalid_cloud";
  else if(start<=last_pcl_time) input_fault="lidar_time_regression";
  else if(pcl_buf.size()>=20) input_fault="lidar_overflow";
  else {
    const double end=feat.frame_end_time>=0 ? feat.frame_end_time : start+points.back().curvature;
    if(!std::isfinite(end) || (!point_notime && (!(end>start) || end-start>max_scan_s+1e-6))) input_fault="invalid_scan_end";
    else { last_pcl_time=start; pcl_buf.push_back({cloud,start,end}); }
  }
}

bool sync_packages(pcl::PointCloud<PointType>::Ptr &pl_ptr, deque<ImuPtr> &imus, IMUEKF &ekf)
{
  static double previous_end=-1;
  static double previous_sample=-1;
  static double last_log=-1e12;
  std::unique_lock<std::mutex> guard(mBuf);
  backlog=pcl_buf.size();
  auto fail=[&](std::string reason){
    input_fault=reason;
    guard.unlock();
    report_status("fault:"+reason+":restart_required");
    if(get_time_sec()-last_log>=2.0) {
      last_log=get_time_sec();
      RCLCPP_ERROR(g_node->get_logger(),"Input stopped (%s). Correct input and restart to initialize.",reason.c_str());
    }
    return false;
  };
  if(!input_fault.empty()) return fail(input_fault);
  static double cloud_wait=-1;
  if(pcl_buf.empty()) {
    const double now=get_time_sec();
    if(cloud_wait<0) cloud_wait=now;
    guard.unlock();
    if(now-cloud_wait>=stream_timeout_s) report_status("timeout:lidar");
    return false;
  }
  cloud_wait=-1;
  double begin=pcl_buf.front().begin, end=pcl_buf.front().end;
  static double prior=-1;
  if(point_notime) {
    if(prior<0) { prior=begin; pcl_buf.pop_front(); return false; }
    end=begin; begin=prior;
  }
  if(!(end>begin) || (previous_end>=0 && begin<previous_end-1e-6))
    return fail("scan_interval");
  if(imu_buf.empty() || imu_last_time<=end) {
    guard.unlock();
    static double first_wait=-1;
    static double pending=-1;
    if(pending!=end) { pending=end; first_wait=get_time_sec(); }
    const double waited=get_time_sec()-first_wait;
    if(waited>=stream_timeout_s) report_status("timeout:imu");
    else if(waited>0.2) report_status("waiting_for_imu");
    return false;
  }
  auto at=[](const ImuPtr &m){return toSec(m->header.stamp);};
  if(previous_end<0 && at(imu_buf.front())>begin) {
    if(at(imu_buf.front())-begin>1.0) return fail("clock_mismatch");
    pcl_buf.pop_front();
    guard.unlock(); report_status("waiting_for_left_boundary"); return false;
  }
  size_t count=0;
  while(count<imu_buf.size() && at(imu_buf[count])<=end) ++count;
  if(count==imu_buf.size()) return false;
  const auto result=review::coverage(begin,end,previous_end,previous_sample,count,
      [&](size_t i){return at(imu_buf[i]);},max_imu_gap_s);
  if(result!=review::Coverage::ready) return fail(review::reason(result));
  ekf.pcl_beg_time=begin; ekf.pcl_end_time=end;
  prior=end;
  previous_end=end; previous_sample=at(imu_buf[count-1]);
  pl_ptr=pcl_buf.front().cloud; pcl_buf.pop_front();
  // Keep the right bracket queued for the next scan, but expose its measurement
  // for interpolation of the current scan endpoint.
  ekf.right_imu=imu_buf[count];
  imus.assign(imu_buf.begin(),imu_buf.begin()+count);
  imu_buf.erase(imu_buf.begin(),imu_buf.begin()+count);
  return true;
}

double dept_err, beam_err;
void calcBodyVar(const Eigen::Vector3d &pb, const float range_inc, const float degree_inc, Eigen::Matrix3d &var)
{
  const double r2 = pb.squaredNorm();
  // A zero ray has no defined direction. Mark invalid; callers reject it.
  if (!pb.allFinite() || !std::isfinite(r2) || !(r2 > 0))
  {
    var.setConstant(std::numeric_limits<double>::quiet_NaN());
    return;
  }
  const Eigen::Vector3d u = pb / std::sqrt(r2);
  const Eigen::Matrix3d uu = u * u.transpose();
  const double s = std::sin(DEG2RAD(degree_inc));
  const double range_var = range_inc * range_inc;
  var = range_var * uu + (r2 * s * s) * (Eigen::Matrix3d::Identity() - uu);
};

// Compute the variance of the each point
void var_init(IMUST &ext, pcl::PointCloud<PointType> &pl_cur, PVecPtr pptr, double dept_err, double beam_err)
{
  int plsize = pl_cur.size();
  pptr->clear();
  pptr->resize(plsize);
  for(int i=0; i<plsize; i++)
  {
    PointType &ap = pl_cur[i];
    pointVar &pv = pptr->at(i);
    pv.pnt << ap.x, ap.y, ap.z;
    calcBodyVar(pv.pnt, dept_err, beam_err, pv.var);
    if(sensor_gate::enabled) pv.sensor.value=(ext.R*pv.pnt).cast<float>();
    pv.pnt = ext.R * pv.pnt + ext.p;
    pv.var = ext.R * pv.var * ext.R.transpose();
  }
  pptr->erase(std::remove_if(pptr->begin(), pptr->end(), [](const pointVar &pv) {
    return !pv.pnt.allFinite() || !pv.var.allFinite();
  }), pptr->end());
}

void pvec_update(PVecPtr pptr, IMUST &x_curr, PLV(3) &pwld)
{
  // Also covers the separately deskewed rays in Initialization::motion_init.
  pptr->erase(std::remove_if(pptr->begin(), pptr->end(), [](const pointVar &pv) {
    return !pv.pnt.allFinite() || !pv.var.allFinite();
  }), pptr->end());
  Eigen::Matrix3d rot_var = x_curr.cov.block<3, 3>(0, 0);
  Eigen::Matrix3d tsl_var = x_curr.cov.block<3, 3>(3, 3);

  for(pointVar &pv: *pptr)
  {
    Eigen::Matrix3d phat = hat(pv.pnt);
    pv.var = correct_covariance ? review::point_covariance(x_curr.R,pv.var,phat,x_curr.cov.block<6,6>(0,0))
              : Eigen::Matrix3d(x_curr.R * pv.var * x_curr.R.transpose() + phat * rot_var * phat.transpose() + tsl_var);
    pwld.push_back(x_curr.R * pv.pnt + x_curr.p);
  }
}

// Read the alidarstate.txt
void read_lidarstate(string filename, vector<ScanPose*> &bl_tem)
{
  ifstream file(filename);
  if(!file.is_open())
  {
    printf("Error: %s not found\n", filename.c_str());
    throw std::runtime_error("Cannot open saved pose file");
  }

  string lineStr;
  vector<double> nums;
  while(getline(file, lineStr))
  {
    nums.clear();
    stringstream ss(lineStr);
    double value;
    while(ss >> value) nums.push_back(value);
    if(!ss.eof()) throw std::runtime_error("Invalid numeric pose record");
    if(nums.empty()) continue;
    if((nums.size()!=8 && nums.size()!=20 && nums.size()!=26) ||
       !std::all_of(nums.begin(),nums.end(),[](double v){return std::isfinite(v);}))
      throw std::runtime_error("Invalid pose record size or numeric value");
    IMUST xx;
    xx.t = nums[0];
    xx.p << nums[1], nums[2], nums[3];
    Eigen::Quaterniond q(nums[7], nums[4], nums[5], nums[6]);
    if(std::abs(q.norm()-1.0)>1e-4) throw std::runtime_error("Invalid saved pose quaternion");
    xx.R = q.normalized().matrix();
    if(!bl_tem.empty() && !(xx.t>bl_tem.back()->x.t)) throw std::runtime_error("Nonmonotonic saved pose time");

    if(nums.size() >= 20)
    {
      xx.v << nums[8], nums[9], nums[10];
      xx.bg << nums[11], nums[12], nums[13];
      xx.ba << nums[14], nums[15], nums[16];
      xx.g << nums[17], nums[18], nums[19];
    }

    ScanPose* blp = new ScanPose(xx, nullptr);
    bl_tem.push_back(blp);

    if(nums.size() >= 26)
      for(int i=0; i<6; i++)
        blp->v6[i] = nums[i + 20];
  }
  // Do not interpret an absent/zero graph variance as an exact constraint.
  for(size_t i=0;i+1<bl_tem.size();++i)
    if(!bl_tem[i]->v6.allFinite() || (bl_tem[i]->v6.array()<=0).any())
      throw std::runtime_error("Saved pose graph weights missing or invalid");
}

double get_memory()
{
  ifstream infile("/proc/self/status");
  double mem = -1;
  string lineStr, str;
  while(getline(infile, lineStr))
  {
    stringstream ss(lineStr);
    bool is_find = false;
    while(ss >> str)
    {
      if(str == "VmRSS:")
      {
        is_find = true; continue;
      }

      if(is_find) mem = stod(str);
      break;
    }
    if(is_find) break;
  }
  return mem / (1048576);
}

void icp_check(pcl::PointCloud<PointType> &pl_src, pcl::PointCloud<PointType> &pl_tar, PubCloud &pub_src, PubCloud &pub_tar, pair<Eigen::Vector3d, Eigen::Matrix3d> &loop_transform, IMUST &xx)
{
  pcl::PointCloud<PointType> pl1, pl2;
  for(PointType ap: pl_src.points)
  {
    Eigen::Vector3d v(ap.x, ap.y, ap.z);
    v = loop_transform.second * v + loop_transform.first;
    v = xx.R * v + xx.p;
    ap.x = v[0]; ap.y = v[1]; ap.z = v[2];
    pl1.push_back(ap);
  }
  for(PointType ap: pl_tar.points)
  {
    Eigen::Vector3d v(ap.x, ap.y, ap.z);
    v = xx.R * v + xx.p;
    ap.x = v[0]; ap.y = v[1]; ap.z = v[2];
    pl2.push_back(ap);
  }
  pub_pl_func(pl1, pub_src); pub_pl_func(pl2, pub_tar);
}
