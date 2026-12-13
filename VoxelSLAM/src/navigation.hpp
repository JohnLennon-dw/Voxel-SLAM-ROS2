#pragma once
#include <tf2_ros/static_transform_broadcaster.h>
#include <nav_msgs/msg/path.hpp>
#include "frame_math.hpp"

// Included after the ROS publishers and get_param declarations in voxelslam.hpp.
struct Navigation {
  using Pose=review::Pose;
  using Path=nav_msgs::msg::Path;
  using TF=geometry_msgs::msg::TransformStamped;
  using Odom=nav_msgs::msg::Odometry;
  using PoseMsg=geometry_msgs::msg::PoseStamped;
  Pose map_odom=Pose::Identity(),imu_body=Pose::Identity();
  std::string child="imu_link";
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> fixed;
  rclcpp::Publisher<Odom>::SharedPtr corrected;
  rclcpp::Publisher<PoseMsg>::SharedPtr pose_map_pub,pose_odom_pub;
  rclcpp::Publisher<Path>::SharedPtr map_pub,odom_pub;
  Path map_path,odom_path;
  int cap=300,stride=5,tick=0;
  double hz=1,last=-1e12;
  bool global_map=false,scan=true,increment=true,debug=false;
  static TF transform(const std::string &parent,const std::string &body,const Pose &T,
                      const builtin_interfaces::msg::Time &stamp) {
    TF f; f.header.stamp=stamp; f.header.frame_id=parent; f.child_frame_id=body;
    auto &v=f.transform.translation; v.x=T.translation().x(); v.y=T.translation().y(); v.z=T.translation().z();
    auto &r=f.transform.rotation; Eigen::Quaterniond q(T.linear()); q.normalize();
    r.x=q.x(); r.y=q.y(); r.z=q.z(); r.w=q.w(); return f;
  }
  void configure(const rclcpp::Node::SharedPtr &n,const IMUST &extrinsic) {
    bool use_base=false,static_tf=false,show_map=false,show_odom=false;
    get_param<bool>(n,"Output/use_base_link",use_base,false);
    get_param<bool>(n,"Output/static_tf",static_tf,false);
    get_param<bool>(n,"Output/path_map",show_map,false);
    get_param<bool>(n,"Output/path_odom",show_odom,false);
    get_param<int>(n,"Output/path_limit",cap,300);
    get_param<int>(n,"Output/path_stride",stride,5);
    get_param<double>(n,"Output/path_hz",hz,1.0);
    get_param<bool>(n,"Output/global_map",global_map,false);
    get_param<bool>(n,"Output/scan",scan,true);
    get_param<bool>(n,"Output/increment",increment,true);
    get_param<bool>(n,"Output/debug",debug,false);
    if(cap<1 || stride<1 || !(hz>0) || !std::isfinite(hz)) throw std::invalid_argument("Invalid path limits");
    if(use_base) {
      std::vector<double> R,t;
      get_param<std::vector<double>>(n,"Output/imu_from_base_R",R,{});
      get_param<std::vector<double>>(n,"Output/imu_from_base_t",t,{});
      if(R.size()!=9 || t.size()!=3) throw std::invalid_argument("Measured T_imu_base required");
      imu_body.linear()=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(R.data());
      imu_body.translation()=Eigen::Map<const Eigen::Vector3d>(t.data());
      if(!review::rigid(imu_body.linear()) || !imu_body.translation().allFinite())
        throw std::invalid_argument("Invalid T_imu_base");
      child="base_link";
    }
    if(static_tf) {
      fixed=std::make_shared<tf2_ros::StaticTransformBroadcaster>(n);
      builtin_interfaces::msg::Time stamp=n->now();
      std::vector<TF> frames;
      if(use_base) frames.push_back(transform(child,"imu_link",imu_body.inverse(),stamp));
      frames.push_back(transform("imu_link","livox_frame",review::pose(extrinsic.R,extrinsic.p),stamp));
      fixed->sendTransform(frames);
    }
    corrected=n->create_publisher<Odom>("/Odometry_Corrected",10);
    pose_map_pub=n->create_publisher<PoseMsg>("/slam/pose_map",10);
    pose_odom_pub=n->create_publisher<PoseMsg>("/slam/pose_odom",10);
    if(show_map) map_pub=n->create_publisher<Path>("/slam_path_corrected",1);
    if(show_odom) odom_pub=n->create_publisher<Path>("/slam_path_continuous",1);
  }
  void reset() {
    map_odom.setIdentity(); map_path.poses.clear(); odom_path.poses.clear(); tick=0; last=-1e12;
  }
  void closure(const IMUST &dx) {
    map_odom=review::pose(dx.R,dx.p)*map_odom;
    // PGO changes history non-rigidly. Begin a new corrected visualization segment.
    map_path.poses.clear();
  }
  // Compatibility Odometry topics carry pose only. Twist and covariances
  // have no validated estimate here; use the explicit PoseStamped topics.
  static Odom message(const TF &tf) {
    Odom m; m.header=tf.header; m.child_frame_id=tf.child_frame_id;
    auto &p=m.pose.pose.position; const auto &v=tf.transform.translation;
    p.x=v.x; p.y=v.y; p.z=v.z; m.pose.pose.orientation=tf.transform.rotation; return m;
  }
  void append(Path &path,const rclcpp::Publisher<Path>::SharedPtr &pub,const Odom &m,bool send) {
    if(!pub || !pub->get_subscription_count()) { path.poses.clear(); return; }
    geometry_msgs::msg::PoseStamped ps; ps.header=m.header; ps.pose=m.pose.pose;
    path.header=m.header;
    if(path.poses.size()>=size_t(cap)) path.poses.erase(path.poses.begin());
    path.poses.push_back(ps); if(send) pub->publish(path);
  }
  void publish(const IMUST &x) {
    if(!rclcpp::ok()) return;
    builtin_interfaces::msg::Time stamp; fromSec(stamp,x.t);
    Pose mi=review::pose(x.R,x.p);
    TF mo=transform("map","odom",map_odom,stamp);
    TF ob=transform("odom",child,review::local_pose(map_odom,mi,imu_body),stamp);
    g_tf_br->sendTransform(std::vector<TF>{mo,ob});
    const auto local=message(ob);
    const auto global=message(transform("map",child,mi*imu_body,stamp));
    pub_odom->publish(local); corrected->publish(global);
    if(jump::trace.active) jump::trace.emit("publish",stamp.sec,stamp.nanosec,
        map_odom.matrix(),review::local_pose(map_odom,mi,imu_body).matrix(),(mi*imu_body).matrix());
    auto publish_pose=[](const rclcpp::Publisher<PoseMsg>::SharedPtr &pub,const Odom &m){
      if(!pub || pub->get_subscription_count()==0) return;
      PoseMsg out; out.header=m.header; out.pose=m.pose.pose; pub->publish(out);
    };
    publish_pose(pose_odom_pub,local); publish_pose(pose_map_pub,global);
    if((map_pub || odom_pub) && ++tick>=stride) {
      tick=0; bool send=x.t-last>=1.0/hz;
      if(send) last=x.t;
      append(map_path,map_pub,global,send); append(odom_path,odom_pub,local,send);
    }
  }
};
inline Navigation navigation;
