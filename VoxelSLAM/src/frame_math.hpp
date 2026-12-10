#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>

namespace review {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Pose = Eigen::Isometry3d;

// Right SO(3) increment, world translation. No pose cross blocks assumed.
inline Mat point_covariance(const Mat &R,const Mat &point_cov,const Mat &skew_body,
                            const Mat &rotation_cov,const Mat &position_cov) {
  return R*(point_cov+skew_body*rotation_cov*skew_body.transpose())*R.transpose()+position_cov;
}
// Right rotation perturbation and world translation, including their cross blocks.
inline Mat point_covariance(const Mat &R,const Mat &point_cov,const Mat &skew_body,
                            const Eigen::Matrix<double,6,6> &pose_cov) {
  Eigen::Matrix<double,3,6> J;
  J.leftCols<3>()=-R*skew_body; J.rightCols<3>().setIdentity();
  Mat result=R*point_cov*R.transpose()+J*pose_cov*J.transpose();
  return (result+result.transpose()).eval()*0.5;
}
inline Pose pose(const Mat &R,const Vec &p) {
  Pose t=Pose::Identity(); t.linear()=R; t.translation()=p; return t;
}
inline Pose local_pose(const Pose &map_odom,const Pose &map_imu,const Pose &imu_body) {
  return map_odom.inverse()*map_imu*imu_body;
}
inline bool rigid(const Mat &R) {
  return R.allFinite() && (R.transpose()*R).isApprox(Mat::Identity(),1e-6)
         && std::abs(R.determinant()-1)<1e-6;
}
struct StaticLimits {
  double mean_rate=0.03, rate_std=0.02, gravity_error=0.30, accel_std=0.20;
  int samples=100;
};
struct StationaryWindow {
  std::size_t count=0;
  double last=-1, wa=0, ww=0;
  Vec accel=Vec::Zero(), gyro=Vec::Zero();
  bool valid=true;
  bool add(double time,const Vec &a,const Vec &w,double max_gap) {
    if(!valid || !std::isfinite(time) || time<0 || !a.allFinite() || !w.allFinite() ||
       (count && !(time>last && time-last<=max_gap))) return valid=false;
    ++count; last=time;
    const Vec da=a-accel, dw=w-gyro;
    accel+=da/double(count); gyro+=dw/double(count);
    wa+=da.dot(a-accel); ww+=dw.dot(w-gyro); return true;
  }
  bool accepts(bool confirmed,const StaticLimits &s,double gravity) const {
    return confirmed && valid && count>=2 && count>=std::size_t(s.samples) &&
      gyro.norm()<=s.mean_rate && std::abs(accel.norm()-gravity)<=s.gravity_error &&
      wa>=0 && ww>=0 && wa<=s.accel_std*s.accel_std*(count-1) &&
      ww<=s.rate_std*s.rate_std*(count-1);
  }
};
} // namespace review
