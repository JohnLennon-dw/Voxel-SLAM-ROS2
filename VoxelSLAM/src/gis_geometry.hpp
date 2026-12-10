#pragma once
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>

namespace gis {
using Mat6=Eigen::Matrix<double,6,6>;
using Vec6=Eigen::Matrix<double,6,1>;
struct Spectrum {
  Vec6 eigenvalues=Vec6::Zero(); // normalized per-match information
  Mat6 directions=Mat6::Identity(); // normalized pose coordinates
  int rank=0;
  bool valid=false;
};

// delta_x = D delta_z, delta_z=[L*dtheta, dp], so both blocks have metre units.
// This is a local lidar measurement information analysis, not full-system
// nonlinear observability. Divide by match count only for thresholding.
inline Spectrum analyze(Mat6 &H,Vec6 &b,int matches,double length,
                        double relative,double absolute,bool project) {
  Spectrum out;
  if(matches<=0 || !H.allFinite() || !b.allFinite() || !(length>0)) return out;
  Mat6 D=Mat6::Identity(), invD=Mat6::Identity();
  D.topLeftCorner<3,3>()/=length;
  invD.topLeftCorner<3,3>()*=length;
  const Mat6 A=D.transpose()*((H+H.transpose()).eval()*0.5)*D;
  Eigen::SelfAdjointEigenSolver<Mat6> es(A);
  if(es.info()!=Eigen::Success || !es.eigenvalues().allFinite()) return out;
  const Vec6 raw=es.eigenvalues();
  if(raw.minCoeff() < -1e-8*std::max(1.0,raw.cwiseAbs().maxCoeff())) return out;
  out.eigenvalues=raw.cwiseMax(0.0)/double(matches);
  out.directions=es.eigenvectors();
  const double threshold=std::max(absolute,relative*out.eigenvalues.maxCoeff());
  Vec6 mask=Vec6::Zero();
  for(int i=0;i<6;++i)
    if(out.eigenvalues[i]>threshold) { mask[i]=1; ++out.rank; }
  out.valid=true;
  if(project) {
    // Keep information and score in the same eigenspace. IMU prior untouched.
    const Mat6 P=out.directions*mask.asDiagonal()*out.directions.transpose();
    const Vec6 retained=raw.cwiseMax(0.0).cwiseProduct(mask);
    H=invD.transpose()*out.directions*retained.asDiagonal()*out.directions.transpose()*invD;
    H=(H+H.transpose()).eval()*0.5;
    b=invD.transpose()*P*D.transpose()*b;
  }
  return out;
}

inline double sagitta(double radius,double chord) {
  if(!(radius>0) || !(chord>=0)) return 0;
  const double half=std::min(radius,chord*0.5);
  return half*half/(radius+std::sqrt(std::max(0.0,radius*radius-half*half)));
}

struct SurfaceSettings {
  bool enabled=false;
  double radius_m=0; // zero disables nominal cylindrical prior
  double max_sagitta_m=0.005;
  double max_rms_m=0.02;
  int min_support=40;
};
inline SurfaceSettings surface;
inline std::atomic<unsigned long> rms_splits{0}, sagitta_splits{0};
inline std::atomic<unsigned long> depth_limits{0}, support_limits{0};

// Extra subdivision only when there is sufficient support and unused depth.
// The diagonal is a conservative chord proxy, not a measured circumferential
// extent. The PCA residual includes sensor noise. At depth/support limits
// the original plane rule wins; this is not a guaranteed curvature bound.
inline bool refine_plane(double voxel_side,double lambda_min,int points,
                         int layer,int max_layer,const SurfaceSettings &s) {
  if(!s.enabled || layer>=max_layer || points<s.min_support) return false;
  const double rms=std::sqrt(std::max(0.0,lambda_min));
  return rms>s.max_rms_m || (s.radius_m>0 &&
      sagitta(s.radius_m,std::sqrt(3.0)*voxel_side)>s.max_sagitta_m);
}
} // namespace gis
