#include "../VoxelSLAM/src/gis_geometry.hpp"
#include "../VoxelSLAM/src/frame_math.hpp"
#include <cassert>
#include <iostream>
int main() {
  using namespace gis;
  Mat6 H=Mat6::Zero(); Vec6 b=Vec6::Ones();
  // Ideal axial cylinder: rotation z and translation z are null.
  H.diagonal()<<400,300,0,100,100,0;
  auto s=analyze(H,b,100,2,1e-3,1e-9,true);
  assert(s.valid && s.rank==4);
  assert(std::abs(b[2])<1e-12 && std::abs(b[5])<1e-12);
  assert(H.row(2).norm()<1e-12 && H.row(5).norm()<1e-12);
  assert(std::abs(H(0,0)-400)<1e-10);
  assert(std::abs(sagitta(0.5,0.1)-(0.5-std::sqrt(0.25-0.0025)))<1e-12);
  SurfaceSettings settings; settings.enabled=true;settings.radius_m=0.5;
  assert(refine_plane(0.25,0,100,0,2,settings));
  assert(!refine_plane(0.25,0,100,2,2,settings));
  assert(!refine_plane(0.25,0,10,0,2,settings));
  Eigen::Matrix3d R=Eigen::AngleAxisd(0.7,Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Matrix3d skew; skew<<0,-3,2,3,0,-1,-2,1,0;
  Mat6 A=Mat6::Random(), P=A*A.transpose();
  Eigen::Matrix<double,3,6> J;J.leftCols<3>()=-R*skew;J.rightCols<3>().setIdentity();
  Eigen::Matrix3d Q=Eigen::Matrix3d::Identity()*0.001;
  auto cov=review::point_covariance(R,Q,skew,P);
  assert(cov.isApprox(R*Q*R.transpose()+J*P*J.transpose(),1e-12));
  std::cout<<"GIS and covariance checks passed\n";
}
