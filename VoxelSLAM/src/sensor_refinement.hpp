#pragma once
#include <Eigen/Core>
#include <atomic>
#include <fstream>
#include <cmath>
namespace sensor_gate {
inline bool enabled=false;
inline double radial2=0,angular2=0;
inline std::atomic<unsigned long> candidates{0}, missing{0}, kept{0};
inline std::ofstream log;
struct Ray {
  Eigen::Vector3f value=Eigen::Vector3f::Zero();
  void rotate(const Eigen::Matrix3d &R) {value=(R*value.cast<double>()).cast<float>();}
};
// Projection of the independent part only. A zero ray denotes unavailable provenance.
struct Sum {
  int n=0;
  double total=0;
  void add(const Ray &ray,const Eigen::Vector3d &normal) {
    const Eigen::Vector3d v=ray.value.cast<double>();
    const double d2=v.squaredNorm();
    if(!(d2>0) || !std::isfinite(d2)) return;
    const double a=normal.dot(v);
    total+=radial2*a*a/d2+angular2*std::max(0.,d2-a*a);
    ++n;
  }
  double correction() const {return n>0 ? (n-1.)*total/(double(n)*n) : 0.;}
  bool split(int expected,double eta,double threshold) const {
    ++candidates;
    if(expected!=n || !n || !std::isfinite(total)) {++missing;return true;}
    if(std::max(0.,eta-correction())>threshold*threshold) return true;
    ++kept;
    return false;
  }
};
}
