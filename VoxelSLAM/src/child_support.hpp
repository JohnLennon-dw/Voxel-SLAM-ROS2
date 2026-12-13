#pragma once
#include <array>
#include <atomic>
#include <fstream>
#include <Eigen/Core>

namespace gis {
inline bool child_gate=false;
inline double child_rho=.9;
inline std::ofstream child_log;
inline std::atomic<unsigned long> considered{0}, unavailable{0}, vetoed{0}, children{0}, sparse{0};

inline int octant(const Eigen::Vector3d& p,const double *c) {
  return 4*(p.x()>c[0])+2*(p.y()>c[1])+(p.z()>c[2]);
}
struct Support {
  std::array<int,8> counts{};
  int total=0;
  void add(const Eigen::Vector3d& p,const double *c) {
    ++counts[octant(p,c)];
    ++total;
  }
  bool allow(int expected,int strict_min,double rho,bool enforce,bool log) const {
    int mass=0,nonempty=0,low=0;
    for(int n:counts) if(n) {
      ++nonempty;
      if(n>strict_min) mass+=n; else ++low;
    }
    bool complete=total==expected && expected>0;
    bool ok=complete && mass>=rho*expected;
    if(log) {
      ++considered;
      if(!complete) ++unavailable;
      if(enforce && !ok) ++vetoed;
      if(complete && (!enforce || ok)) {children+=nonempty;sparse+=low;}
    }
    return !enforce || ok;
  }
};
}
