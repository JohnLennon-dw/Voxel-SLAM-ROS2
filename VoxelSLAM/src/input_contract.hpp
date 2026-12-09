#pragma once
#include <cmath>
#include <cstddef>
namespace review {
enum class Coverage {ready, insufficient, bounds, gap};
inline const char *reason(Coverage c) {
  switch(c) {
    case Coverage::insufficient: return "imu_count";
    case Coverage::bounds: return "imu_boundary";
    case Coverage::gap: return "imu_gap";
    default: return "ready";
  }
}
// at(count) is the first sample strictly after the scan. It stays queued.
// The previous raw sample is also held by IMUEKF::last_imu.
template<class Stamp>
Coverage coverage(double begin,double end,double prev_end,double prev_sample,
                  std::size_t count,Stamp at,double max_gap) {
  if(count<5) return Coverage::insufficient;
  double left=prev_end<0 ? at(0) : prev_sample;
  if(!(end>begin && left<=(prev_end<0 ? begin : prev_end) &&
       at(count-1)<=end && at(count)>end)) return Coverage::bounds;
  if(prev_end>=0 && (begin<prev_end-1e-6 || at(0)<=prev_end)) return Coverage::bounds;
  for(std::size_t i=prev_end<0 ? 1 : 0;i<=count;++i) {
    double t=at(i);
    if(!(t>left && t-left<=max_gap)) return Coverage::gap;
    left=t;
  }
  return Coverage::ready;
}
} // namespace review
