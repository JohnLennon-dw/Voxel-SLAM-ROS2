#pragma once
#include "profile3.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iomanip>
#include <mutex>
#include <numeric>
#include <sstream>
#include <vector>
namespace review {
struct Timings {
  enum Stage { Sync, Intake, Imu, Preprocess, Lio, Map, LocalBA, Loop, HBA, Frame, Backlog, Count };
  bool enabled=false;
  double interval=5.0, since=0;
  size_t frames=0;
  std::mutex mutex;
  std::array<std::deque<double>,Count> data;
  void add(Stage stage,double value) {
    if(!enabled) return;
    std::lock_guard<std::mutex> lock(mutex);
    profile3::stage(int(stage),value);
    auto &q=data[stage];
    if(q.size()==256) q.pop_front();
    q.push_back(value);
    if(stage==Frame) ++frames;
  }
  void elapsed(Stage stage,double begin) {
    if(enabled) add(stage,1000*(get_time_sec()-begin));
  }
  static std::string summary(const std::deque<double> &q) {
    if(q.empty()) return "-";
    std::vector<double> x(q.begin(),q.end()); std::sort(x.begin(),x.end());
    std::ostringstream s;
    s<<std::fixed<<std::setprecision(3)<<std::accumulate(x.begin(),x.end(),0.0)/x.size()
     <<"/"<<x[size_t(std::ceil(0.95*x.size()))-1]<<"/"<<x[size_t(std::ceil(0.99*x.size()))-1]<<"/"<<x.back();
    return s.str();
  }
  std::string report(bool force=false) {
    if(!enabled) return {};
    const double now=get_time_sec();
    if(!force && now-since<interval) return {};
    std::array<std::deque<double>,Count> copy;
    std::ostringstream s;
    {
      std::lock_guard<std::mutex> lock(mutex);
      copy=data;
      s<<"fps="<<(now>since ? frames/(now-since) : 0.0);
      frames=0; since=now;
    }
    const char *name[]={"sync","intake","imu","preprocess","lio","map","local_ba","loop","hba","frame","queued_scans"};
    s<<" mean/p95/p99/max (ms, queue in scans)";
    for(int i=0;i<Count;++i) if(!copy[i].empty()) s<<" "<<name[i]<<"="<<summary(copy[i]);
    return s.str();
  }
};
inline Timings perf;
struct StageTimer {
  Timings::Stage stage;
  double begin;
  explicit StageTimer(Timings::Stage s):stage(s),begin(perf.enabled?get_time_sec():0){}
  ~StageTimer(){perf.elapsed(stage,begin);}
};
} // namespace review
