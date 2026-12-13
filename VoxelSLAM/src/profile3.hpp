#pragma once
#include <Eigen/Eigenvalues>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <string>

// Audit-only process, one bounded snapshot of the active sliding map.
namespace profile3 {
using Clock=std::chrono::steady_clock;
inline double us(Clock::time_point start) {
  return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
}
inline bool enabled=false;
inline std::ofstream stages,frames;
inline std::mutex guard;
struct Work {
  long eligible=0,extra=0,parent_n=0,child_n=0,children=0,low=0,incomplete=0;
  double gate_us=0,divide_us=0,parent_ss=0,child_ss=0;
  void merge(const Work &w) {
    eligible+=w.eligible;extra+=w.extra;parent_n+=w.parent_n;child_n+=w.child_n;
    children+=w.children;low+=w.low;incomplete+=w.incomplete;
    gate_us+=w.gate_us;divide_us+=w.divide_us;parent_ss+=w.parent_ss;child_ss+=w.child_ss;
  }
};
inline thread_local Work local;
inline Work total;
inline void finish_worker() {
  if(!enabled) return;
  std::lock_guard<std::mutex> lk(guard);total.merge(local);local=Work{};
}
struct Gate {
  Clock::time_point t;
  bool active;
  explicit Gate(bool online):active(online&&enabled) {if(active)t=Clock::now();}
  ~Gate(){if(active){++local.eligible;local.gate_us+=us(t);}}
};
template<class Node> inline void children(const Node &p) {
  ++local.extra;
  int n=0,used=0;double sum=0;
  for(auto *v:p.leaves) if(v && v->pcr_add.N>0) {
    int count=v->pcr_add.N;n+=count;++local.children;
    if(count<6) {++local.low;continue;}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(v->pcr_add.cov(),Eigen::EigenvaluesOnly);
    if(eig.info()==Eigen::Success) {
      sum+=count*std::max(0.,eig.eigenvalues()[0]);used+=count;
    }
  }
  if(n!=p.pcr_add.N) {++local.incomplete;return;}
  local.parent_n+=n;local.parent_ss+=n*std::max(0.,p.eig_value[0]);
  local.child_n+=used;local.child_ss+=sum;
}
using Key=std::array<long,4>;
using Normals=std::map<Key,Eigen::Vector3d>;
inline Normals previous;
inline void open(const std::string &prefix) {
  frames.open(prefix+".frames.csv");stages.open(prefix+".stages.csv");
  if(!frames || !stages) throw std::runtime_error("profile output");
  stages<<"stage,value\n"<<std::setprecision(12);
  frames<<"stamp,roots,active_roots,leaves,low,points,planes,supported,plane_ss,common,angle_sum,matches,residual_ss,iterations,match_us,recut_us,gate_calls,gate_us,extra,divide_us,children,child_low,incomplete,parent_n,child_n,parent_ss,child_ss,snapshot_us\n"<<std::setprecision(18);
  enabled=true;
}
inline void stage(int id,double v) {
  if(enabled)stages<<id<<','<<v<<'\n'; // inside Timings mutex
}
inline double residual_ss=0,match_us=0;
inline int iterations=0;
struct Snapshot {
  Normals current;
  long leaves=0,low=0,points=0,planes=0,supported=0,common=0;
  double plane_ss=0,angle_sum=0;
  template<class Node> void add(Node *p) {
    if(p->octo_state!=0) {for(auto *c:p->leaves)if(c)add(c);return;}
    int n=p->pcr_add.N;
    if(!p->isexist || !p->sw || n<=0) return;
    ++leaves;points+=n;
    if(n<6) {++low;return;}
    if(!p->plane.is_plane || !p->eig_value.allFinite())return;
    supported+=n;++planes;plane_ss+=n*std::max(0.,p->eig_value[0]);
    Key key={p->layer,0,0,0};
    for(int j=0;j<3;++j)key[j+1]=std::lround(1000*p->voxel_center[j]);
    const Eigen::Vector3d normal=p->eig_vector.col(0);
    current.emplace(key,normal);
    auto old=previous.find(key);
    if(old==previous.end())return;
    ++common;angle_sum+=std::acos(std::min(1.,std::abs(normal.dot(old->second))));
  }
};
template<class Map> inline void record(const Map &active,size_t roots,double stamp,int matches,double recut_us) {
  if(!enabled)return;
  auto start=Clock::now();
  Snapshot s;for(const auto &kv:active)s.add(kv.second);
  previous.swap(s.current);s.current.clear();
  const Work &w=total;
  frames<<stamp<<','<<roots<<','<<active.size()<<','<<s.leaves<<','<<s.low<<','<<s.points
        <<','<<s.planes<<','<<s.supported<<','<<s.plane_ss<<','<<s.common<<','<<s.angle_sum
        <<','<<matches<<','<<residual_ss<<','<<iterations<<','<<match_us<<','<<recut_us
        <<','<<w.eligible<<','<<w.gate_us<<','<<w.extra<<','<<w.divide_us<<','<<w.children
        <<','<<w.low<<','<<w.incomplete<<','<<w.parent_n<<','<<w.child_n<<','<<w.parent_ss
        <<','<<w.child_ss<<','<<us(start)<<'\n';
  total=Work{};
}
}
