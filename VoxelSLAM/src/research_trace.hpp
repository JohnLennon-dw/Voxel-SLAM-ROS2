#pragma once
#include "tools.hpp"
#include <cstdio>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <vector>
#include <string>
// All writes are from the odometry thread. Each stage holds column-major doubles.
namespace jump {
struct Trace {
  FILE *out=nullptr;
  bool active=false, common=false;
  int first=160,last=299,scan=-1,session=0,it=-1;
  int64_t ns=0;
  std::string dataset,path;
  std::vector<double> buf,points,r,w;
  ~Trace(){ if(out) std::fclose(out); }
  void start() {
    if(!active) return;
    if(dataset.empty() || first<0 || last<first || !(out=std::fopen(path.c_str(),"wbx")))
      throw std::runtime_error("invalid/existing trace file");
    buf.reserve(1200); points.reserve(90000); r.reserve(6000); w.reserve(6000);
    std::fprintf(out,"JUMP1 %s\n",dataset.c_str());
  }
  void append(double x){buf.push_back(x);}
  template<class D> void append(const Eigen::MatrixBase<D>& x) {
    for(int j=0;j<x.cols();++j) for(int i=0;i<x.rows();++i) buf.push_back(x(i,j));
  }
  void write(const char* tag,const std::vector<double>& data) {
    if(std::fprintf(out,"%d %d %lld %d %s %zu\n",session,scan,(long long)ns,it,tag,data.size())<0 ||
       std::fwrite(data.data(),sizeof(double),data.size(),out)!=data.size())
      throw std::runtime_error("diagnostic write failed");
  }
  template<class... T> void emit(const char* tag,const T&... x) {
    if(!active) return;
    buf.clear(); (append(x),...); write(tag,buf);
  }
  void state(const char *tag,const IMUST& x){
    emit(tag,x.R,x.p,x.v,x.bg,x.ba,x.g,x.cov);
  }
  void begin(double end) {
    ++scan; ns=std::llround(end*1e9);it=-1;
  }
  void match(int id,const double *c,double side,const Eigen::Vector3d& point,
             const Eigen::Vector3d& normal,const Eigen::Vector3d& center,double res,double weight) {
    r.push_back(res);w.push_back(weight);
    if(scan<first||scan>last) return;
    points.insert(points.end(),{double(id),c[0],c[1],c[2],side,point.x(),point.y(),point.z(),
      normal.x(),normal.y(),normal.z(),center.x(),center.y(),center.z(),res,weight});
  }
  void summary(const char *tag,std::vector<double>& v) {
    if(v.empty()) return;
    double a=0,b=0,mx=0;for(double x:v){a+=x;b+=x*x;mx=std::max(mx,std::abs(x));}
    std::sort(v.begin(),v.end());
    const size_t n=v.size();
    const double median=(v[n/2]+v[(n-1)/2])/2;
    for(auto &x:v)x=std::abs(x);
    const size_t k=std::ceil(.95*n)-1;
    std::nth_element(v.begin(),v.begin()+k,v.end());
    emit(tag,a/n,median,std::sqrt(b/n),v[k],mx);
    v.clear();
  }
  void summarize(){
    summary("residual",r);summary("weight",w);
    if(!points.empty()){write("points",points);points.clear();}
  }
};
inline Trace trace;
}
