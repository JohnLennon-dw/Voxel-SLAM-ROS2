#include "feature_point.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

static void require(bool ok,const char *msg) {
  if(!ok) throw std::runtime_error(msg);
}
static bool close(double a,double b){return std::abs(a-b)<2e-6;}

template<class M>
void test_custom() {
  Features feat; feat.lidar_type=LIVOX;feat.point_filter_num=2;feat.blind=0.25;
  auto msg=std::make_shared<M>();
  msg->header.stamp.sec=1000;msg->timebase=1000000000000ULL;msg->point_num=4;
  msg->points.resize(4);
  const uint32_t offsets[]={0,30000000,60000000,99000000};
  for(int i=0;i<4;i++){auto &p=msg->points[i];p.x=1.0f;p.offset_time=offsets[i];p.reflectivity=20;}
  typename M::ConstSharedPtr in=msg;
  pcl::PointCloud<PointType> cloud;
  require(close(feat.process(in,cloud),1000.0),"custom start");
  require(cloud.size()==2 && close(cloud.back().curvature,0.06),"custom subsampling");
  require(close(feat.frame_end_time,1000.099),"raw end before subsampling");
  cloud.clear();msg->header.stamp.nanosec=98500000;msg->timebase+=98500000;
  require(close(feat.process(in,cloud),1000.099),"overlap clipping");
  require(cloud.size()==1 && close(cloud.front().curvature,0.0595),"overlap relative time");
  cloud.clear();msg->header.stamp.nanosec=200000000;msg->timebase=1000200003000ULL;
  require(feat.process(in,cloud)<0 && cloud.empty(),"reject clock mismatch");
}

void test_pc2(const std::string &format,uint8_t type) {
  using M=sensor_msgs::msg::PointCloud2;
  using F=sensor_msgs::msg::PointField;
  Features feat;feat.lidar_type=LIVOX_PC2;feat.point_filter_num=2;feat.blind=0.25;
  feat.pc2_time_format=format;feat.pc2_time_field="t";
  auto msg=std::make_shared<M>();msg->header.stamp.sec=1000;
  msg->width=4;msg->height=1;msg->point_step=32;msg->row_step=128;msg->data.resize(128);
  auto field=[&](const char *name,uint32_t offset,uint8_t dt){
    F f;f.name=name;f.offset=offset;f.datatype=dt;f.count=1;msg->fields.push_back(f);
  };
  field("x",0,F::FLOAT32);field("y",4,F::FLOAT32);field("z",8,F::FLOAT32);
  field("intensity",12,F::FLOAT32);field("t",20,type);
  const uint32_t offsets[]={0,30000000,60000000,99000000};
  for(int i=0;i<4;++i){
    auto *p=msg->data.data()+i*32;
    float x=1.0f;std::memcpy(p,&x,4);std::memcpy(p+12,&x,4);
    if(type==F::UINT32)std::memcpy(p+20,&offsets[i],4);
    else if(type==F::FLOAT32){float t=offsets[i]*1e-9f;std::memcpy(p+20,&t,4);}
    else {
      double t=offsets[i];
      if(format=="absolute_ns")t+=1e12;
      else if(format=="absolute_s")t=1000.0+t*1e-9;
      else if(format=="relative_s")t*=1e-9;
      std::memcpy(p+20,&t,8);
    }
  }
  M::ConstSharedPtr in=msg;pcl::PointCloud<PointType> cloud;
  require(close(feat.process(in,cloud),1000.0),"PC2 start");
  require(cloud.size()==2 && close(cloud.back().curvature,0.06),"PC2 point time");
  require(close(feat.frame_end_time,1000.099),"PC2 raw end");
  cloud.clear();msg->fields.pop_back();
  require(feat.process(in,cloud)<0,"missing time field");
}
int main(){
  using F=sensor_msgs::msg::PointField;
  test_custom<livox_ros_driver2::msg::CustomMsg>();
#ifdef VOXELSLAM_WITH_LEGACY_LIVOX
  test_custom<livox_interfaces::msg::CustomMsg>();
#endif
  test_pc2("absolute_ns",F::FLOAT64);test_pc2("absolute_s",F::FLOAT64);
  test_pc2("relative_ns",F::UINT32);test_pc2("relative_ns",F::FLOAT64);
  test_pc2("relative_s",F::FLOAT32);test_pc2("relative_s",F::FLOAT64);
  std::cout<<"Livox input regression checks passed\n";
}
