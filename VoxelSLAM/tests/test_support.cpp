#include "ekf_imu.hpp"
#include "voxel_map.hpp"
#include <random>
int main(){
  auto check=[](const char *name,bool ok){
    std::cout<<name<<","<<(ok?"PASS":"FAIL")<<std::endl;
    if(!ok) throw std::logic_error(name);
  };
  std::cout<<"test,status"<<std::endl;
  gis::SurfaceSettings config;config.enabled=true;
  check("parent40",gis::refine_plane(1,.001,40,0,2,config));
  check("parent39",!gis::refine_plane(1,.001,39,0,2,config));
  check("max_layer",!gis::refine_plane(1,.001,40,2,2,config));
  config.enabled=false;
  check("disable",!gis::refine_plane(1,.001,40,0,2,config));
  double c[3]={0,0,0};
  gis::Support s;
  check("empty",!s.allow(0,5,.9,true,false));
  for(int i=0;i<40;i++) s.add(Eigen::Vector3d::Zero(),c);
  check("boundary_and_concentrated",s.counts[0]==40 && s.allow(40,5,.9,true,false));
  check("negative",gis::octant(Eigen::Vector3d(-1,-1,1),c)==1);
  check("missing",!s.allow(41,5,.9,true,false));
  check("off",s.allow(41,5,.9,false,false));
  s={};
  for(int i=0;i<8;i++)for(int j=0;j<5;j++)s.add(Eigen::Vector3d(i&4?1:-1,i&2?1:-1,i&1?1:-1),c);
  check("eight_five",!s.allow(40,5,.9,true,false));
  for(auto &n:s.counts)++n;
  s.total=48;
  check("eight_six",s.allow(48,5,1,true,false));
  min_point.setConstant(5);min_eigen_value=.0025;plane_eigen_value_thre.assign(4,.25);
  int mapping[2]={1,0};mp=mapping;
  vector<IMUST> states(2);states[0].p.x()=1;
  OctoTree cell(0,2);cell.quater_length=.25;
  for(auto &x:cell.voxel_center)x=0;
  Eigen::Vector3d line(0,0,.2),point(0,0,0),mix(.04,.06,.09);
  check("collinear",!cell.plane_judge(line));
  check("single",!cell.plane_judge(point));
  check("mixed_planes",!cell.plane_judge(mix));
  vector<SlideWindow*> pool;
  for(int i=0;i<40;i++){
    pointVar p;p.var.setIdentity();p.pnt=Eigen::Vector3d((i%2?1:-1)*.03,(i%4<2?1:-1)*.3,(i%8<4?1:-1)*.35);
    if(i<8)cell.push_fix(p);
    else {Eigen::Vector3d world=p.pnt;p.pnt-=states[0].p;cell.push(0,p,world,pool);}
  }
  auto pred=cell.predict_children(2,states);
  check("fixed_active_permuted",pred.total==40 && pred.counts[7]==5 && pred.counts[0]==5);
  gis::surface.enabled=gis::child_gate=true;
  cell.recut(2,states,pool,true);
  check("online_veto",!cell.octo_state && cell.plane.is_plane);
  cell.recut(2,states,pool);
  check("init_unchanged",cell.octo_state==1);
  bool same=true;
  for(int i=0;i<8;i++) same=same && cell.leaves[i] && cell.leaves[i]->pcr_add.N==pred.counts[i];
  check("actual_child_counts",same);
  for(auto &leaf:cell.leaves) {delete leaf->sw;delete leaf;}
  for(auto ptr:pool)delete ptr;
}
