#include "ekf_imu.hpp"
#include "voxel_map.hpp"
int main(){
  using namespace sensor_gate;
  auto check=[](const char *name,bool ok){
    std::cout<<name<<","<<(ok?"PASS":"FAIL")<<std::endl;
    if(!ok) throw std::logic_error(name);
  };
  std::cout<<"test,status"<<std::endl;
  radial2=.0004;angular2=1e-6;enabled=true;
  Sum t;Ray a;
  Eigen::Vector3d normal=Eigen::Vector3d::UnitX();
  t.add(a,normal);
  check("unknown_fallback",!t.n && t.split(40,.0005,.02));
  a.value<<3,0,0;
  for(int i=0;i<40;i++)t.add(a,normal);
  check("radial39_40",std::abs(t.correction()-.00039)<1e-12);
  check("veto",!t.split(40,.0006,.02));
  check("curve",t.split(40,.001,.02));
  check("incomplete",t.split(41,.0006,.02));
  check("negative",!t.split(40,.000001,.02));
  Eigen::Matrix3d R=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  a.rotate(R);Sum b;b.add(a,normal);
  check("tangent",std::abs(b.total-9e-6)<1e-12);
  Sum d;d.add(a,R*normal);
  check("rotation",std::abs(d.total-.0004)<1e-12);
  min_point.setConstant(5);min_eigen_value=.0025;plane_eigen_value_thre.assign(4,.25);
  int mapping[1]={0};mp=mapping;
  vector<IMUST> states(1);states[0].R=R;
  OctoTree cell(0,1);cell.quater_length=.25;
  for(auto &x:cell.voxel_center)x=0;
  vector<SlideWindow*> pool;
  for(int i=0;i<40;i++){
    pointVar p;p.var.setIdentity();
    Eigen::Vector3d world((i%2?1:-1)*.024,(i%4<2?1:-1)*.3,(i%8<4?1:-1)*.35);
    p.sensor.value<<3,0,0;
    if(i<8){p.pnt=world;cell.push_fix(p);}
    else {p.pnt=R.transpose()*world;p.sensor.rotate(R.transpose());cell.push(0,p,world,pool);}
  }
  gis::surface.enabled=true;
  cell.recut(1,states,pool,true);
  check("online_noise",!cell.octo_state && cell.plane.is_plane);
  check("fixed_active",std::abs(cell.independent_noise(1,states).correction()-.00039)<1e-10);
  cell.point_fix.clear();
  check("missing_fixed",!cell.independent_noise(1,states).n);
  check("compact_ray",sizeof(Ray)==12);
  delete cell.sw;
}
