#include <algorithm>
#include <cassert>
#include <iostream>
#include <unordered_map>
#include <vector>

// Independent checks of container/partition/count rules. These do not
// execute Voxel-SLAM, PCL or Eigen, and are not a substitute for a ROS build.
int main() {
  std::unordered_map<int,int> master{{1,5}}, active;
  if(active.find(1)==active.end()) active[1]=master.at(1);
  assert(active.at(1)==5);
  int cases=0;
  for(int n=1;n<=5;++n) for(int configured=1;configured<=5;++configured){
    int workers=std::min(configured,n); double part=1.0*n/workers;
    std::vector<int> hits(n,0);
    for(int i=0;i<workers;++i) for(int j=int(part*i);j<int(part*(i+1));++j) ++hits.at(j);
    for(int h:hits) assert(h==1);
    ++cases;
  }
  int triples=0;
  for(int found=0;found<=20;++found){
    int k=0;
    for(int m=1;m<found-1;++m) for(int n=m+1;n<found;++n) ++k;
    assert(k==(found>=3?(found-1)*(found-2)/2:0));
    ++triples;
  }
  std::cout<<"PASS: same-container lookup, "<<cases<<" small workload partitions, "<<triples<<" returned-neighbor counts\n";
}
