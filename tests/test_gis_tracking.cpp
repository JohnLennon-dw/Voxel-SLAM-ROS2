#include "../VoxelSLAM/src/gis_tracking.hpp"
#include <iostream>
#include <cstdlib>
#define CHECK(x) do { if(!(x)) { std::cerr << "Failed: " #x << '\n'; return EXIT_FAILURE; } } while(0)
int main() {
  gis::TrackingBudget b;
  CHECK(!b.allow_partial(true,true,3));
  CHECK(b.allow_partial(false,true,3));
  CHECK(!b.allow_partial(false,false,3));
  CHECK(b.allow_partial(false,true,3));
  CHECK(!b.allow_partial(false,true,3));
  CHECK(!b.allow_partial(false,true,3));
  CHECK(!b.allow_partial(true,true,3));
  CHECK(b.allow_partial(false,true,3));
  b.reset();
  CHECK(!b.allow_partial(false,true,0));
  std::cout << "tracking grace budget PASS\n";
}
