#pragma once
#include <algorithm>
namespace gis {
// Operational grace budget, not an observability or accuracy guarantee.
// Count all scans since the last full-quality scan, including bad scans.
struct TrackingBudget {
  int since_full=0;
  bool allow_partial(bool full, bool eligible, int limit) {
    if(full) { since_full=0; return false; }
    if(since_full<=limit) ++since_full;
    return eligible && since_full<=limit;
  }
  void reset() { since_full=0; }
};
}
