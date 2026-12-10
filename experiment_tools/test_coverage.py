import unittest
from result_coverage import coverage

class CoverageTest(unittest.TestCase):
    def test_normal_and_reset(self):
        m=dict(map_fragment_count=288,resets=0,slam_exit=0,bag_exit=0,
               raw_last_scan_observed=True,global_optimization_completed=True,
               online=dict(matched_scan_range=[12,299],finite=True,increasing=True,unmatched_count=0),
               global_=dict())
        m["global"]=dict(count=288,matched_scan_range=[0,287],unmatched_count=0,increasing=True,
                         finite=True,missing_scan_ranges_zero_based_inclusive=[[288,299]])
        # 12 missing tail scans exceeds a 10-scan limit.
        self.assertEqual(coverage(m,dict(scan_count=288,status="reconstructed"),10)["full_run_integrity"],"FAIL")
        m["global"]["matched_scan_range"]=[3,290]
        m["global"]["missing_scan_ranges_zero_based_inclusive"]=[[291,299]]
        self.assertEqual(coverage(m,dict(scan_count=288,status="reconstructed"),10)["full_run_integrity"],"PASS")
        m["online"]["missing_scan_ranges_zero_based_inclusive"]=[[50,51]]
        self.assertEqual(coverage(m,dict(scan_count=288,status="reconstructed"),10)["full_run_integrity"],"FAIL")
        m["online"]["missing_scan_ranges_zero_based_inclusive"]=[]
        m.update(resets=5,map_fragment_count=238)
        x=coverage(m,dict(scan_count=21,status="reconstructed"),10)
        self.assertAlmostEqual(x["saved_fragment_association_ratio"],21/238)
        self.assertEqual(x["full_run_integrity"],"FAIL")
        m.update(resets=0,map_fragment_count=288,slam_exit=1)
        self.assertEqual(coverage(m,dict(scan_count=288,status="reconstructed"),10)["full_run_integrity"],"FAIL")
if __name__=="__main__":
    unittest.main()
