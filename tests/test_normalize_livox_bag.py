#!/usr/bin/env python3
import importlib.util
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

path=Path(__file__).resolve().parents[1]/"scripts"/"normalize_livox_bag.py"
spec=importlib.util.spec_from_file_location("normalizer",path)
normalizer=importlib.util.module_from_spec(spec)
spec.loader.exec_module(normalizer)

def cloud():
    return NS(header=NS(stamp=NS(sec=1000,nanosec=42)),timebase=1000000000042,
              point_num=3,points=[NS(offset_time=t) for t in (0,50000000,99000000)])

class ValidationTests(unittest.TestCase):
    def test_good(self):
        self.assertEqual(normalizer.validate_cloud(cloud(),1000,110000000),(1000000000042,99000000))
    def test_tolerance(self):
        m=cloud();m.timebase+=999
        normalizer.validate_cloud(m,1000,110000000)
        m.timebase+=2
        with self.assertRaises(ValueError):normalizer.validate_cloud(m,1000,110000000)
    def test_bad_count(self):
        m=cloud();m.point_num+=1
        with self.assertRaises(ValueError):normalizer.validate_cloud(m,1000,110000000)
    def test_bad_duration(self):
        m=cloud();m.points[-1].offset_time=150000000
        with self.assertRaises(ValueError):normalizer.validate_cloud(m,1000,110000000)
    def test_bad_stamp(self):
        m=cloud();m.header.stamp.nanosec=1000000000
        with self.assertRaises(ValueError):normalizer.validate_cloud(m,1000,110000000)
if __name__=="__main__":unittest.main()
