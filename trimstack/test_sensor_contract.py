"""Check the allowed live data and the static design passed to Mission."""
from dataclasses import replace
import tempfile
import unittest
import numpy as np
from .job import ROOT, Inventory, read, save
from .policy import Sample
from .sensor_contract import validate, design_tree, public_job


class TestSensorContract(unittest.TestCase):
    def setUp(self):
        self.valid = Sample(1., np.zeros(43), np.zeros(43), np.zeros(3), np.zeros(3))

    def test_spurious_inputs(self):
        class Spoof(Sample):
            part_pose = True
        validate(self.valid)
        for s in (Spoof(1., *(np.zeros(n) for n in (43,43,3,3))), {'part_pose':1},
                  replace(self.valid,joints=np.zeros(50)), replace(self.valid,rates=np.zeros(49)),
                  replace(self.valid,accel=np.full(3,np.nan)),replace(self.valid,t=float('inf')),
                  replace(self.valid,frame_s=1.)):
            with self.assertRaises(ValueError):
                validate(s)
        for previous in (1.,.98,1.01):
            with self.assertRaises(ValueError):
                validate(self.valid, previous)

    def test_camera(self):
        rgb = np.zeros((540,960,3),np.uint8)
        depth = np.ones((540,960),np.float32)
        good = replace(self.valid,rgb=rgb,depth=depth,frame_s=.98)
        validate(good)
        validate(replace(good,rgb=None))
        for s in (replace(good,frame_s=None),replace(good,frame_s=1.001),
                  replace(good,frame_s=.849),replace(good,rgb=np.zeros((540,960,4),np.uint8)),
                  replace(good,depth=depth.astype(np.int32)),replace(good,depth=-depth)):
            with self.assertRaises(ValueError):
                validate(s)

    def test_hold_depth_only_frame(self):
        depth = np.ones((540,960),np.float32)
        hold = replace(self.valid,rgb=None,depth=depth,frame_s=.98)
        validate(hold)
        for s in (replace(hold,depth=depth.astype(np.float64)),replace(hold,frame_s=None),
                  replace(hold,frame_s=.79),replace(hold,depth=np.ones((270,480),np.float32))):
            with self.assertRaises(ValueError):
                validate(s)

    def test_work_order_and_files(self):
        with tempfile.TemporaryDirectory() as t:
            root = design_tree(ROOT,t)
            self.assertFalse((root/'g1_free.xml').exists())
            self.assertFalse(any(p.is_symlink() for p in root.rglob('*')))
            manifest = read(root/'scene.json')
            self.assertEqual(set(manifest), {'racks','parts'})
            manifest['racks'] = read(ROOT/'scene.json')['racks']
            manifest['placements'] = [{'slot':'S13','part':'FAKE','pos':[9,9,9]}]
            save(root/'scene.json',manifest)
            db=Inventory(root)
            self.assertEqual(db.next('S13'), Inventory().next('S13'))
            order,lib=public_job(dict(db.next('S13'),random_seed=777),dict(
                count=1,part_id='part1',placement='secret',
                candidates=[dict(id='x',contacts='secret',pose='secret')]))
            self.assertEqual(set(order),{'part','source','destination'})
            self.assertEqual(lib['candidates'],[{'id':'x'}])
            self.assertNotIn('placement',lib)
