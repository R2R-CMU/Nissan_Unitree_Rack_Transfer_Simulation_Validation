"""Station guard (TRIM_DEST_STATION) leakage and clearance test.
The guard may read only the policy's own range estimate and constants documented from scene.json racks[].size and the
measured hand reach. It must not reference scene.xml or world-frame cart coordinates."""
import inspect, unittest
from . import navigation as nav

class StationGuardTest(unittest.TestCase):
    def test_no_scene_geometry_in_guard(self):
        src = inspect.getsource(nav)
        for banned in ('scene.xml', 'CART_RECT', 'source_cart', 'target_cart'):
            self.assertNotIn(banned, src)

    def test_station_clears_reach_plus_margin(self):
        A = nav.DestApproach
        self.assertGreaterEqual(A.STATION_CLEAR, .26 + .10 - 1e-9)     # 0.26 m dynamic left-hand reach + 0.10 m
        self.assertGreaterEqual(A.STATION_RANGE, A.STATION_CLEAR)      # station is outside the clearance radius

if __name__ == '__main__':
    unittest.main()
