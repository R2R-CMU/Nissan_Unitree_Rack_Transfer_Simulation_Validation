"""TRIM_SENSOR_WAIT_S: operational wall-clock wait for the sensor process (default 70 s, unchanged)."""
import importlib, os, unittest
from unittest import mock


class SensorWait(unittest.TestCase):
    def test_default_is_70_seconds(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('TRIM_SENSOR_WAIT_S', None)
            import trimstack.engine as E
            importlib.reload(E)
            self.assertEqual(E.SENSOR_WAIT_S, 70.0)

    def test_env_overrides(self):
        with mock.patch.dict(os.environ, {'TRIM_SENSOR_WAIT_S': '300'}):
            import trimstack.engine as E
            importlib.reload(E)
            self.assertEqual(E.SENSOR_WAIT_S, 300.0)
        import trimstack.engine as E
        os.environ.pop('TRIM_SENSOR_WAIT_S', None)
        importlib.reload(E)


if __name__ == '__main__':
    unittest.main()
