import unittest
from pathlib import Path
from catplay_bridge.live_mujoco import headless_stream_test
class LiveTests(unittest.TestCase):
 def test_real_stream_physics(self):
  root=Path(__file__).parent/'.local'
  result=headless_stream_test(root/'actions',root/'rpo_description/mjcf/rpo.xml')
  self.assertEqual(result['completed'],2)
  self.assertGreaterEqual(result['busy_rejected'],1)
  self.assertGreater(result['motion_rad'],.01)
  self.assertLess(result['return_error_rad'],.05)
