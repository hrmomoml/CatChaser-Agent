"""Real pinned RPO asset and motion validation; no physics/ROS replacements."""
import copy
from pathlib import Path
import unittest

import numpy as np
from catplay_bridge import crouch_validation as validation


class CrouchDatasetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = Path(__file__).parent / '.local'
        cls.context = validation.load_context(cls.root / 'roboparty_train')
        cls.motion = validation.read_motion(cls.root / 'crouch_v1/rpo_crouch_06cm_2s.npz')

    def test_real_motion_schema_and_support(self):
        report = validation.validate_motion(self.motion, self.context)
        self.assertGreater(report['minimum_com_margin_m'], .02)
        self.assertEqual(report['frames_with_both_feet_contact'], 351)

    def test_corruptions_rejected(self):
        cases = []
        bad = copy.deepcopy(self.motion); del bad['joint_vel']; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['body_pos_w'][0, 0, 0] = np.nan; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['fps'] = np.array([0.]); cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['joint_names'][0] = bad['joint_names'][1]; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['body_quat_w'][0, 0] = 0; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['joint_vel'] *= 2; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['joint_vel'][0, 0] = 80; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['body_ang_vel_w'] = bad['body_ang_vel_w'][:, :23]; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['quaternion_order'] = np.array('wxyz'); cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['joint_pos'][:, 0] = 50; cases.append(bad)
        bad = copy.deepcopy(self.motion); bad['body_pos_w'][:, :, 2] += .1; cases.append(bad)
        for i, bad in enumerate(cases):
            with self.subTest(corruption=i), self.assertRaises(ValueError):
                validation.validate_motion(bad, self.context)

    def test_support_polygon_rejects_outside(self):
        polygon = np.array([[-.1, -.05], [.1, -.05], [.1, .05], [-.1, .05]])
        self.assertAlmostEqual(validation.support_margin(polygon, np.array([0., 0.])), .05)
        with self.assertRaisesRegex(ValueError, 'COM outside'):
            validation.check_support(polygon, np.array([.11, 0.]))

    def test_complete_v2_dataset(self):
        report = validation.validate_dataset(self.root / 'crouch_v2', self.root / 'roboparty_train')
        self.assertEqual(len(report['clips']), 12)
        self.assertEqual({round(c['depth_m'], 2) for c in report['clips']}, {.02, .04, .06, .08, .10, .12})


if __name__ == '__main__':
    unittest.main()
