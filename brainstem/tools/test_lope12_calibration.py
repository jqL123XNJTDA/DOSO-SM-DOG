import json
import math
import unittest
from pathlib import Path

from lope12_calibration import Calibration, load_calibration


ROOT = Path(__file__).absolute().parents[1]
CONFIG = ROOT / "deploy/v67-calibration.json"


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        self.c = load_calibration(CONFIG)

    def test_matches_record_and_mesh_fold_for_every_joint(self):
        assets = ROOT / "tools/can_monitor/calibration_model"
        capture = json.loads((assets / "live_references.json").read_bytes())["legs"]
        cad = json.loads((assets / "rigid_fold.json").read_bytes())["legs"]
        self.assertEqual(len(self.c.by_address), 12)
        self.assertEqual([x.leg for x in self.c.joints[::3]], ["FR", "FL", "RR", "RL"])
        for a in self.c.joints:
            row = capture[a.leg]["joints"][a.joint]
            self.assertIs(self.c.by_address[(capture[a.leg]["spi"], row["motor_id"])], a)
            self.assertEqual(a.position(row["raw_rad"]), cad[a.leg]["model_rad"] if a.joint == "calf" else 0.)
            self.assertEqual(a.sign, -1 if a.joint == "calf" else 1)
            self.assertEqual(a.position(a.raw_ref_rad), a.model_ref_rad)

    def test_matches_degree_snapshot_and_virtual_work(self):
        fr_calf = self.c.by_address["spi1.1", 3]
        fl_calf = self.c.by_address["spi1.1", 6]
        self.assertAlmostEqual(math.degrees(fr_calf.position(math.radians(331.82))), 0.08, delta=0.01)
        self.assertAlmostEqual(math.degrees(fl_calf.position(math.radians(112.24))), -0.70, delta=0.01)
        for a in self.c.joints:
            dq = a.velocity(1.25)
            self.assertAlmostEqual((a.position(a.raw_ref_rad + .125) - a.model_ref_rad) / .1, dq)
            self.assertAlmostEqual(a.joint_torque(2.25) * dq, 2.25 * 1.25)
            self.assertAlmostEqual(a.motor_torque(a.joint_torque(2.25)), 2.25)

    def test_never_wraps_unknown_turn_or_relabels_a_missing_motor(self):
        for a in self.c.joints:
            for raw in (math.nan, math.inf, a.raw_ref_rad + 2 * math.pi, True, None):
                with self.assertRaises(ValueError):
                    a.position(raw)
        for key in [("spi1.0", 1), ("spi4.1", 4), ("spi1.1", 7)]:
            self.assertNotIn(key, self.c.by_address)

    def test_rejects_wrong_bus_slot_and_unsafe_flags(self):
        for action in (lambda d: d["axes"][3].update(motor_id=1),
                       lambda d: d["axes"][9].update(physical_can=1),
                       lambda d: d.update(direction_verified=True),
                       lambda d: d.update(scope="hardware")):
            data = json.loads(CONFIG.read_bytes())
            action(data)
            with self.assertRaises(ValueError):
                Calibration(data)


if __name__ == "__main__":
    unittest.main()
