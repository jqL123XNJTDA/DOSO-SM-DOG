import unittest
import json
import tempfile
from pathlib import Path

from supported_hold import ORDER, attitude, joint_caps, np, mj, run, scene, setup, support


class SupportedHoldTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=scene(.001,support_box=(.2,.12,.2))

    def test_gravity_round_trip(self):
        g=np.array((.03,-.07,-(1-.03**2-.07**2)**.5))
        mat=np.empty(9)
        mj.mju_quat2Mat(mat,attitude(g))
        np.testing.assert_allclose(-mat.reshape(3,3)[2,:],g,atol=1e-11)

    def test_joint_side_caps(self):
        np.testing.assert_array_equal(joint_caps([5,4,8]),[5,4,8]*4)
        np.testing.assert_array_equal(joint_caps(),[14.5,14.5,17]*4)
        for bad in ([0,1,1],[-1,1,1],[1,2],[15,4,8],[5,15,8],[5,4,17.1],[5,4,np.nan],[np.inf,1,2]):
            with self.subTest(bad=bad), self.assertRaises(ValueError): joint_caps(bad)

    def test_applied_torque_is_limited_during_motion(self):
        p=Path(__file__).absolute().parents[1]/"calibration_records/supported_stand/snapshot-20261209-071925.json"
        s=json.loads(p.read_bytes())
        caps=(.3,.2,.4)
        with tempfile.TemporaryDirectory() as tmp:
            r=run(self.model,s,.2,"blend_to_nominal",Path(tmp)/"clip.csv",2.,torque_limits_nm=caps)
        self.assertTrue(r["tested"]); self.assertGreater(r["capped_PD_ticks"],0)
        self.assertEqual(r["pd_ticks"],400)
        self.assertTrue(np.any(np.array(r["before_limit_peak_joint_tau_Nm"])>joint_caps(caps)))
        self.assertTrue(np.all(np.array(r["whole_trial_peak_joint_tau_Nm"])<=joint_caps(caps)))

    def test_initialization_preserves_q_and_joint_limits(self):
        q=np.tile([0.,-.6,1.1,0.,.6,-1.1],2)
        q[0]=1.8  # deliberately beyond this hip's URDF range
        s=dict(q_rad=q,gravity_body=[0.,0.,-1.],dq_rad_s=np.zeros(12),gyro_rad_s=np.zeros(3))
        d,ix,info=setup(self.model,s,.2)
        np.testing.assert_equal(d.qpos[ix["q"]],q)
        self.assertIn(ORDER[0],info["outside_urdf"])
        self.assertGreaterEqual(min(info["initial_soles_above_ground_m"].values()),-1e-7)
        self.assertGreaterEqual(info["initial_belly_gap_to_box_m"],-1e-7)
        self.assertAlmostEqual(self.model.body_mass.sum(),13.333465,places=5)

if __name__=="__main__":
    unittest.main()
