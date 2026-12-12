import csv
import json
import math
import tempfile
import unittest
from pathlib import Path

from analyze_joint_sweep import Axis, analyze, config, write_outputs


class TestSweep(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, _ = config()

    def sample(self, c, qdelta_deg, i, **kw):
        return dict({"leg":c["leg"],"joint":c["joint"],"port":c["port"],"spi":c["spi"],"id":c["id"],
                     "state":"online","age_ms":8,"frame_seq":i,"raw_rad":c["ref_rad"]+math.radians(qdelta_deg)},**kw)

    def test_knee_and_sign(self):
        c = self.cfg["FL","calf"]
        x = Axis(c)
        for i,d in enumerate([0,100,101,100]):
            x.take(self.sample(c,d,i),"t"+str(i),i*.1)
        r = x.finish()
        q0=math.degrees(c["anchor_rad"])
        m=r["assumed_model"]
        self.assertAlmostEqual(m["min_deg"],q0-50.5)
        self.assertAlmostEqual(m["max_deg"],q0)
        self.assertAlmostEqual(r["opposite_sign_model"]["max_deg"],q0+50.5)
        self.assertEqual(r["sides_for_review"],["上限"])
        self.assertTrue(r["eligible_for_provisional_comparison"])
        self.assertEqual(r["raw_deg"]["max_at"]["frame_seq"],2)

    def test_duplicate_stale_request_and_identity(self):
        c=self.cfg["FR","thigh"];x=Axis(c)
        x.take(self.sample(c,0,1),"a",0)
        x.take(self.sample(c,0,1),"b",.1)
        x.take(self.sample(c,25,2,age_ms=989),"c",.2,12)
        x.take(self.sample(c,50,3,id=5),"d",.3)
        x.take(self.sample(c,1,4),"e",.4)
        r=x.finish()
        self.assertEqual(r["fresh_frames"],2)
        self.assertEqual(r["segment_count"],2)
        self.assertEqual(r["quality_counts"]["duplicates"],1)
        self.assertEqual(r["quality_counts"]["expired"],1)
        self.assertEqual(r["quality_counts"]["bad_identity"],1)
        self.assertFalse(r["eligible_for_provisional_comparison"])
        self.assertAlmostEqual(r["observed_joint_span_deg"],1.)

    def test_jump_kept_raw_but_not_recommended(self):
        c=self.cfg["FR","hip"];x=Axis(c)
        x.take(self.sample(c,1,2),"a",0)
        x.take(self.sample(c,361,3),"b",.1)
        x.take(self.sample(c,362,1),"c",.2)
        r=x.finish()
        self.assertEqual(r["segment_count"],3)
        self.assertAlmostEqual(r["observed_joint_span_deg"],361.)
        self.assertEqual(r["quality_counts"]["sequence_reset"],1)
        self.assertEqual(r["quality_counts"]["jump_180deg"],1)
        self.assertFalse(r["eligible_for_provisional_comparison"])
        self.assertFalse(r["continuous_width_exceeds_urdf"])
        self.assertFalse(r["sides_for_review"])

    def test_width_invariant_vs_discontinuous(self):
        c=self.cfg["FR","hip"]
        for interrupted in (False,True):
            with self.subTest(interrupted=interrupted):
                x=Axis(c)
                for i,v in enumerate((-80,-20,20,60)):
                    if interrupted and i==2:
                        x.skip("missing")
                    x.take(self.sample(c,v,i),"t",i*.1)
                r=x.finish()
                self.assertEqual(r["continuous_width_exceeds_urdf"],not interrupted)
                self.assertAlmostEqual(r["span_minus_urdf_deg"],140-r["urdf_span_deg"])
                self.assertEqual(r["evidence_class"],"width_exceeds_only_across_segments" if interrupted else "continuous_width_exceeds_urdf")

    def test_clean_segment_evidence_survives_uncertain_later_epoch(self):
        c=self.cfg["RL","hip"];x=Axis(c)
        for i,v in enumerate((-60,-20,40,100)):
            x.take(self.sample(c,v,i),"t",i*.1)
        x.skip("missing")
        for i,v in enumerate((310,315,305),4):
            x.take(self.sample(c,v,i),"u",10+i*.1)
        r=x.finish()
        self.assertFalse(r["eligible_for_provisional_comparison"])
        self.assertTrue(r["continuous_width_exceeds_urdf"])
        self.assertAlmostEqual(r["largest_contiguous_joint_span_deg"],160)
        self.assertAlmostEqual(r["best_clean_segment_model"]["max_deg"],100)
        self.assertEqual(r["evidence_class"],"clean_segment_width_exceeds_urdf_full_run_uncertain")

    def test_io_filters_audit_and_missing_axes(self):
        c=self.cfg["RR","thigh"]
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/"capture.jsonl"
            def snap(t,rows): return json.dumps(dict(t_utc="2026-05-01T00:00:0"+str(t)+"Z",joints=rows))
            p.write_bytes(("\n".join([snap(0,[self.sample(c,-14,0)]),snap(1,[self.sample(c,6,1)]),
                           snap(2,[self.sample(c,10,2),self.sample(c,30,2)]),snap(3,[self.sample(c,11,3)]),
                           "{\"incomplete\":"])).encode())
            a=analyze(p,start="2026-05-01T00:00:01Z")
            self.assertEqual(len(a["joints"]),12)
            self.assertEqual(a["counts"]["snapshots"],3)
            self.assertEqual(a["counts"]["incomplete_or_invalid_last_line"],1)
            row=next(k for k in a["joints"] if k["leg"]=="RR" and k["joint"]=="thigh")
            self.assertFalse(row["eligible_for_provisional_comparison"])
            self.assertEqual(row["fresh_frames"],2)
            self.assertAlmostEqual(row["assumed_model"]["min_deg"],6)
            other=a["joints"][0]
            self.assertIsNone(other["assumed_model"])
            j,s=write_outputs(a,p.parent)
            self.assertEqual(json.loads(j.read_bytes()),a)
            with s.open(encoding="utf-8-sig") as f:
                rows=list(csv.reader(f))
            self.assertEqual(len(rows),13)
            self.assertTrue(all(len(v)==len(rows[0]) for v in rows))

    def test_reject_partial_archived_config(self):
        with tempfile.TemporaryDirectory() as d:
            # Do not silently mix existing run inputs with different workspace files.
            with self.assertRaises((FileNotFoundError,ValueError)):
                config(Path(d))


if __name__=="__main__":
    unittest.main()
