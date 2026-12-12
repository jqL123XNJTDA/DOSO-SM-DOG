import csv
from datetime import datetime, timedelta, timezone
import json
import math
import tempfile
import unittest
from pathlib import Path

from analyze_rl_calf_retest import analyze_run, save


def sample(seq,deg,t,age=10,**override):
    joint=dict(leg="RL",port="CAN 3",id=3,spi="spi4.1",joint="calf",frame_seq=seq,
               age_ms=age,raw_rad=math.radians(deg),state="online")
    joint.update(override)
    stamp = datetime(2026,12,9,tzinfo=timezone.utc)+timedelta(seconds=t/4)
    return dict(t_utc=stamp.isoformat(),t_elapsed_s=t/4,request_ms=12,joints=[joint])


class CalfRunTests(unittest.TestCase):
    def report(self,rows,status=None):
        temp=tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup)
        path=Path(temp.name)/"capture.jsonl"
        path.write_text("".join(json.dumps(r)+"\n" for r in rows),encoding="utf8")
        if status:(path.parent/"status.json").write_text(json.dumps(status),encoding="utf8")
        return analyze_run(path),path.parent

    def test_identity_and_expiry(self):
        rep,_=self.report([sample(1,333,1,leg="RR"),sample(2,355,2,id=2),
                           sample(3,400,3,age=989),sample(4,423,4),sample(4,423,5)])
        self.assertEqual(rep["quality_counts"]["bad_identity"],2)
        self.assertEqual(rep["quality_counts"]["duplicates"],1)
        self.assertEqual(rep["quality_counts"]["frames"],1)
        self.assertEqual(rep["quality_counts"]["expired"],1)
        self.assertFalse(rep["segments"][0]["width_usable"])

    def test_continuous_multiturn_compare_and_stop(self):
        rep,out=self.report([sample(1,423,1),sample(2,380,2),sample(3,346,3),
                             sample(None,0,4,state="stale")],
                            dict(status="stopped",end_utc="2026-12-09T00:00:19Z"))
        s=rep["segments"][0]
        self.assertAlmostEqual(s["joint_span_deg"],38.5)
        for sign in (-1,1):
            h=s["sign_hypotheses"][str(sign)]
            self.assertAlmostEqual(h["span_deg"],38.5)
        self.assertFalse(s["sign_hypotheses"]["1"]["provisional_endpoints_usable"])
        self.assertTrue(s["sign_hypotheses"]["-1"]["provisional_endpoints_usable"])
        self.assertEqual(rep["coverage"]["no_new_frame_before_stop_s"],18.25)
        js,cs=save(rep,out)
        self.assertEqual(json.loads(js.read_bytes())["input_sha256"],rep["input_sha256"])
        with cs.open(encoding="utf-8-sig") as f:
            rows=list(csv.reader(f));self.assertEqual(len(rows),3)
            self.assertTrue(all(len(r)==len(rows[0]) for r in rows))

    def test_discontinuity_ambiguous_turn_no_stitch(self):
        rep,_=self.report([sample(10,350,1),sample(20,370,2),sample(1,-2,3),sample(2,0,4)])
        self.assertGreaterEqual(rep["quality_counts"]["jump_180deg"],1)
        self.assertEqual(rep["quality_counts"]["sequence_reset"],1)
        best=rep["segments"][rep["best_contiguous_segment"]-1]
        self.assertAlmostEqual(best["joint_span_deg"],10)
        self.assertFalse(rep["unchanged_turn_reference_verified"])


if __name__=="__main__":
    unittest.main()
