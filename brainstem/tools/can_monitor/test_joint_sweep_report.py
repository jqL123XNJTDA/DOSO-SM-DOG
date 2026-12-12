import unittest
from render_joint_sweep_report import render, chart_scale, capture_state


def synthetic():
    rows=[]
    for leg in ('FR','FL','RR','RL'):
        for i,j in enumerate(('hip','thigh','calf')):
            rows.append(dict(leg=leg,joint=j,port='CAN 6',id=i+1,sign=-1 if j=='calf' else 1,ratio=2 if j=='calf' else 1,
                       fresh_frames=2,urdf_min_deg=-60,urdf_max_deg=60,raw_deg={'min':235,'max':244},
                       eligible_for_provisional_comparison=True,assumed_model={'min_deg':0,'max_deg':9},
                       quality_counts={'frames':2,'duplicates':3},note=''))
    return {'schema':'v67-manual-sweep-analysis/v1','counts':{'snapshots':14},
            'first_snapshot_utc':'2026-12-08T22:01:00Z','last_snapshot_utc':'2026-12-08T22:02:30Z',
            'joints':rows,'method':'演示','limitations':'<script>must escape</script>'}


class TestReport(unittest.TestCase):
    def test_static_with_quality(self):
        s=synthetic()
        s['joints'][0]['assumed_model']={'min_deg':-90,'max_deg':65}
        s['joints'][0].update(continuous_width_exceeds_urdf=True,largest_contiguous_joint_span_deg=155,
                              evidence_class='continuous_width_exceeds_urdf')
        s['joints'][1]['assumed_model']={'min_deg':-80,'max_deg':-56}
        s['joints'][1]['evidence_class']='fits_width_but_shifted'
        s['joints'][2].update(eligible_for_provisional_comparison=False,
                              assumed_model={'min_deg':-5000,'max_deg':4000},
                              quality_counts={'sequence_reset':1})
        html=render(s)
        self.assertEqual(html.count('<svg '),12)
        self.assertIn('跨度超出 35.00°',html)
        self.assertIn('跨度未超出，先核对零位和方向',html)
        self.assertNotIn('5000',html)
        self.assertNotIn('<script',html)
        self.assertNotIn('http://',html)
        self.assertIn('序号回退',html)
        self.assertIn('2026-12-09 06:01:00',html)
        self.assertIn('端点越界</small><strong>2</strong>',html)
    def test_capture_status(self):
        self.assertIn('仍在采集',capture_state({'status':'recording'},True))
        self.assertIn('达到记录时长',capture_state({'status':'stopped','stop_reason':'duration_limit'}))
        self.assertIn('手动结束',capture_state({'status':'stopped','stop_reason':'operator_stop'}))
    def test_clean_segment_is_used_instead_of_whole_run(self):
        s=synthetic()
        s['joints'][9].update(assumed_model={'min_deg':-85.,'max_deg':565.},
                eligible_for_provisional_comparison=False, evidence_class='clean_segment_width_exceeds_urdf_full_run_uncertain',
                continuous_width_exceeds_urdf=True, largest_contiguous_joint_span_deg=180.,
                best_clean_segment_model={'min_deg':-55.,'max_deg':125.,'geometry_branch_valid':True},
                best_clean_segment={'n':684,'first_utc':s['first_snapshot_utc'],'last_utc':s['last_snapshot_utc']})
        doc=render(s)
        self.assertIn('仅连续片段，跨度 180.00°',doc)
        self.assertIn('的 684 帧',doc)
        self.assertNotIn('565.00°',doc)
    def test_missing_and_incomplete(self):
        s=synthetic()
        s['joints'][3].update(assumed_model=None,raw_deg={},fresh_frames=0,eligible_for_provisional_comparison=False)
        self.assertIn('无有效新帧',render(s))
        s['joints'].pop()
        with self.assertRaises(ValueError):render(s)
    def test_empty_scale(self):
        low,high,step=chart_scale([])
        self.assertGreater(high,low)
        self.assertGreater(step,0)


if __name__=='__main__':
    unittest.main()
