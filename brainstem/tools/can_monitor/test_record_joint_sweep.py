import json
from unittest import TestCase
from unittest.mock import patch

import record_joint_sweep as rec


class PassiveRecorderTests(TestCase):
    @staticmethod
    def packet():
        return {'ttl_ms':1000, 'joints':[{'leg':l,'joint':j,'spi':spi,'port':p,'id':mid}
                                        for l,j,spi,p,mid in rec.BINDINGS]}

    def test_rl_retest_serializes_only_its_single_binding(self):
        rows=self.packet()['joints']
        selected=rec.select_rows(rows,rec.TARGET_RL_CALF)
        self.assertEqual([('RL','calf','spi4.1','CAN 3',3)],
                         [(r['leg'],r['joint'],r['spi'],r['port'],r['id']) for r in selected])
        with self.assertRaisesRegex(ValueError,'target binding mismatch'):
            rec.select_rows(rows+selected,rec.TARGET_RL_CALF)
        with self.assertRaisesRegex(ValueError,'target binding mismatch'):
            rec.select_rows([r for r in rows if r['spi']!='spi4.1'],rec.TARGET_RL_CALF)

    @patch.object(rec.http.client, 'HTTPConnection')
    def test_uses_only_the_passive_cache(self, constructor):
        conn=constructor.return_value
        response=conn.getresponse.return_value
        response.status=200
        response.read.return_value=json.dumps(self.packet()).encode()
        self.assertEqual(12,len(rec.fetch()))
        constructor.assert_called_once_with('192.168.1.131',8092,timeout=1.1)
        conn.request.assert_called_once_with('GET','/api/calibration')
        conn.close.assert_called_once_with()

    @patch.object(rec.http.client, 'HTTPConnection')
    def test_refuses_duplicate_or_old_wiring(self, constructor):
        conn=constructor.return_value
        response=conn.getresponse.return_value
        response.status=200
        p=self.packet()
        p['joints'][0]=p['joints'][1]
        response.read.return_value=json.dumps(p).encode()
        with self.assertRaisesRegex(ValueError,'identity mismatch'):rec.fetch()
        conn.close.assert_called_once_with()
