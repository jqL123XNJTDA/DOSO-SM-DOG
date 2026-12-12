import errno
import json
import struct
import subprocess
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from server import BUS_IDS, FRAME, IDS, PORTS, Monitor, READ_VBUS, decode, link_state, open_listener, query, read_active_links, response_id, sample


class MonitorTests(unittest.TestCase):
    def test_wifi_delayed_on_boot(self):
        address = ('192.168.1.131', 8092)
        listener = object()
        with patch('server.ThreadingHTTPServer', side_effect=[
            OSError(errno.EADDRNOTAVAIL, 'pending DHCP'), listener
        ]) as factory, patch('server.time.sleep') as sleep:
            self.assertIs(open_listener(address), listener)
            self.assertEqual([args[0][0] for args in factory.call_args_list], [address, address])
            sleep.assert_called_once_with(1)
        with patch('server.ThreadingHTTPServer', side_effect=OSError(errno.EADDRINUSE, 'occupied')), self.assertRaises(OSError):
            open_listener(address)

    def test_read_frames_only(self):
        for mid in IDS:
            self.assertEqual(FRAME.unpack(query(mid)), (0x9100ff00 + mid, 8, READ_VBUS))
            good = b'\x1c\x70\0\0' + struct.pack('<f', 48.5)
            self.assertEqual(decode(FRAME.pack(response_id(mid), 8, good), mid), 48.5)
            for bad in [query(mid), FRAME.pack(response_id(mid), 4, good),
                        FRAME.pack(response_id(mid), 8, b'\x19' + good[1:]),
                        FRAME.pack(response_id(mid % 3 + 1), 8, good)]:
                self.assertIsNone(decode(bad, mid))

    def test_states(self):
        m = Monitor()
        m.buses['spi1.1'] = dict(state='READY', start=8., seen={4: (10., 48.)})
        def states(at, updated):
            m.updated = updated
            with patch('server.time.monotonic', return_value=at):
                snap = m.snapshot()
            self.assertEqual(sum(len(b['motors']) for b in snap['buses']), 12)
            return [v['status'] for v in snap['buses'][0]['motors']]
        self.assertEqual(states(10, 10), ['online', 'waiting', 'waiting'])
        self.assertEqual(states(12, 12), ['online', 'offline', 'offline'])
        self.assertEqual(states(13, 13), ['offline'] * 3)
        self.assertEqual(states(13, 10), ['unknown'] * 3)
        m.buses['spi1.1']['state'] = 'BUS-OFF'
        self.assertEqual(states(12, 12), ['unknown'] * 3)

    def test_harness_layout(self):
        self.assertEqual([(leg, spi, ids) for leg, spi, _, ids in PORTS if spi], [
            ('FL', 'spi1.1', (4, 5, 6)), ('FR', 'spi1.1', (1, 2, 3)),
            ('RR', 'spi4.0', (1, 2, 3)), ('RL', 'spi4.1', (1, 2, 3))])
        m = Monitor()
        m.buses['spi1.1'] = dict(state='READY', iface='can2', start=8., seen={1: (10., 45.), 5: (10., 47.)})
        m.buses['spi4.0'] = dict(state='READY', iface='can3', start=8., seen={1: (10., 46.)})
        m.updated = 10.
        with patch('server.time.monotonic', return_value=10.5):
            s = {b['leg']:b for b in m.snapshot()['buses']}
        self.assertEqual(s['FL']['port'], 'CAN 6')
        self.assertEqual([(r['id'],r['voltage']) for r in s['FL']['motors']], [(4,None),(5,47.),(6,None)])
        self.assertEqual((s['FR']['port'],s['FR']['state'],s['FR']['spi'],s['FR']['iface']),
                         ('CAN 6','READY','spi1.1','can2'))
        self.assertEqual([(r['id'],r['voltage']) for r in s['FR']['motors']], [(1,45.),(2,None),(3,None)])
        self.assertEqual(s['RR']['motors'][0]['voltage'], 46.)

    def test_bad_link_not_polled(self):
        info = dict(state='ERROR-ACTIVE', bittiming=dict(bitrate=1000000), berr_counter=dict(tx=0))
        r = dict(flags=['UP'], linkinfo=dict(info_data=info))
        self.assertEqual(link_state(r), 'READY')
        info['berr_counter']['tx'] = 96
        self.assertEqual(link_state(r), 'ERROR-WARNING')
        info['state'] = 'BUS-OFF'
        self.assertEqual(link_state(r), 'BUS-OFF')
        r['flags'] = []
        self.assertEqual(link_state(r), 'STOPPED')

    def test_link_status_reads_only_allowed_physical_devices(self):
        root = Path('spi')
        names = {'spi1.1':'can2', 'spi4.0':'can3', 'spi4.1':'can4'}
        def list_net(p):
            # Fail if the caller even enumerates a parent directory or CAN1.
            self.assertEqual(p.parent.parent, root)
            self.assertEqual(p.name, 'net')
            return [p / names[p.parent.name]]
        def read(cmd, timeout):
            self.assertEqual(cmd[:-1], ['ip', '-j', '-d', 'link', 'show', 'dev'])
            name = cmd[-1]
            self.assertIn(name, ('can2', 'can3', 'can4'))
            if name == 'can3':
                raise subprocess.TimeoutExpired(cmd, timeout)
            # A renamed interface in the reply must never become a sample target.
            return json.dumps([dict(ifname=name, parentdev='spi1.0' if name=='can4' else 'spi1.1')]).encode()
        with patch.object(Path, 'iterdir', autospec=True, side_effect=list_net), \
             patch('server.subprocess.check_output', side_effect=read) as ip:
            links = read_active_links(root)
        self.assertEqual(sorted(c.args[0][-1] for c in ip.call_args_list), ['can2', 'can3', 'can4'])
        self.assertEqual(links, {'spi1.1':dict(ifname='can2',parentdev='spi1.1'), 'spi4.0':None, 'spi4.1':None})

    def test_no_fallback_on_missing_or_ambiguous_sysfs(self):
        root = Path('spi')
        with patch('server.subprocess.check_output') as ip:
            with patch.object(Path, 'iterdir', side_effect=PermissionError):
                self.assertEqual(read_active_links(root), dict.fromkeys(BUS_IDS))
            for missing in (FileNotFoundError, None):
                with patch.object(Path, 'iterdir', return_value=[], side_effect=missing):
                    self.assertEqual(read_active_links(root), {})
            with patch.object(Path, 'iterdir', side_effect=[[Path('can2'), Path('can22')], [], []]):
                self.assertEqual(read_active_links(root), {'spi1.1':None})
            ip.assert_not_called()

    def test_one_cycle_schedules_only_connected_motors(self):
        rows = [dict(ifindex=i, ifname='can'+str(i),parentdev=spi,flags=['UP'],
                     linkinfo=dict(info_data=dict(state='ERROR-ACTIVE',bittiming=dict(bitrate=1000000))))
                for i, spi in enumerate(('spi1.0','spi1.1','spi4.0','spi4.1'), 1)]
        m = Monitor()
        m.snapshot()
        class EndCycle(Exception):
            pass
        with patch('server.read_active_links', return_value={r['parentdev']:r for r in rows}), \
             patch('server.sample',return_value={}) as worker, \
             patch('server.time.sleep',side_effect=EndCycle), self.assertRaises(EndCycle):
            m.run()
        self.assertEqual(sorted((c.args[0], tuple(c.args[1])) for c in worker.call_args_list),
                         [('can2',(1,2,3,4,5,6)),('can3',(1,2,3)),('can4',(1,2,3))])

    def test_both_front_legs_use_one_socket_and_receive_out_of_order_replies(self):
        ids = BUS_IDS['spi1.1']
        sock = MagicMock()
        sock.recv.side_effect = [
            FRAME.pack(response_id(i), 8, READ_VBUS[:4] + struct.pack('<f', 40. + i)) for i in reversed(ids)]
        with patch.multiple('server.socket', create=True, AF_CAN=29, CAN_RAW=1,
                            SOL_CAN_RAW=101, CAN_RAW_FILTER=1), \
             patch('server.socket.socket') as factory, patch('server.select.select', return_value=([sock],[],[])):
            factory.return_value.__enter__.return_value = sock
            values = sample('can2', ids, [READ_VBUS])
        factory.assert_called_once()
        sock.bind.assert_called_once_with(('can2',))
        self.assertEqual([c.args[0] for c in sock.send.call_args_list], [query(i) for i in range(1,7)])
        filters = sock.setsockopt.call_args.args[2]
        self.assertEqual(list(struct.iter_unpack('=II', filters)), [(response_id(i), 0xdfffffff) for i in ids])
        self.assertEqual({i:result[1] for i,result in values[READ_VBUS].items()}, {i:40.+i for i in ids})

    def test_one_failed_status_does_not_stop_other_ports(self):
        ready = dict(ifindex=8, ifname='can3', parentdev='spi4.0', flags=['UP'],
                     linkinfo=dict(info_data=dict(state='ERROR-ACTIVE', bittiming=dict(bitrate=1000000))))
        m = Monitor()
        m.snapshot()
        class EndCycle(Exception):
            pass
        with patch('server.read_active_links', return_value={'spi1.1':None, 'spi4.0':ready}), \
             patch('server.sample',return_value={}) as worker, \
             patch('server.time.sleep',side_effect=EndCycle), self.assertRaises(EndCycle):
            m.run()
        self.assertEqual([(c.args[0], c.args[1]) for c in worker.call_args_list], [('can3', (1,2,3))])
        self.assertEqual({b['leg']:b['state'] for b in m.snapshot()['buses']},
                         {'FL':'LINK-ERROR','FR':'LINK-ERROR','RR':'READY','RL':'MISSING'})


if __name__ == '__main__':
    unittest.main()
