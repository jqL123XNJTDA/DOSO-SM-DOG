import socket
import struct
import unittest
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import calibration as c

PORTS = (("FR", "spi1.1", "CAN 6", (1,2,3)), ("FL", "spi1.1", "CAN 6", (4,5,6)),
         ("RR", "spi4.0", "CAN 2", (1,2,3)), ("RL", "spi4.1", "CAN 3", (1,2,3)))


def frame(mid, angle, header=bytes.fromhex("19700000"), addr=None, dlc=8):
    return c.FRAME.pack(c.reply_id(mid) if addr is None else addr, dlc, header + struct.pack("<f", angle))


class CalibrationTests(unittest.TestCase):
    def test_addresses_and_unwrapped_floats(self):
        for m in range(1, 7):
            for angle in (0., -17., 65.125):
                self.assertEqual(c.decode(frame(m, angle), {m}), (m, angle))
        for bad in (frame(2, 1), frame(1, 1, dlc=7), frame(1, 1, addr=0x910001FF),
                    frame(1, 1, addr=0x9100FD01), frame(1, 1, addr=0x820001FD),
                    frame(1, 1, addr=0x110001FD), frame(1, 1, addr=0xD10001FD),
                    frame(1, 1, addr=0xB10001FD), frame(1, 1, header=bytes.fromhex("1c700000")),
                    frame(1, 1, header=bytes.fromhex("19700100")), frame(1, float("nan")),
                    frame(1, float("inf")), b""):
            self.assertIsNone(c.decode(bad, {1}))

    def test_timestamp_not_dequeue_time(self):
        ctrl = [(socket.SOL_SOCKET, c.STAMP, c.TIMESPEC.pack(200, 500000000))]
        self.assertAlmostEqual(c.received_at(ctrl, 200700000000, 100.5), 100.3)
        for wall in (201500000000, 202000000000, 200000000000):
            self.assertIsNone(c.received_at(ctrl, wall, 100.5))
        self.assertIsNone(c.received_at([], 200700000000, 100.5))

    def test_exact_physical_ports_only(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for n,spi in enumerate(("spi1.0","spi1.1","spi4.0","spi4.1"), 1):
                p = root / spi / "net" / ("can"+str(n))
                p.mkdir(parents=True)
                (p / "ifindex").write_text(str(10+n))
            self.assertEqual(c.device("spi1.1", root), ("can2",12))
            self.assertIsNone(c.device("spi1.0", root))
            (root / "spi1.1" / "net" / "can5").mkdir()
            self.assertIsNone(c.device("spi1.1", root))
        with self.assertRaises(ValueError):
            c.Calibration([("FL","spi1.0","CAN 1",(1,2,3))])

    def test_sockets_receive_only(self):
        # A fake socket deliberately implements no transmit operation.
        s = Mock(spec_set=["setsockopt", "bind", "setblocking", "close"])
        with ExitStack() as st:
            for attr, val in (("AF_CAN",29),("CAN_RAW",1),("SOL_CAN_RAW",101),("CAN_RAW_FILTER",1)):
                st.enter_context(patch.object(socket,attr,val,create=True))
            create = st.enter_context(patch("calibration.socket.socket",return_value=s))
            self.assertIs(c.listen("can2", {1,2,3,4,5,6}), s)
            self.assertEqual(create.call_count,1)
            self.assertEqual(s.setsockopt.call_args_list[0][0],
                             (101,1,b"".join(struct.pack("=II",c.reply_id(i),0xdfffffff) for i in range(1,7))))
            self.assertEqual(s.setsockopt.call_args_list[1][0], (socket.SOL_SOCKET, c.STAMP, 1))
            s.bind.assert_called_once_with(("can2",))

    def test_shared_bus_expiry_and_identity(self):
        cal = c.Calibration(PORTS)
        with ExitStack() as st:
            mono = st.enter_context(patch("calibration.time.monotonic", return_value=100.))
            st.enter_context(patch("calibration.time.time_ns", return_value=500000000000))
            resolve = st.enter_context(patch("calibration.device",side_effect=lambda spi:(spi,17)))
            listen = st.enter_context(patch("calibration.listen",side_effect=lambda *args: Mock(spec_set=["recvmsg","close"])))
            for name,val in (("CMSG_SPACE",lambda n:32),("MSG_CTRUNC",8),("MSG_TRUNC",32)):
                st.enter_context(patch.object(socket,name,val,create=True))
            self.assertEqual({r["state"] for r in cal.snapshot()["joints"]}, {"waiting"})
            cal._check_devices()
            cal._check_devices()
            self.assertEqual(listen.call_count, 3)
            self.assertEqual(listen.call_args_list[0][0], ("spi1.1",{1,2,3,4,5,6}))
            self.assertNotIn("spi1.0",[x[0][0] for x in resolve.call_args_list])
            def drain(spi, mid, sec, angle):
                sock = cal.handles[spi][1]
                ctrl = [(socket.SOL_SOCKET,c.STAMP,c.TIMESPEC.pack(sec,0))]
                sock.recvmsg.side_effect = [(frame(mid,angle),ctrl,0,None),BlockingIOError()]
                cal._drain(spi,sock)
            drain("spi1.1",1,500,14);drain("spi1.1",4,500,15);drain("spi4.0",1,500,-16)
            drain("spi1.1",1,499,0)  # A delayed kernel packet cannot make old data fresh.
            rows = {(r["leg"],r["joint"]):r for r in cal.snapshot()["joints"]}
            self.assertEqual((rows["FR","hip"]["raw_rad"],rows["FL","hip"]["raw_rad"],
                              rows["RR","hip"]["raw_rad"],rows["RL","hip"]["raw_rad"]),(14,15,-16,None))
            self.assertEqual(len(rows),12)
            mono.return_value=101.
            self.assertTrue(all(r["state"]=="stale" and r["raw_rad"] is None for r in cal.snapshot()["joints"]))
            resolve.side_effect = lambda spi: None if spi=="spi1.1" else (spi,17)
            cal._check_devices()
            self.assertEqual({r["state"] for r in cal.snapshot()["joints"] if r["leg"] in ("FR","FL")},{"unavailable"})


if __name__ == "__main__":
    unittest.main()
