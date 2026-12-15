"""Exercise the Pi client against the C protocol, planner and replay without devices."""
from contextlib import nullcontext
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "user-interface"))
import motionscribe_point_transport as pi
from motionscribe_auto_points_ui import App, I2C_PATTERN_CODES


class Port:
    def __init__(self, process):
        self.process = process
        self.sent = []

    def write(self, frame):
        self.sent.append(frame)
        self.process.stdin.write(frame.hex() + "\n")
        self.process.stdin.flush()

    def read(self):
        return bytes.fromhex(self.process.stdout.readline())

    def drain(self):
        self.process.stdin.write("drain\n")
        self.process.stdin.flush()
        return int(self.process.stdout.readline())


class Integration(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        process = subprocess.Popen([bridge], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   text=True, encoding="ascii")
        self.addCleanup(self.close, process)
        self.port = Port(process)
        self.options = dict(port_factory=lambda *_: nullcontext(self.port), log_dir=directory.name)
        sleep = patch.object(pi.time, "sleep")
        sleep.start()
        self.addCleanup(sleep.stop)

    def close(self, process):
        process.stdin.close()
        process.stdout.close()
        self.assertEqual(process.wait(timeout=5), 0)

    def test_upload_ack_busy_replay_and_reuse(self):
        points = [(40 + i, 40, 0) for i in range(11)] + [(100, 65, 1), (140, 70, 1)]
        job = pi.transfer_points(points, **self.options)
        chunks = [f for f in self.port.sent if f[1] == pi.CMD_WRITE_CHUNK]
        self.assertEqual([(int.from_bytes(f[4:6], "little"), f[6]) for f in chunks],
                         [(0, 50), (10, 15)])
        self.assertGreater(job["frames"], 1)
        # The protocol is IDLE after ACK, but replay still owns the frames.
        with self.assertRaisesRegex(pi.TransferError, "status=12$"):
            pi.transfer_preset(10, "busy", **self.options)
        self.assertEqual(self.port.drain(), job["frames"] - 1)  # frame zero is Home
        job = pi.transfer_preset(10, "MIT", **self.options)
        self.assertGreater(job["frames"], 1)
        self.assertEqual(self.port.drain(), job["frames"] - 1)

    def test_raw_stroke_limit_and_timeout(self):
        # Bypass client validation to reproduce the old 65-stroke transaction.
        session = pi.Session(self.port, None, sequence=65534)
        session.request(pi.CMD_PING)
        self.assertEqual(session.status()["state"], 0)
        session.request(pi.CMD_START_HANDWRITING, struct.pack("<H", 65))
        records = [pi.POINT.pack(i, 40, i) for i in range(65)]
        for offset in range(0, 60, 10):
            session.request(pi.CMD_WRITE_CHUNK, b"".join(records[offset:offset + 10]), offset)
        with self.assertRaisesRegex(pi.TransferError, "status=2$"):
            session.request(pi.CMD_WRITE_CHUNK, b"".join(records[60:]), 60)
        self.assertEqual(len(self.port.sent), 10)
        status = session.status()
        self.assertEqual((status["state"], status["received"]), (1, 60))
        session.request(pi.CMD_WRITE_CHUNK, b"".join(records[60:64]), 60)
        self.assertEqual(session.status()["received"], 64)
        self.assertEqual(self.port.drain(), 0)
        self.assertEqual(session.status()["state"], 0)

    def test_preflight_before_bus_open(self):
        factory = Mock(side_effect=AssertionError("opened bus"))
        for ids in ([1], [0, 2], [0, 1, 0], [0] * 10 + [2], range(65), [0] * 385):
            with self.subTest(count=len(ids)), self.assertRaises(ValueError):
                pi.transfer_points([(1, 2, i) for i in ids], log_dir=self.options["log_dir"],
                                   port_factory=factory)
        factory.assert_not_called()
        self.assertEqual(len(pi.point_bytes([(1, 2, i) for i in range(64)])), 320)

    def test_ui_stroke_budget(self):
        app = Mock(point_busy=False, points_i2c_enabled=True)
        strokes = [([(i, 10)], None) for i in range(65)]
        self.assertFalse(App._queue_point_transfer(app, "too many", strokes, (780, 375)))
        app._start_transfer.assert_not_called()
        self.assertTrue(App._queue_point_transfer(app, "at limit", strokes[:64], (780, 375)))
        self.assertEqual(app._start_transfer.call_args.args[1][-1], (63, 10, 63))

    def test_all_ui_presets_after_planner_error(self):
        with self.assertRaisesRegex(pi.TransferError, "planner error"):
            pi.transfer_points([(32767, 40, 0)], **self.options)
        self.assertEqual(self.port.drain(), 0)
        self.assertEqual(sorted(I2C_PATTERN_CODES.values()), [1, 2, 3, 4, 5, 7, 8, 9, 10])
        for (_, name), preset_id in I2C_PATTERN_CODES.items():
            with self.subTest(name=name):
                job = pi.transfer_preset(preset_id, name, **self.options)
                self.assertGreater(job["frames"], 1)
                self.assertEqual(self.port.drain(), job["frames"] - 1)

    def test_ambiguous_read_stops_after_commit(self):
        read = self.port.read

        def lose_reply():
            reply = read()
            if reply[1] == pi.CMD_COMMIT_HANDWRITING:
                raise OSError("lost reply")
            return reply

        self.port.read = lose_reply
        with self.assertRaisesRegex(pi.TransferError, "lost reply"):
            pi.transfer_points([(40, 40, 0), (80, 47, 0)], **self.options)
        self.assertEqual([f[1] for f in self.port.sent], [1, 3, 4, 5, 6])
        self.assertGreater(self.port.drain(), 0)


if __name__ == "__main__":
    bridge = sys.argv.pop(1)
    unittest.main(verbosity=2)
