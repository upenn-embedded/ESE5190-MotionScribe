#!/usr/bin/env python3
"""Upload ordered handwriting or select an STM32 preset using 64-byte I2C frames.

Hardware access begins only when a transfer opens RawI2C. A successful ACK
confirms plan publication. The arm may still be replaying the drawing.
"""
from __future__ import annotations

import argparse
import json
import os
import struct
import time
from pathlib import Path

FRAME_SIZE = 64
I2C_SLAVE = 0x0703
ADDRESS = 0x42
VERSION = 0x01
CMD_PING = 0x01
CMD_GET_STATUS = 0x03
CMD_START_HANDWRITING = 0x04
CMD_WRITE_CHUNK = 0x05
CMD_COMMIT_HANDWRITING = 0x06
CMD_SELECT_FLASH = 0x07
CMD_ACK_RESULT = 0x0B
MAX_POINTS = 384  # STM32 RX_POINTS
MAX_STROKES = 64  # STM32 STROKE_LIMIT
MAX_CHUNK_POINTS = 10  # 10 * 5 bytes <= 54-byte frame payload
POINT = struct.Struct('<hhB')
STATUS = struct.Struct('<BBBHI')
STATES = {0: 'IDLE', 1: 'RECEIVING', 2: 'PLANNING', 3: 'EXECUTING', 4: 'COMPLETED', 5: 'ERROR'}


class TransferError(RuntimeError):
    """Stop immediately: remote may have accepted the last request."""


def crc16(data: bytes) -> int:
    result = 0xFFFF
    for byte in data:
        result ^= byte << 8
        for _ in range(8):
            result = ((result << 1) ^ (0x1021 if result & 0x8000 else 0)) & 0xFFFF
    return result


def make_frame(command: int, sequence: int, payload: bytes = b'', offset: int = 0) -> bytes:
    payload = bytes(payload)
    if len(payload) > 54:
        raise ValueError('Payload exceeds 54 bytes')
    if not 0 <= command <= 255 or not 0 <= sequence <= 65535 or not 0 <= offset <= 65535:
        raise ValueError('Invalid command, sequence, or point offset')
    buf = bytearray(FRAME_SIZE)
    buf[0], buf[1] = VERSION, command
    struct.pack_into('<HH', buf, 2, sequence, offset)
    buf[6] = len(payload)
    buf[8:8 + len(payload)] = payload
    struct.pack_into('<H', buf, 62, crc16(buf[:62]))
    return bytes(buf)


def unpack_reply(raw: bytes, command: int, sequence: int, offset: int = 0) -> dict:
    if len(raw) != FRAME_SIZE:
        raise TransferError(f'RX length {len(raw)} != 64')
    checksum = struct.unpack_from('<H', raw, 62)[0]
    if crc16(raw[:62]) != checksum:
        raise TransferError('STM32 reply CRC16 mismatch')
    if raw[0] != VERSION or raw[1] != command:
        raise TransferError('STM32 reply version/command mismatch')
    if struct.unpack_from('<H', raw, 2)[0] != sequence:
        raise TransferError('STM32 reply sequence mismatch (may be stale)')
    if struct.unpack_from('<H', raw, 4)[0] != offset:
        raise TransferError('STM32 reply point-offset mismatch')
    if raw[6] > 54:
        raise TransferError('STM32 reply payload length invalid')
    return {'command': command, 'seq': sequence, 'offset': offset, 'status': raw[7],
            'payload': raw[8:8 + raw[6]], 'crc_ok': True}


def point_bytes(points) -> bytes:
    """points: iterable[(x pixel, y pixel, zero-based stroke_id)]."""
    output = bytearray()
    previous = 0
    for index, triple in enumerate(points):
        if len(triple) != 3:
            raise ValueError(f'point {index} needs x,y,stroke_id')
        x, y, stroke = triple
        if not all(isinstance(v, (int, float)) for v in (x, y, stroke)):
            raise ValueError(f'point {index} is not numeric')
        if not (0 <= stroke < MAX_STROKES and float(stroke).is_integer()):
            raise ValueError(f'point {index}: STM32 stroke ID must be 0..{MAX_STROKES - 1}')
        if (index == 0 and stroke != 0) or stroke not in (previous, previous + 1):
            raise ValueError(f'point {index}: stroke IDs must start at 0 and advance by one')
        previous = int(stroke)
        xi, yi = round(x), round(y)
        if not (-32768 <= xi <= 32767 and -32768 <= yi <= 32767):
            raise ValueError(f'Coordinate out of int16 range: {xi},{yi}')
        output += POINT.pack(xi, yi, int(stroke))
    return bytes(output)


def status_payload(payload: bytes) -> dict:
    if len(payload) != STATUS.size:
        raise TransferError(f'GET_STATUS requires 9 bytes, got {len(payload)}')
    state, motion, done, received, frames = STATUS.unpack(payload)
    return {'state': state, 'name': STATES.get(state, f'UNKNOWN_{state}'),
            'motion': motion, 'done': done, 'received': received, 'frames': frames}


class RawI2C:
    def __init__(self, bus=1, address=ADDRESS):
        import fcntl  # Linux only. Mock ports never open a device.
        self.fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
        except Exception:
            os.close(self.fd)
            raise

    def write(self, data):
        n = os.write(self.fd, data)
        if n != len(data):
            raise OSError(f'Short write {n}/{len(data)}')

    def read(self):
        data = os.read(self.fd, 64)
        if len(data) != 64:
            raise OSError(f'Short read {len(data)}/64')
        return data

    def __enter__(self):
        return self

    def __exit__(self, *args):
        os.close(self.fd)


class Session:
    def __init__(self, port, logfile, sequence=None, read_delay=0.06):
        self.port = port
        self.logfile = logfile
        self.sequence = (time.monotonic_ns() & 65535) if sequence is None else sequence
        self.read_delay = read_delay

    def event(self, **kwargs):
        if self.logfile:
            self.logfile.write(json.dumps({'timestamp': time.time(), **kwargs}) + '\n')
            self.logfile.flush()

    def request(self, command, payload=b'', offset=0):
        seq = self.sequence
        frame = make_frame(command, seq, payload, offset)
        self.event(direction='tx', cmd=command, seq=seq, offset=offset, payload=bytes(payload).hex(), frame=frame.hex())
        print(f'[POINT TX] cmd=0x{command:02X} seq={seq} offset={offset} payload={len(payload)}', flush=True)
        try:
            self.port.write(frame)
            self.event(event='write_complete', seq=seq, cmd=command)
            # A successful write may have executed; never auto-retry failed reads.
            self.sequence = (self.sequence + 1) & 65535
            time.sleep(self.read_delay)
            raw = self.port.read()
        except OSError as exc:
            self.event(event='bus_error', cmd=command, seq=seq, error=str(exc))
            raise TransferError(f'I2C transaction failed cmd=0x{command:02X}, seq={seq}: {exc}') from exc
        self.event(direction='rx', cmd=command, seq=seq, frame=raw.hex())
        reply = unpack_reply(raw, command, seq, offset)
        self.event(event='reply', cmd=command, seq=seq, status=reply['status'], crc_ok=True)
        if reply['status'] != 0:
            raise TransferError(f'STM32 rejected cmd=0x{command:02X} seq={seq}, status={reply["status"]}')
        return reply

    def status(self):
        reply = self.request(CMD_GET_STATUS)
        st = status_payload(reply['payload'])
        self.event(event='status', **st)
        print(f'[POINT STATUS] {st["name"]} motion={st["motion"]} done={st["done"]} '
              f'points={st["received"]} frames={st["frames"]}', flush=True)
        return st


def transfer_points(points, source='ui', bus=1, address=ADDRESS, timeout=600,
                    interval=1.5, log_dir=None, port_factory=RawI2C):
    """Send one complete drawing and wait for ACK -> IDLE; abort safely on faults.

    Workflow: PING, GET_STATUS(IDLE), START_HANDWRITING, WRITE_CHUNK x N,
    COMMIT_HANDWRITING, GET_STATUS until COMPLETED, ACK_RESULT, GET_STATUS(IDLE).
    No SELECT_FLASH or secondary payload data. Does not write again after an
    ambiguous read/write exception.
    """
    points = list(points)
    if not 1 <= len(points) <= MAX_POINTS:
        raise ValueError(f'STM32 accepts 1..{MAX_POINTS} input points, got {len(points)}')
    encoded = point_bytes(points)
    def upload(session):
        session.request(CMD_START_HANDWRITING, struct.pack('<H', len(points)))
        for offset in range(0, len(points), MAX_CHUNK_POINTS):
            chunk = encoded[offset * 5: min(offset + MAX_CHUNK_POINTS, len(points)) * 5]
            session.request(CMD_WRITE_CHUNK, chunk, offset=offset)
        session.request(CMD_COMMIT_HANDWRITING)

    return _run_task(upload, source, len(points), len({p[2] for p in points}), None,
                     bus, address, timeout, interval, log_dir, port_factory)


def transfer_preset(preset_id, source, bus=1, address=ADDRESS, timeout=600,
                    interval=1.5, log_dir=None, port_factory=RawI2C):
    def select(session):
        session.request(CMD_SELECT_FLASH, bytes([preset_id]))

    return _run_task(select, source, 0, 0, preset_id, bus, address, timeout,
                     interval, log_dir, port_factory)


def _run_task(submit, source, point_count, stroke_count, preset_id, bus, address,
              timeout, interval, log_dir, port_factory):
    if not (0.1 <= interval <= 60):
        raise ValueError('interval must be between 0.1 and 60 seconds')
    target = Path(log_dir or (Path.home() / 'raspberry_test' / 'point_transfer_logs'))
    target.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    safe_source = ''.join(c if c.isalnum() or c in '-_' else '_' for c in source)[:50]
    log = target / f'{stamp}_{time.time_ns() % 1000000:06d}_{safe_source}.jsonl'
    with log.open('x', encoding='utf-8') as f:
        with port_factory(bus, address) as port:
            s = Session(port, f)
            s.event(event='begin', source=source, points=point_count, stroke_count=stroke_count, preset_id=preset_id)
            try:
                s.request(CMD_PING)  # STM32 protocol's sequence synchronization mechanism
                before = s.status()
                if before['state'] != 0 or before['motion'] != 0:
                    raise TransferError(f'STM32 not IDLE before upload: {before}')
                submit(s)
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    st = s.status()
                    if st['motion'] or st['state'] == 5:
                        raise TransferError(f'STM32 planner error: {st}')
                    if preset_id is not None and st['state'] == 6:
                        if st['done'] or st['frames']:
                            raise TransferError(f'Unexpected capture status: {st}')
                        result = dict(source=source, preset_id=preset_id, status='CAPTURED', log=str(log))
                        s.event(event='capture', **result)
                        return result
                    if st['state'] == 4:
                        if st['done'] != 1:
                            raise TransferError(f'COMPLETED without done=1: {st}')
                        s.request(CMD_ACK_RESULT)
                        final = s.status()
                        # ACK may retain done/frames from the last task; do not demand zero.
                        if final['state'] != 0 or final['motion'] != 0:
                            raise TransferError(f'ACK did not restore IDLE: {final}')
                        result = {'source': source, 'points': point_count, 'preset_id': preset_id, 'frames': st['frames'],
                                  'status': 'PASS', 'next_sequence': s.sequence, 'log': str(log)}
                        s.event(event='pass', **result)
                        print(f'[POINT PASS] {source}: {point_count} points, {st["frames"]} frames; '
                              f'planner ACK received; replay may still be active', flush=True)
                        return result
                    if st['state'] not in (1, 2, 3):
                        raise TransferError(f'Unexpected state after COMMIT: {st}')
                    time.sleep(interval)
                raise TransferError(f'TIMEOUT after {timeout}s; do not re-submit automatically')
            except Exception as exc:
                s.event(event='failure', error=str(exc), next_sequence=s.sequence,
                        action='STOP; inspect STM32 state and sequence before retry')
                raise


def self_test():
    assert crc16(b'123456789') == 0x29B1
    assert len(make_frame(CMD_WRITE_CHUNK, 1, b'\x00' * 50)) == 64
    assert len(point_bytes([(123, 456, 0), (3, 9, 1)])) == 10
    assert point_bytes([(123, 456, 0)]) == struct.pack('<hhB', 123, 456, 0)
    assert make_frame(7, 0, b'\x05').hex(' ').endswith('48 a2')
    status = status_payload(struct.pack('<BBBHI', 4, 0, 1, 329, 4685))
    assert status['state'] == 4 and status['frames'] == 4685
    class FakePort:
        def __init__(self, *_):
            self.tx = []
            self.last = None
            self.polls = 0
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def write(self, data):
            self.tx.append(bytes(data)); self.last = bytes(data)
        def read(self):
            cmd = self.last[1]
            seq = int.from_bytes(self.last[2:4], 'little')
            offset = int.from_bytes(self.last[4:6], 'little')
            payload = b''
            if cmd == CMD_GET_STATUS:
                self.polls += 1
                state = 0 if self.polls == 1 or self.polls >= 4 else (3 if self.polls == 2 else 4)
                payload = struct.pack('<BBBHI', state, 0, int(state == 4), 0, 4685 if state >= 3 else 0)
            return make_frame(cmd, seq, payload, offset)
    import tempfile
    with tempfile.TemporaryDirectory() as temp:
        fake = FakePort()
        result = transfer_points([(1,2,0), (9,7,0), (15,17,1)], source='self_test', interval=0.1,
                                 timeout=5, log_dir=temp, port_factory=lambda *_: fake)
        cmds = [f[1] for f in fake.tx]
        assert cmds == [1,3,4,5,6,3,3,11,3], cmds
        assert result['status'] == 'PASS'
        fake = FakePort()
        result = transfer_preset(5, 'hardware', interval=0.1, log_dir=temp, port_factory=lambda *_: fake)
        assert [frame[1] for frame in fake.tx] == [1, 3, 7, 3, 3, 11, 3]
        assert fake.tx[2][6:9] == bytes([1, 0, 5])
        assert result['status'] == 'PASS'
        class CapturePort(FakePort):
            def read(self):
                if self.last[1] == CMD_GET_STATUS and self.polls == 1:
                    seq = int.from_bytes(self.last[2:4], 'little')
                    return make_frame(CMD_GET_STATUS, seq, STATUS.pack(6, 0, 0, 0, 0))
                return super().read()
        fake = CapturePort()
        result = transfer_preset(5, 'capture', log_dir=temp, port_factory=lambda *_: fake)
        assert result['status'] == 'CAPTURED'
        assert [frame[1] for frame in fake.tx] == [1, 3, 7, 3]
    print('[SELF-TEST] CRC / 64-byte / 5-byte points / complete task lifecycle: PASS')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--self-test', action='store_true')
    args = p.parse_args()
    if args.self_test:
        self_test()
    else:
        p.error('This module is imported by the UI; --self-test is the only standalone operation')
