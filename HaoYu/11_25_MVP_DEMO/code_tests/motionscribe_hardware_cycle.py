#!/usr/bin/env python3
"""MotionScribe: ONE Hardware preset lifecycle over the team's 64-byte I2C protocol.

Flow: [PING if sequence unknown] -> GET_STATUS(IDLE) -> SELECT_FLASH(0x05)
      -> GET_STATUS until COMPLETED -> ACK_RESULT -> GET_STATUS(IDLE).

No handwritten data, no Happy/MIT, no external PWM control. Stops on I2C
errors; never blindly retries a potentially executed request.

Requires motionscribe_task_completion.py in the SAME directory. This reuses
its tested 64-byte CRC, frame construction, response checks and I2C session.
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from pathlib import Path

from motionscribe_task_completion import (
    Session, LinkError, CMD_PING, CMD_GET_STATUS, CMD_ACK_RESULT,
    packet, crc16, parse_status, STATE_LABELS,
)

CMD_SELECT_FLASH = 0x07
HARDWARE_ID = 0x05


def monitor_and_ack(session: Session, timeout: float, interval: float,
                    startup_grace: float = 2.0, clock=time.monotonic,
                    sleep=time.sleep) -> str:
    start = clock()
    saw_active = False
    last_frames = None
    while clock() - start < timeout:
        poll_start = clock()
        state = session.status()
        task = state['state']
        frames = state['frames']
        if state['motion'] != 0 or task == 5:
            session.record(event='task_error', **state, next_sequence=session.seq)
            print('[FAIL] STM32 reports a task/motion error; NO ACK sent.', flush=True)
            return 'FAIL'
        if task in (2, 3):
            saw_active = True
            if last_frames is not None and frames < last_frames:
                session.record(event='frames_regressed', previous_frames=last_frames,
                               **state, next_sequence=session.seq)
                print('[FAIL] Executed frame count decreased; NO ACK sent.', flush=True)
                return 'FAIL'
            last_frames = frames
        elif task == 4:
            if state['done'] != 1 or frames <= 0:
                session.record(event='bad_completion', **state, next_sequence=session.seq)
                print('[FAIL] COMPLETED has invalid done/frames; NO ACK sent.', flush=True)
                return 'FAIL'
            session.record(event='task_completed', **state, next_sequence=session.seq)
            print(f'[COMPLETE] Hardware: motion=0 done=1 frames={frames}', flush=True)
            session.exchange(CMD_ACK_RESULT)
            session.record(event='ack_success', next_sequence=session.seq)
            final = session.status()
            if final['state'] != 0 or final['motion'] != 0 or final['done'] != 0:
                session.record(event='ack_state_error', **final, next_sequence=session.seq)
                print('[FAIL] ACK accepted, but STM32 did not return to IDLE.', flush=True)
                return 'FAIL'
            session.record(event='run_complete', outcome='PASS', next_sequence=session.seq,
                           final_frames=frames, after_ack_state=final['state'])
            print(f'[PASS] Hardware COMPLETED -> ACK_RESULT -> IDLE; '
                  f'frames={frames}, next_sequence={session.seq}', flush=True)
            return 'PASS'
        elif task == 0:
            # A SELECT_FLASH response can be accepted slightly before the
            # motion task is made observable. Gracefully permit brief IDLE
            # only immediately after the new SELECT_FLASH, not afterward.
            if saw_active or clock() - start > startup_grace:
                session.record(event='unexpected_idle_after_start', **state,
                               next_sequence=session.seq)
                print('[STOP] STM32 returned IDLE without confirmed completion; NO ACK.', flush=True)
                return 'FAIL'
        else:
            session.record(event='unexpected_state', **state, next_sequence=session.seq)
            print(f'[STOP] Unexpected task state {task}; NO ACK.', flush=True)
            return 'FAIL'
        sleep(max(0.0, min(interval - (clock() - poll_start), timeout - (clock() - start))))

    session.record(event='timeout', elapsed_s=clock()-start, next_sequence=session.seq)
    print('[TIMEOUT] Hardware did not reach COMPLETED; NO ACK sent.', flush=True)
    return 'TIMEOUT'


def execute(session: Session, timeout: float, interval: float, ping: bool = True,
            clock=time.monotonic, sleep=time.sleep) -> str:
    if ping:
        print('[STEP 1] PING sequence synchronization', flush=True)
        session.exchange(CMD_PING)
    print('[STEP 2] Verify STM32 is IDLE before selecting Hardware', flush=True)
    initial = session.status()
    if initial['state'] != 0 or initial['motion'] != 0 or initial['done'] != 0:
        session.record(event='preflight_not_idle', **initial,
                       next_sequence=session.seq)
        print('[STOP] STM32 is not IDLE; refusing to start another task.', flush=True)
        return 'NOT_IDLE'
    print('[STEP 3] Send SELECT_FLASH / Hardware ID=0x05', flush=True)
    session.exchange(CMD_SELECT_FLASH, bytes([HARDWARE_ID]))
    session.record(event='hardware_accepted', next_sequence=session.seq)
    print('[STEP 4] Poll GET_STATUS, then ACK_RESULT and confirm IDLE', flush=True)
    return monitor_and_ack(session, timeout, interval, clock=clock, sleep=sleep)


class _FakeMessage:
    def __init__(self, value=b'', read=False):
        self.value = bytes(value)
        self.read = read
    def __bytes__(self):
        return self.value


class _FakeMsg:
    @staticmethod
    def write(address, data):
        assert address == 0x42
        return _FakeMessage(data)
    @staticmethod
    def read(address, size):
        assert address == 0x42 and size == 64
        return _FakeMessage(read=True)


class _FakeBus:
    def __init__(self, statuses):
        self.statuses = statuses
        self.index = 0
        self.last_request = None
        self.commands = []
        self.ack_received = False
        self.selected = False
    def i2c_rdwr(self, msg):
        if not msg.read:
            self.last_request = bytes(msg)
            assert len(self.last_request) == 64
            assert crc16(self.last_request[:62]) == int.from_bytes(self.last_request[62:64], 'little')
            cmd = self.last_request[1]
            self.commands.append(cmd)
            if cmd == CMD_SELECT_FLASH:
                assert self.last_request[6] == 1 and self.last_request[8] == HARDWARE_ID
                self.selected = True
            if cmd == CMD_ACK_RESULT:
                self.ack_received = True
            return
        cmd = self.last_request[1]
        seq = int.from_bytes(self.last_request[2:4], 'little')
        if cmd == CMD_GET_STATUS:
            if self.ack_received:
                state = (0, 0, 0, 0, 0)
            elif not self.selected:
                state = (0, 0, 0, 0, 0)
            else:
                state = self.statuses[min(self.index, len(self.statuses)-1)]
                self.index += 1
            payload = struct.pack('<BBBHI', *state)
        elif cmd == CMD_PING:
            payload = b'\x01'
        else:
            payload = b''
        msg.value = packet(cmd, seq, payload)


def self_test() -> None:
    import io
    assert crc16(b'123456789') == 0x29B1
    assert packet(CMD_SELECT_FLASH, 0, b'\x05')[-2:] == bytes.fromhex('48 a2')
    expected = [CMD_PING, CMD_GET_STATUS, CMD_SELECT_FLASH, CMD_GET_STATUS,
                CMD_GET_STATUS, CMD_GET_STATUS, CMD_ACK_RESULT, CMD_GET_STATUS]
    fake = _FakeBus([(2,0,0,0,0), (3,0,0,0,30), (4,0,1,0,4685)])
    sess = Session(fake, _FakeMsg, io.StringIO(), seq=50, delay=0)
    assert execute(sess, timeout=10, interval=0, clock=time.monotonic, sleep=lambda _:None) == 'PASS'
    assert fake.commands == expected, (fake.commands, expected)
    assert sess.seq == (50 + len(expected))
    other = _FakeBus([(0,0,0,0,0)])
    s2 = Session(other, _FakeMsg, io.StringIO(), seq=100, delay=0)
    class FastClock:
        def __init__(self): self.t = -1.0
        def __call__(self):
            self.t += 1.0
            return self.t
    assert execute(s2, timeout=10, interval=0, clock=FastClock(), sleep=lambda _:None) == 'FAIL'
    assert CMD_ACK_RESULT not in other.commands
    print('[SELF-TEST] 64-byte frames, Hardware lifecycle, ACK and IDLE checks: PASS')


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Run ONE Hardware -> COMPLETED -> ACK_RESULT -> IDLE test (no other presets).')
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--address', type=lambda s: int(s, 0), default=0x42)
    ap.add_argument('--seq', type=lambda s: int(s, 0), help='Exact next sequence; omit for PING sync')
    ap.add_argument('--interval', type=float, default=0.5)
    ap.add_argument('--timeout', type=float, default=600)
    ap.add_argument('--read-delay', type=float, default=0.05)
    ap.add_argument('--log', type=Path, help='New JSONL filename (required for live test)')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args(argv)
    if args.self_test:
        self_test()
        return 0
    if args.log is None:
        ap.error('--log is required')
    if not (0 <= args.seq <= 65535 if args.seq is not None else True):
        ap.error('--seq must fit uint16')
    if not (0.1 <= args.interval <= 60 and 1 <= args.timeout <= 86400):
        ap.error('--interval must be 0.1..60 and --timeout must be 1..86400')
    if not (0x08 <= args.address <= 0x77):
        ap.error('Invalid I2C address')
    from smbus2 import SMBus, i2c_msg
    sequence = args.seq if args.seq is not None else (time.monotonic_ns() & 0xFFFF)
    try:
        with args.log.open('x', encoding='utf-8') as log, SMBus(args.bus) as bus:
            session = Session(bus, i2c_msg, log, seq=sequence,
                              delay=args.read_delay, address=args.address)
            session.record(event='start', mode='hardware_cycle', initial_sequence=sequence,
                           sequence_mode='explicit' if args.seq is not None else 'ping_sync',
                           address=f'0x{args.address:02X}', pwm_disabled_required=True)
            try:
                result = execute(session, args.timeout, args.interval,
                                 ping=(args.seq is None))
            except KeyboardInterrupt:
                session.record(event='interrupted', next_sequence=session.seq)
                print('[STOP] Interrupted; preserve log and synchronize before retry.', file=sys.stderr)
                return 130
            except (OSError, LinkError, ValueError) as exc:
                session.record(event='failure', error=str(exc), next_sequence=session.seq)
                print(f'[FAIL] {exc}\n[STOP] Do not automatically retry or reset STM32.', file=sys.stderr)
                return 1
            session.record(event='final', outcome=result, next_sequence=session.seq)
            return 0 if result == 'PASS' else 2
    except FileExistsError:
        print(f'[ERROR] Log already exists: {args.log}; choose a new filename.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
