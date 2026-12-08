#!/usr/bin/env python3
"""MotionScribe: verify an EXISTING STM32 task, acknowledge completion, and log.

This tool deliberately does not send SELECT_FLASH, modify motion control, or
start a new drawing. Uses the team's 64-byte I2C protocol v1.0.

Usage on the Raspberry Pi:
  .venv_sys/bin/python motionscribe_task_completion.py --self-test
  .venv_sys/bin/python motionscribe_task_completion.py --log hardware-completion.jsonl
  .venv_sys/bin/python motionscribe_task_completion.py --seq 123 --log hardware-completion-123.jsonl  # only if STM32 expects 123

When --seq is omitted, a PING with a fresh sequence value is used to
synchronize the session as described by the team's protocol/test harness.
The STM32 must be running and no other master-side I2C program may be active.
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from pathlib import Path

ADDRESS = 0x42
FRAME_SIZE = 64
CMD_PING = 0x01
CMD_GET_STATUS = 0x03
CMD_ACK_RESULT = 0x0B
VERSION = 0x01
STATUS_LABELS = {0: 'SUCCESS', 12: 'BUSY', 13: 'INVALID_ID', 14: 'INVALID_STATE',
                 32: 'FORMAT', 33: 'CHECKSUM', 34: 'SEQUENCE', 35: 'OFFSET', 36: 'UNAVAILABLE'}
STATE_LABELS = {0: 'IDLE', 1: 'RECEIVING', 2: 'PLANNING', 3: 'EXECUTING',
                4: 'COMPLETED', 5: 'ERROR'}


class LinkError(RuntimeError):
    pass


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def packet(command: int, seq: int, payload: bytes = b'', offset: int = 0) -> bytes:
    payload = bytes(payload)
    if not 0 <= command <= 255 or not 0 <= seq <= 65535 or not 0 <= offset <= 65535:
        raise ValueError('Invalid command, sequence, or offset')
    if len(payload) > 54:
        raise ValueError('Payload must not exceed 54 bytes')
    raw = bytearray(FRAME_SIZE)
    raw[0] = VERSION
    raw[1] = command
    struct.pack_into('<HH', raw, 2, seq, offset)
    raw[6] = len(payload)
    raw[7] = 0
    raw[8:8+len(payload)] = payload
    struct.pack_into('<H', raw, 62, crc16(raw[:62]))
    return bytes(raw)


def parse_response(raw: bytes, cmd: int, seq: int) -> dict:
    if len(raw) != FRAME_SIZE:
        raise LinkError(f'Response must be 64 bytes, got {len(raw)}')
    received_crc = int.from_bytes(raw[62:64], 'little')
    expected_crc = crc16(raw[:62])
    if received_crc != expected_crc:
        raise LinkError(f'CRC mismatch: received 0x{received_crc:04X}, expected 0x{expected_crc:04X}')
    if raw[0] != VERSION:
        raise LinkError(f'Version mismatch: {raw[0]}')
    if raw[1] != cmd:
        raise LinkError(f'Command mismatch: received 0x{raw[1]:02X}, expected 0x{cmd:02X}')
    received_seq = int.from_bytes(raw[2:4], 'little')
    if received_seq != seq:
        raise LinkError(f'Sequence mismatch: received {received_seq}, expected {seq}')
    if raw[6] > 54:
        raise LinkError(f'Invalid payload length: {raw[6]}')
    return {'command': raw[1], 'sequence': received_seq, 'status': raw[7],
            'payload': raw[8:8+raw[6]], 'crc': True, 'raw': raw}


def parse_status(payload: bytes) -> dict:
    if len(payload) != 9:
        raise LinkError(f'GET_STATUS payload must be 9 bytes, received {len(payload)}')
    state, motion, done, received, frames = struct.unpack('<BBBHI', payload)
    return {'state': state, 'state_label': STATE_LABELS.get(state, f'UNKNOWN_{state}'),
            'motion': motion, 'done': done, 'received': received, 'frames': frames}


class Session:
    def __init__(self, bus, i2c_msg, log, seq, delay=0.05, address=ADDRESS):
        self.bus = bus
        self.i2c_msg = i2c_msg
        self.log = log
        self.seq = seq
        self.delay = delay
        self.address = address

    def record(self, **fields):
        self.log.write(json.dumps({'timestamp': time.time(), **fields}, ensure_ascii=False) + '\n')
        self.log.flush()

    def exchange(self, cmd: int, payload: bytes = b'') -> dict:
        seq = self.seq
        tx = packet(cmd, seq, payload)
        self.record(direction='tx', command=cmd, sequence=seq, payload=payload.hex(' '),
                    bytes=len(tx), frame=tx.hex())
        print(f'[TX] cmd=0x{cmd:02X} seq={seq} bytes=64 CRC=0x{int.from_bytes(tx[62:], "little"):04X}', flush=True)
        try:
            self.bus.i2c_rdwr(self.i2c_msg.write(self.address, tx))
            self.record(event='write_complete', command=cmd, sequence=seq)
            time.sleep(max(0.0, self.delay))
            msg = self.i2c_msg.read(self.address, 64)
            self.bus.i2c_rdwr(msg)
            rx = bytes(msg)
        except OSError as exc:
            self.record(event='bus_error', command=cmd, sequence=seq,
                        error=str(exc), action='STOP; do not resend or reset without synchronization')
            raise LinkError(f'I2C transaction failed for cmd=0x{cmd:02X}, seq={seq}: {exc}') from exc
        self.record(direction='rx', command=cmd, sequence=seq, bytes=len(rx), frame=rx.hex())
        try:
            reply = parse_response(rx, cmd, seq)
        except LinkError as exc:
            self.record(event='validation_error', command=cmd, sequence=seq, error=str(exc))
            raise
        self.record(event='response_valid', command=cmd, sequence=seq,
                    status=reply['status'], crc=True, match=True,
                    payload=reply['payload'].hex(' '))
        print(f'[RX] cmd=0x{cmd:02X} seq={seq} status={reply["status"]} '
              f'CRC=OK payload={reply["payload"].hex(" ") or "(empty)"}', flush=True)
        if reply['status'] != 0:
            raise LinkError(f'STM32 returned status={reply["status"]} '
                            f'({STATUS_LABELS.get(reply["status"], "APPLICATION_ERROR")}) '
                            f'for cmd=0x{cmd:02X} seq={seq}')
        # Move forward only after verified reply; after any ambiguity stop entirely.
        self.seq = (seq + 1) & 0xFFFF
        return reply

    def status(self) -> dict:
        raw = self.exchange(CMD_GET_STATUS)
        status = parse_status(raw['payload'])
        self.record(event='status', **status)
        print('[STATUS] {state_label}({state}) motion={motion} done={done} '
              'received={received} frames={frames}'.format(**status), flush=True)
        return status


def run_monitor(session: Session, timeout=600., interval=0.5, do_ack=True, clock=time.monotonic):
    started = clock()
    initial = True
    while True:
        poll_start = clock()
        if poll_start - started >= timeout:
            session.record(event='timeout', elapsed_s=clock()-started, next_sequence=session.seq)
            print('[TIMEOUT] Monitoring period exceeded; NO ACK sent.', flush=True)
            return 'TIMEOUT'
        current = session.status()
        state = current['state']
        if initial and state == 0:
            session.record(event='stopped_initial_idle', next_sequence=session.seq)
            print('[STOP] STM32 is IDLE on the first query. Previous Hardware completion '
                  'cannot be inferred; NO ACK sent.', flush=True)
            return 'IDLE_NO_TASK'
        initial = False
        if current['motion'] != 0 or state == 5:
            session.record(event='task_error', next_sequence=session.seq, **current)
            print('[FAIL] STM32 reports motion error / ERROR; NO ACK sent.', flush=True)
            return 'FAIL'
        if state == 4:
            if current['done'] != 1 or current['frames'] <= 0:
                session.record(event='inconsistent_completion', next_sequence=session.seq, **current)
                print('[FAIL] COMPLETED without done=1 and frames>0; NO ACK sent.', flush=True)
                return 'FAIL'
            session.record(event='task_completed', next_sequence=session.seq, **current)
            print('[COMPLETE] STM32 reports COMPLETED / motion=0 / done=1.', flush=True)
            if not do_ack:
                session.record(event='monitor_only_complete', next_sequence=session.seq)
                return 'COMPLETED_NO_ACK'
            reply = session.exchange(CMD_ACK_RESULT)
            session.record(event='ack_success', status=reply['status'], next_sequence=session.seq)
            after = session.status()
            if after['state'] != 0 or after['motion'] != 0:
                session.record(event='ack_state_error', next_sequence=session.seq, **after)
                print('[FAIL] ACK accepted but STM32 did not return to IDLE.', flush=True)
                return 'FAIL'
            session.record(event='run_complete', outcome='PASS', next_sequence=session.seq,
                           final_frames=current['frames'], after_ack_state=after['state'])
            print(f'[PASS] ACK_RESULT accepted; STM32 returned to IDLE. '
                  f'Frames={current["frames"]}; next_sequence={session.seq}', flush=True)
            return 'PASS'
        if state not in (2, 3):
            session.record(event='unexpected_state', next_sequence=session.seq, **current)
            print(f'[STOP] Unexpected state {state}; NO ACK sent.', flush=True)
            return 'FAIL'
        remaining = max(0., timeout - (clock() - started))
        spacing = max(0., interval - (clock() - poll_start))
        time.sleep(min(remaining, spacing))


def self_test():
    assert crc16(b'123456789') == 0x29B1
    frame = packet(7, 0, b'\x05')
    assert len(frame) == 64 and frame[-2:] == b'\x48\xA2'
    p = bytearray(packet(CMD_GET_STATUS, 5, struct.pack('<BBBHI', 4, 0, 1, 0, 4685)))
    decoded = parse_response(bytes(p), CMD_GET_STATUS, 5)
    assert parse_status(decoded['payload'])['frames'] == 4685
    try:
        parse_response(bytes(p), CMD_GET_STATUS, 6)
    except LinkError:
        pass
    else:
        raise AssertionError('Sequence mismatch not detected')
    print('[SELF-TEST] CRC, 64-byte frame, response validation, status parsing: PASS')


def main(argv=None):
    ap = argparse.ArgumentParser(description='Monitor existing STM32 task, then ACK and confirm IDLE; never starts a task.')
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--address', type=lambda x: int(x, 0), default=ADDRESS)
    ap.add_argument('--seq', type=int, help='Next valid request sequence; omit to use PING synchronization')
    ap.add_argument('--log', type=Path, help='New .jsonl log filename (must not already exist)')
    ap.add_argument('--interval', type=float, default=0.5)
    ap.add_argument('--timeout', type=float, default=600)
    ap.add_argument('--read-delay', type=float, default=0.05)
    ap.add_argument('--monitor-only', action='store_true', help='Observe COMPLETED, do not send ACK')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args(argv)
    if args.self_test:
        self_test()
        return 0
    if args.log is None:
        ap.error('--log is required')
    if not 0.1 <= args.interval <= 60 or not 1 <= args.timeout <= 86400:
        ap.error('Invalid interval/timeout')
    if not 0 <= args.address <= 0x7f:
        ap.error('Invalid address')
    if args.seq is not None and not 0 <= args.seq <= 65535:
        ap.error('Sequence must fit uint16')
    from smbus2 import SMBus, i2c_msg
    # The team's run.py uses a random PING sequence when the next sequence is
    # unknown, then increments after verifying the PING reply.
    initial_seq = args.seq if args.seq is not None else (time.monotonic_ns() & 0xffff)
    try:
        with args.log.open('x', encoding='utf-8') as log:
            with SMBus(args.bus) as bus:
                session = Session(bus, i2c_msg, log, initial_seq, args.read_delay, args.address)
                session.record(event='start', initial_sequence=initial_seq,
                               sequence_mode='explicit' if args.seq is not None else 'ping_sync',
                               timeout_s=args.timeout, interval_s=args.interval,
                               address=f'0x{args.address:02X}', pwm_disabled_required=True)
                try:
                    if args.seq is None:
                        session.exchange(CMD_PING)
                    outcome = run_monitor(session, args.timeout, args.interval, not args.monitor_only)
                    session.record(event='final', outcome=outcome, next_sequence=session.seq)
                except KeyboardInterrupt:
                    session.record(event='interrupted', next_sequence=session.seq)
                    print('[STOP] Interrupted. Preserve log; do not blindly resend.', file=sys.stderr)
                    return 130
                except (LinkError, OSError, ValueError) as exc:
                    session.record(event='failure', error=str(exc), next_sequence=session.seq)
                    print(f'[FAIL] {exc}\n[STOP] Preserve logs; do not reset or blindly retry.', file=sys.stderr)
                    return 1
                return 0 if outcome == 'PASS' else 2
    except FileExistsError:
        print(f'[ERROR] Log file already exists: {args.log}. Choose a new name.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
