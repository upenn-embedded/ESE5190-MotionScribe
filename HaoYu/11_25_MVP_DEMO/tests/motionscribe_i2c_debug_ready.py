#!/usr/bin/env python3
"""MotionScribe v1.0 DEBUG: STM32F411RE 64-byte I2C preset control and readback.

Based on the team's 'Raspberry Pi ↔ STM32 I2C Protocol & Integration Test'.
No manual-handwriting transfer implemented here. No motor PWM is driven.

Usage:
  python3 motionscribe_i2c.py hardware --dry-run
  python3 motionscribe_i2c.py --ping
  python3 motionscribe_i2c.py hardware --sequence 0
  python3 motionscribe_i2c.py --get-status --sequence 1

DEBUG: Reports exactly whether a timeout occurs on OPEN, WRITE or READ.
The [I2C TX] header is printed BEFORE hardware transmission.

Note: the remote STM32 owns sequence state; restarting this script DOES NOT reset
that state. Supply the appropriate --sequence on subsequent independent runs.
"""
import argparse
import fcntl
import os
import time

I2C_SLAVE = 0x0703
ADDRESS = 0x42
FRAME_SIZE = 64
VERSION = 0x01
CMD_PING = 0x01
CMD_GET_VERSION = 0x02
CMD_GET_STATUS = 0x03
CMD_SELECT_FLASH = 0x07
CMD_CANCEL = 0x0C  # NOT pause/resume

PATTERNS = {
    'happy': 0x01, 'angry': 0x02, 'thinking': 0x03,
    'nano': 0x04, 'hardware': 0x05, 'robot': 0x07,
    'upenn': 0x08, 'yale': 0x09, 'mit': 0x0A,
}
STATUS_LABELS = {0: 'SUCCESS', 32: 'FORMAT', 33: 'CHECKSUM',
                 34: 'SEQUENCE', 35: 'OFFSET', 36: 'UNAVAILABLE'}


class ProtocolError(Exception):
    """Invalid or rejected application-level response."""


def crc16_ccitt_false(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def build_frame(command, payload=b'', sequence=0, offset=0):
    """Build exactly 64 bytes; no magic header; CRC over bytes [0:62]."""
    payload = bytes(payload)
    if not 0 <= command <= 255:
        raise ValueError('Command must fit in uint8')
    if len(payload) > 54:
        raise ValueError('Payload exceeds 54 bytes')
    if not 0 <= sequence <= 65535 or not 0 <= offset <= 65535:
        raise ValueError('Sequence and offset must fit uint16')
    frame = bytearray(FRAME_SIZE)
    frame[0] = VERSION
    frame[1] = command
    frame[2:4] = sequence.to_bytes(2, 'little')
    frame[4:6] = offset.to_bytes(2, 'little')
    frame[6] = len(payload)
    frame[7] = 0
    frame[8:8 + len(payload)] = payload
    frame[62:64] = crc16_ccitt_false(frame[:62]).to_bytes(2, 'little')
    return bytes(frame)


def decode_response(data, expected_command=None, expected_sequence=None):
    """Reject stale/mismatched frames; return parsed response (including status)."""
    data = bytes(data)
    if len(data) != FRAME_SIZE:
        raise ProtocolError(f'Response length {len(data)} != 64')
    actual_crc = int.from_bytes(data[62:64], 'little')
    computed_crc = crc16_ccitt_false(data[:62])
    if actual_crc != computed_crc:
        raise ProtocolError(f'CRC mismatch: received 0x{actual_crc:04X}, expected 0x{computed_crc:04X}')
    if data[0] != VERSION:
        raise ProtocolError(f'Unexpected protocol version: 0x{data[0]:02X}')
    payload_len = data[6]
    if payload_len > 54:
        raise ProtocolError(f'Invalid response payload length: {payload_len}')
    cmd = data[1]
    seq = int.from_bytes(data[2:4], 'little')
    if expected_command is not None and cmd != expected_command:
        raise ProtocolError(f'Stale/other response command: 0x{cmd:02X}, expected 0x{expected_command:02X}')
    if expected_sequence is not None and seq != expected_sequence:
        raise ProtocolError(f'Stale/other response sequence: {seq}, expected {expected_sequence}')
    return {
        'command': cmd, 'sequence': seq,
        'offset': int.from_bytes(data[4:6], 'little'),
        'status': data[7], 'status_label': STATUS_LABELS.get(data[7], f'APP_STATUS_{data[7]}'),
        'payload': data[8:8 + payload_len], 'raw': data,
    }


class LinuxI2CPort:
    """Raw 64-byte Linux I2C write/read; independent transactions with STOP."""
    def __init__(self, bus=1, address=ADDRESS):
        if not 0x08 <= address <= 0x77:
            raise ValueError('Invalid 7-bit I2C address')
        self.fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
        except BaseException:
            os.close(self.fd)
            raise

    def write(self, data):
        count = os.write(self.fd, data)
        if count != len(data):
            raise OSError(f'Incomplete I2C write: {count}/{len(data)}')

    def read(self, length=FRAME_SIZE):
        data = os.read(self.fd, length)
        if len(data) != length:
            raise OSError(f'Incomplete I2C read: {len(data)}/{length}')
        return data

    def close(self):
        os.close(self.fd)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class I2CFrameSender:
    """Stateful 64-byte request/response sender. No unsafe automatic write retry."""
    def __init__(self, bus_id=1, address=ADDRESS, sequence=0,
                 initial_delay=0.05, read_timeout=0.7, poll_interval=0.05,
                 port_factory=LinuxI2CPort):
        if not 0 <= sequence <= 65535:
            raise ValueError('Sequence must fit uint16')
        self.bus_id = bus_id
        self.address = address
        self.sequence = sequence
        self.initial_delay = initial_delay
        self.read_timeout = read_timeout
        self.poll_interval = poll_interval
        self.port_factory = port_factory

    def request(self, command, payload=b'', offset=0):
        """Send one 64-byte request, then verify one 64-byte response.

        Writes are NEVER retried automatically: STM32 may have accepted a
        request even if a response times out. A read cannot prove execution.
        Keep API compatible with the touchscreen UI's I2CFrameSender use.
        """
        seq = self.sequence
        frame = build_frame(command, payload, seq, offset)
        print(f'[I2C TX] address=0x{self.address:02X} cmd=0x{command:02X} '
              f'seq={seq} payload={bytes(payload).hex(" ") or "(empty)"} '
              f'CRC=0x{int.from_bytes(frame[62:], "little"):04X} bytes=64 '
              '(PREPARED; write not yet verified)', flush=True)

        path = f'/dev/i2c-{self.bus_id}'
        print(f'[DEBUG][OPEN] Opening {path}, slave=0x{self.address:02X}', flush=True)
        try:
            port_context = self.port_factory(self.bus_id, self.address)
        except OSError as exc:
            print(f'[DEBUG][OPEN] FAILED: {exc}', flush=True)
            raise
        print('[DEBUG][OPEN] OK', flush=True)

        with port_context as port:
            started = time.monotonic()
            print('[DEBUG][WRITE] START 64-byte raw I2C write', flush=True)
            try:
                port.write(frame)
            except OSError as exc:
                took_ms = (time.monotonic() - started) * 1000.0
                print(f'[DEBUG][WRITE] FAILED after {took_ms:.1f} ms: {exc}', flush=True)
                print('[WARN] 64-byte WRITE was not confirmed; investigate '
                      'STM32 I2C slave receive/ACK and SDA/SCL. '
                      'Do not assume STM32 accepted the frame.', flush=True)
                raise
            took_ms = (time.monotonic() - started) * 1000.0
            print(f'[DEBUG][WRITE] COMPLETE 64/64 bytes in {took_ms:.1f} ms', flush=True)
            self.sequence = (self.sequence + 1) & 0xFFFF
            print(f'[DEBUG][SEQUENCE] Next local sequence={self.sequence} '
                  '(STM32 may have processed this request)', flush=True)

            wait_s = max(0.0, self.initial_delay)
            print(f'[DEBUG][WAIT] {wait_s*1000:.0f} ms before response read', flush=True)
            time.sleep(wait_s)

            deadline = time.monotonic() + max(0.0, self.read_timeout)
            read_count = 0
            last_issue = 'no matching response yet'
            while True:
                read_count += 1
                print(f'[DEBUG][READ] START 64-byte raw I2C read (attempt {read_count})', flush=True)
                started = time.monotonic()
                try:
                    raw = port.read(FRAME_SIZE)
                except OSError as exc:
                    took_ms = (time.monotonic() - started) * 1000.0
                    print(f'[DEBUG][READ] FAILED after {took_ms:.1f} ms: {exc}', flush=True)
                    print('[WARN] I2C WRITE had completed. The STM32 may '
                          'already have accepted/started this command. '
                          'DO NOT blindly resend the same request.', flush=True)
                    raise
                took_ms = (time.monotonic() - started) * 1000.0
                print(f'[DEBUG][READ] COMPLETE {len(raw)}/64 bytes in {took_ms:.1f} ms', flush=True)
                try:
                    result = decode_response(raw, command, seq)
                except ProtocolError as exc:
                    last_issue = str(exc)
                    print(f'[DEBUG][VALIDATE] NOT YET MATCHED: {last_issue}', flush=True)
                    if time.monotonic() >= deadline:
                        raise ProtocolError('No matching STM32 response before '
                                            f'validation timeout: {last_issue}') from exc
                    time.sleep(max(0.001, self.poll_interval))
                    continue
                print(f'[I2C RX] cmd=0x{result["command"]:02X} seq={result["sequence"]} '
                      f'status={result["status"]}({result["status_label"]}) '
                      f'payload={result["payload"].hex(" ") or "(empty)"} '
                      f'CRC=OK bytes=64', flush=True)
                if result['status'] != 0:
                    raise ProtocolError(f'STM32 rejected request: status={result["status"]} '
                                        f'({result["status_label"]})')
                return result

    def send_code(self, code):
        if code not in PATTERNS.values():
            raise ValueError(f'Invalid preset ID: {code}')
        return self.request(CMD_SELECT_FLASH, bytes([code]))

    def get_status(self):
        return self.request(CMD_GET_STATUS)

    def ping(self):
        return self.request(CMD_PING)

    def get_version(self):
        return self.request(CMD_GET_VERSION)


def self_test():
    assert crc16_ccitt_false(b'123456789') == 0x29B1
    h = build_frame(CMD_SELECT_FLASH, b'\x05')
    assert len(h) == 64
    assert h.hex(' ') == (
        '01 07 00 00 00 00 01 00 05 ' + '00 ' * 53 + '48 a2'
    ).strip()
    for name, ident in PATTERNS.items():
        f = build_frame(CMD_SELECT_FLASH, bytes([ident]))
        assert len(f) == 64 and f[1] == 7 and f[8] == ident
        assert int.from_bytes(f[62:], 'little') == crc16_ccitt_false(f[:62])
        assert decode_response(f, CMD_SELECT_FLASH, 0)['payload'] == bytes([ident])
        print(f'[TEST] {name}: 64-byte frame CRC OK', flush=True)
    class MockPort:
        def __init__(self, *_):
            self.writes = []
            self.nreads = 0
        def __enter__(self): return self
        def __exit__(self, *_): pass
        def write(self, data): self.writes.append(data)
        def read(self, _):
            self.nreads += 1
            # First read is a stale but CRC-valid response; next read matches.
            return build_frame(CMD_PING) if self.nreads == 1 else build_frame(CMD_SELECT_FLASH, b'', 0)
    sender = I2CFrameSender(port_factory=MockPort, initial_delay=0, poll_interval=0, read_timeout=0.2)
    assert sender.send_code(PATTERNS['hardware'])['status'] == 0
    assert sender.sequence == 1
    class WriteTimeoutPort(MockPort):
        def write(self, data):
            raise OSError(110, 'Connection timed out')
    writer = I2CFrameSender(port_factory=WriteTimeoutPort, initial_delay=0)
    try:
        writer.ping()
        raise AssertionError('Write timeout was not reported')
    except OSError as exc:
        assert getattr(exc, 'errno', None) == 110
        assert writer.sequence == 0  # No confirmed write

    class ReadTimeoutPort(MockPort):
        def read(self, _):
            raise OSError(110, 'Connection timed out')
    reader = I2CFrameSender(port_factory=ReadTimeoutPort, initial_delay=0)
    try:
        reader.ping()
        raise AssertionError('Read timeout was not reported')
    except OSError as exc:
        assert getattr(exc, 'errno', None) == 110
        assert reader.sequence == 1  # WRITE completed; do not retransmit
    print('[TEST] WRITE vs READ timeout diagnostics: PASS', flush=True)
    print('[TEST] ALL PASS', flush=True)


def main():
    ap = argparse.ArgumentParser(description='MotionScribe STM32 protocol v1.0; 64-byte I2C frames')
    ap.add_argument('pattern', nargs='?', choices=PATTERNS)
    group = ap.add_mutually_exclusive_group()
    group.add_argument('--ping', action='store_true')
    group.add_argument('--get-version', action='store_true')
    group.add_argument('--get-status', action='store_true')
    ap.add_argument('--sequence', type=int, default=0, help='Remote expected sequence. First new session normally 0.')
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--address', type=lambda s: int(s, 0), default=ADDRESS)
    ap.add_argument('--initial-delay', type=float, default=0.05)
    ap.add_argument('--read-timeout', type=float, default=0.7)
    ap.add_argument('--dry-run', action='store_true', help='Print exact outgoing frame without hardware I/O')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return
    if sum((bool(args.pattern), args.ping, args.get_version, args.get_status)) != 1:
        ap.error('Choose exactly one pattern, --ping, --get-version or --get-status')
    if args.pattern:
        command, payload = CMD_SELECT_FLASH, bytes([PATTERNS[args.pattern]])
    elif args.ping:
        command, payload = CMD_PING, b''
    elif args.get_version:
        command, payload = CMD_GET_VERSION, b''
    else:
        command, payload = CMD_GET_STATUS, b''
    try:
        frame = build_frame(command, payload, args.sequence)
        if args.dry_run:
            print(f'[DRY RUN] exact 64 bytes, I2C 7-bit address 0x{args.address:02X}')
            print(frame.hex(' '))
            print(f'CRC16=0x{int.from_bytes(frame[62:], "little"):04X}')
        else:
            sender = I2CFrameSender(bus_id=args.bus, address=args.address,
                                    sequence=args.sequence, initial_delay=args.initial_delay,
                                    read_timeout=args.read_timeout)
            sender.request(command, payload)
    except (OSError, ProtocolError, ValueError) as exc:
        ap.exit(1, f'[ERROR] {exc}\n')


if __name__ == '__main__':
    main()
