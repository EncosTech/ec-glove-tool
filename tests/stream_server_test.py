#!/usr/bin/env python3
"""Exercise the source-only C++ receivers over loopback, without glove hardware."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import queue
import threading
from process_control import creation_flags, interrupt
import socket
import struct
import subprocess
import sys
import time
import unittest

TCP_SERVER, UDP_SERVER = map(lambda value: str(Path(value).resolve()), sys.argv[1:3])
del sys.argv[1:3]


def crc8(payload):
    crc = 0
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 0x80 else 0)) & 255
    return crc


def frame(document, sequence=0xffffffff, kind=0x11):
    payload = bytes([kind]) + document
    return b'\xec\x01' + struct.pack('<IH', sequence, len(payload)) + payload + bytes([crc8(payload), 0xce])


def documents():
    hand = dict(enabled=True, connected=True, glove_type='v2', sample_sequence=42,
                timestamp_us=123456, valid=[[True] * 10 for _ in range(5)],
                angles=[[None if i == 2 else i / 100 for i in range(10)] for _ in range(5)],
                delta_angles=[[i / 50 for i in range(10)] for _ in range(5)],
                mediapipe=[[i / 1000, 0.0, -0.25] for i in range(21)])
    both = json.dumps(dict(version=1, sequence=0xffffffff, timestamp_us=123457,
                           left=hand, right=hand), separators=(',', ':')).encode()
    missing = b'{ "version":1, "sequence":0, "left":{"angles":null}, "right":null }'
    # Whitespace, UTF-8, escapes and future fields must survive byte for byte.
    future = '{\n  "future": [null, "双手", "\\u0061"], "version":99, "sequence":7\n}'.encode()
    return both, missing, future


class PipeReader:
    def __init__(self, pipe):
        self.chunks = queue.Queue()
        self.pending = b''
        def read():
            while True:
                chunk = os.read(pipe.fileno(), 65536)
                self.chunks.put(chunk)
                if not chunk:
                    return
        self.thread = threading.Thread(target=read, daemon=True)
        self.thread.start()

    def take(self, timeout):
        try:
            return self.chunks.get(timeout=max(0, timeout))
        except queue.Empty:
            raise AssertionError('Timed out waiting for receiver output') from None


class Server:
    def __init__(self, binary, udp=False):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM if udp else socket.SOCK_STREAM) as probe:
            probe.bind(('127.0.0.1', 0))
            self.address = probe.getsockname()
        self.logs = b''
        self.process = subprocess.Popen([binary, '--host', self.address[0], '--port', str(self.address[1])],
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0, creationflags=creation_flags())
        self.stdout = PipeReader(self.process.stdout)
        self.stderr = PipeReader(self.process.stderr)
        self.interrupted = False

    def wait_status(self, marker):
        deadline = time.monotonic() + 4
        while marker not in self.logs:
            remaining = deadline - time.monotonic()
            data = self.stderr.take(remaining)
            if not data:
                raise AssertionError(f'Server exited unexpectedly: {self.logs!r}')
            self.logs += data

    def expect(self, expected):
        deadline = time.monotonic() + 4
        while len(self.stdout.pending) < len(expected):
            chunk = self.stdout.take(deadline - time.monotonic())
            if not chunk:
                raise AssertionError('stdout closed before expected JSON')
            self.stdout.pending += chunk
        output, self.stdout.pending = self.stdout.pending[:len(expected)], self.stdout.pending[len(expected):]
        if output != expected:
            raise AssertionError(f'JSON bytes changed: {output[:200]!r} != {expected[:200]!r}')

    def stop(self):
        if not self.interrupted:
            interrupt(self.process)
        self.process.wait(timeout=4)
        self.stdout.thread.join()
        self.stderr.thread.join()
        output = self.stdout.pending + b''.join(self.stdout.chunks.queue)
        self.logs += b''.join(self.stderr.chunks.queue)
        if self.process.returncode != 0 or output:
            raise AssertionError(f'Exit={self.process.returncode}, unexpected stdout={output!r}, logs={self.logs!r}')


@contextmanager
def running(binary, udp=False):
    server = Server(binary, udp)
    try:
        server.wait_status(b'listening on')
        yield server
        server.stop()
    finally:
        if server.process.poll() is None:
            server.process.kill()
        server.process.wait()
        server.stdout.thread.join()
        server.stderr.thread.join()
        server.process.stdout.close()
        server.process.stderr.close()


class StreamServerTest(unittest.TestCase):
    def test_crc_reference(self):
        self.assertEqual(crc8(b'123456789'), 0xf4)

    def test_help_and_invalid_arguments(self):
        for binary in (TCP_SERVER, UDP_SERVER):
            help_result = subprocess.run([binary, '--help'], capture_output=True, timeout=4)
            self.assertEqual(help_result.returncode, 0)
            self.assertIn(b'Usage:', help_result.stdout)
            self.assertIn(b'0.0.0.0', help_result.stdout)
            self.assertEqual(help_result.stderr, b'')
            for arguments in (['--port', '0'], ['--port', '65536'], ['--port', '-1'],
                              ['--port', '12x'], ['--port'], ['--host', 'not-an-ip'], ['--unknown']):
                result = subprocess.run([binary] + arguments, capture_output=True, timeout=4)
                self.assertNotEqual(result.returncode, 0, arguments)
                self.assertEqual(result.stdout, b'')
                self.assertTrue(result.stderr)

    def test_tcp_split_coalesced_reconnect_and_verbatim_json(self):
        both, missing, future = documents()
        with running(TCP_SERVER) as server:
            with socket.create_connection(server.address, timeout=4) as client:
                data = frame(both)
                for byte in data[:9]:
                    client.sendall(bytes([byte]))
                    time.sleep(0.002)
                client.sendall(data[9:-2])
                time.sleep(0.02)
                self.assertTrue(server.stdout.chunks.empty())
                client.sendall(data[-2:])
                server.expect(both + b'\n')  # Must flush without closing the client.
                client.sendall(frame(missing) + frame(future))
                server.expect(missing + b'\n' + future + b'\n')
                # Leave a plausible header with a long body pending on this connection.
                client.sendall(frame(both)[:15])
            server.wait_status(b'truncated TCP frame')
            with socket.create_connection(server.address, timeout=4) as client:
                client.sendall(frame(future))
                server.expect(future + b'\n')
                # Also exercise Ctrl-C with a live client waiting for the rest of a frame.
                client.sendall(frame(both)[:10])
                interrupt(server.process)
                server.interrupted = True

    def test_tcp_invalid_frames_and_recovery(self):
        document = documents()[1]
        valid = frame(document)
        bad_crc = valid[:-2] + bytes([valid[-2] ^ 1]) + valid[-1:]
        bad_footer = valid[:-1] + b'\x00'
        bad_version = valid[:1] + b'\x02' + valid[2:]
        empty_payload = b'\xec\x01' + struct.pack('<IH', 0, 0) + b'\x00\xce'
        with running(TCP_SERVER) as server:
            with socket.create_connection(server.address, timeout=4) as client:
                client.sendall(b'noise' + bad_crc + bad_footer + bad_version + empty_payload +
                               frame(document, kind=0x10) + valid)
                server.expect(document + b'\n')
            server.wait_status(b'client disconnected')
            for marker in (b'CRC8', b'footer', b'version', b'length', b'message type'):
                self.assertIn(marker, server.logs)

    def test_udp_invalid_datagrams_and_verbatim_json(self):
        both, missing, future = documents()
        valid = frame(missing)
        corruptions = (b'', b'bad', valid[:-1], valid + b'junk', valid + valid,
                       b'\x00' + valid[1:], valid[:1] + b'\x02' + valid[2:],
                       valid[:6] + b'\x00\x00' + valid[8:], frame(missing, kind=0x10),
                       valid[:-2] + bytes([valid[-2] ^ 1]) + valid[-1:], valid[:-1] + b'\x00')
        with running(UDP_SERVER, udp=True) as server, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
            for data in corruptions:
                client.sendto(data, server.address)
            for document in (both, missing, future):
                client.sendto(frame(document), server.address)
                server.expect(document + b'\n')
            server.wait_status(b'invalid frame footer')
            self.assertEqual(server.logs.count(b'Discarded UDP datagram:'), len(corruptions))

    def test_large_frames_and_idle_exit(self):
        for binary, udp in ((TCP_SERVER, False), (UDP_SERVER, True)):
            # Maximum uint16 payload for TCP; maximum IPv4 datagram for UDP.
            document = b'{"data":"' + b'x' * ((65496 if udp else 65534) - 11) + b'"}'
            with running(binary, udp) as server:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM if udp else socket.SOCK_STREAM) as client:
                    client.settimeout(4)
                    client.connect(server.address)
                    client.sendall(frame(document))
                    server.expect(document + b'\n')
            with running(binary, udp):
                pass  # Ctrl-C while accept/recvfrom has no incoming data.


if __name__ == '__main__':
    unittest.main()
