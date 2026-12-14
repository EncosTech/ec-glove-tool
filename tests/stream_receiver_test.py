#!/usr/bin/env python3
"""Independent framing checks for the shipped standard-library receiver."""
import importlib.util
import json
from pathlib import Path
import struct
import unittest

spec = importlib.util.spec_from_file_location('receive_stream', Path(__file__).resolve().parents[1] /
                                            'examples/receive_stream.py')
receiver = importlib.util.module_from_spec(spec)
spec.loader.exec_module(receiver)


def frame(sequence):
    payload = b'\x11' + json.dumps({'version': 1, 'sequence': sequence, 'left': None, 'right': None}).encode()
    return b'\xec\x01' + struct.pack('<IH', sequence, len(payload)) + payload + bytes([receiver.crc8(payload), 0xce])


class ReceiverTest(unittest.TestCase):
    def test_crc_standard_check_vector(self):
        self.assertEqual(receiver.crc8(b'123456789'), 0xf4)

    def test_arbitrary_tcp_splits_coalescing_and_noise(self):
        for step in (1, 2, 7, 64, 65536):
            parser = receiver.StreamDecoder()
            corrupt = bytearray(frame(9))
            corrupt[-2] ^= 1
            stream = b'noise\xec' + frame(0) + corrupt + frame(1) + frame(2)
            documents = []
            for offset in range(0, len(stream), step):
                documents.extend(parser.feed(stream[offset:offset + step]))
            self.assertEqual([item['sequence'] for item in documents], [0, 1, 2])
            self.assertEqual(parser.buffer, b'')

    def test_invalid_udp_and_metadata(self):
        valid = frame(0xffffffff)
        self.assertEqual(receiver.decode_frame(valid)['sequence'], 0xffffffff)
        for invalid in (valid[:-1], valid + b'junk', b'bad', valid[:8] + b'\x10' + valid[9:]):
            with self.assertRaises(ValueError):
                receiver.decode_frame(invalid)


if __name__ == '__main__':
    unittest.main()
