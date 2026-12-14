#!/usr/bin/env python3
"""Receive ec-glove-tool stream frames using only Python's standard library."""
import argparse
import json
import socket
import struct


def crc8(payload):
    crc = 0
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 0x80 else 0)) & 255
    return crc


def decode_frame(frame):
    if len(frame) < 13 or frame[:2] != b'\xec\x01' or frame[-1] != 0xce:
        raise ValueError('invalid frame markers')
    sequence, length = struct.unpack_from('<IH', frame, 2)
    if len(frame) != length + 10:
        raise ValueError('invalid payload length')
    payload = frame[8:-2]
    if payload[0] != 0x11 or crc8(payload) != frame[-2]:
        raise ValueError('invalid glove message type or CRC')
    document = json.loads(payload[1:].decode('utf-8'))
    if not isinstance(document, dict) or document.get('version') != 1 or document.get('sequence') != sequence:
        raise ValueError('JSON version/sequence disagrees with frame')
    return document


class StreamDecoder:
    """Accept arbitrary TCP chunks, including split/coalesced frames and noise."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, chunk):
        self.buffer.extend(chunk)
        documents = []
        while True:
            start = self.buffer.find(b'\xec\x01')
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == b'\xec' else b''
                break
            del self.buffer[:start]
            if len(self.buffer) < 8:
                break
            length = struct.unpack_from('<H', self.buffer, 6)[0]
            if length < 3:
                del self.buffer[0]
                continue
            if len(self.buffer) < length + 10:
                break
            try:
                document = decode_frame(self.buffer[:length + 10])
            except (ValueError, UnicodeError):
                del self.buffer[0]
                continue
            del self.buffer[:length + 10]
            documents.append(document)
        return documents


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--protocol', choices=['tcp', 'udp'], default='tcp')
    parser.add_argument('--json', action='store_true', help='Print complete payloads rather than summaries')
    parser.add_argument('--frames', type=int, default=0, help='Exit after N frames; 0 runs until Ctrl-C')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.frames < 0:
        parser.error('port must be 1–65535 and frames must be nonnegative')
    received = 0

    def show(document):
        nonlocal received
        if args.json:
            print(json.dumps(document, ensure_ascii=False), flush=True)
        else:
            hands = []
            for side in ('left', 'right'):
                hand = document.get(side, {})
                fields = ','.join(name for name in ('angles', 'delta_angles', 'mediapipe')
                                  if hand.get(name) is not None)
                hands.append(f'{side}: {"online" if hand.get("connected") else "offline"} [{fields}]')
            print(f'seq={document["sequence"]} ' + ' | '.join(hands), flush=True)
        received += 1
        return args.frames and received >= args.frames

    tcp = args.protocol == 'tcp'
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM if tcp else socket.SOCK_DGRAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((args.host, args.port))
        if tcp:
            server.listen(1)
            while True:
                connection, _ = server.accept()
                with connection:
                    decoder = StreamDecoder()
                    while True:
                        chunk = connection.recv(65536)
                        if not chunk:
                            break
                        for document in decoder.feed(chunk):
                            if show(document):
                                return
        else:
            while True:
                frame, _ = server.recvfrom(65536)
                try:
                    document = decode_frame(frame)
                except (ValueError, UnicodeError) as error:
                    print(f'Discarded datagram: {error}', flush=True)
                    continue
                if show(document):
                    return


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
