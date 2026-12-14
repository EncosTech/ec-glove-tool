#!/usr/bin/env python3
"""Exercise the real TUI in a PTY without opening an EtherCAT bus."""
import os
import re
import select
import signal
import struct
import subprocess
import sys
import time


def main():
    binary = os.path.abspath(sys.argv[1])
    help_result = subprocess.run([binary, 'stream', '--help'], capture_output=True, text=True, encoding="utf-8", check=True)
    assert '1–1000' in help_result.stdout
    non_tty = subprocess.run([binary, 'stream'], capture_output=True, text=True, encoding="utf-8")
    assert non_tty.returncode == 1 and 'interactive terminal' in non_tty.stderr
    if os.name == 'nt':
        from winpty import PtyProcess
        import threading
        process = PtyProcess.spawn([binary, 'stream'], dimensions=(40, 120))
        rendered = []
        def reader():
            try:
                while True:
                    rendered.append(process.read(4096))
            except EOFError:
                pass
        worker = threading.Thread(target=reader, daemon=True)
        worker.start()
        def await_text(label):
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                # ConPTY can move the cursor over a blank and change its
                # visibility between individual letters of the same label.
                output = ''.join(rendered).replace('\x1b[1C', ' ')
                if label in re.sub(r'\x1b\[[0-?]*[ -/]*[@-~]', '', output):
                    return
                time.sleep(.05)
            raise AssertionError(f'Terminal did not display {label!r}')
        try:
            await_text('MediaPipe')
            process.write('\t' * 5)
            await_text('Frequency:')
            process.write('\t\r')
            await_text('Enable at least one glove')
            process.setwinsize(30, 78)
            process.write('\x1b')
            deadline = time.monotonic() + 4
            while process.isalive() and time.monotonic() < deadline:
                time.sleep(.05)
            assert not process.isalive(), 'Escape did not close the TUI'
        finally:
            process.close(force=True)
        return
    import fcntl
    import termios
    import pty
    master, slave = pty.openpty()
    before = termios.tcgetattr(slave)
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 40, 120, 0, 0))
    env = dict(os.environ, TERM='xterm-256color', LANG='C.UTF-8')
    process = subprocess.Popen([binary, 'stream'], stdin=slave, stdout=slave, stderr=slave, env=env)
    output = bytearray()

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            ready, _, _ = select.select([master], [], [], 0.05)
            if ready:
                chunk = os.read(master, 65536)
                output.extend(chunk)
                if b'\x1b[6n' in chunk:
                    os.write(master, b'\x1b[1;1R')
                if b'\x1b[c' in chunk:
                    os.write(master, b'\x1b[?1;2c')

    try:
        pump(1)
        assert process.poll() is None, output.decode(errors='replace')
        rendered = output.decode(errors='replace')
        assert 'EcGlove' in rendered and '1000' in rendered, rendered
        assert 'MediaPipe' in rendered and 'Output data' in rendered, rendered
        assert 'Relative-angle zero capture' in rendered and 'Status: Not captured' in rendered, rendered
        assert '( ) V1' in rendered and '(*) V2' in rendered, 'version selection has no persistent marker'
        assert not re.search(r'[\u4e00-\u9fff]', rendered), 'TUI contains untranslated labels'
        # With both hands disabled, Tab visits: right enable, IP, port,
        # protocol, frequency. Invalid frequency must block before any I/O.
        os.write(master, b'\t' * 5)
        pump(0.2)
        network_rendered = output.decode(errors='replace')
        for label in ('Network connection', 'Target IP:', 'Port:', 'Protocol:', 'Frequency:', 'TCP'):
            assert label in network_rendered, f'Missing network field: {label}'
        assert '(*) TCP' in network_rendered and '( ) UDP' in network_rendered
        # Hovering UDP must leave TCP visibly selected. Click UDP to verify
        # the same marker actually changes with selection, then restore TCP.
        plain = re.sub(r'\x1b\[[0-?]*[ -/]*[@-~]', '', network_rendered).replace('\r', '')
        row, line = next((row, line) for row, line in enumerate(plain.split('\n'), 1)
                         if '(*) TCP' in line and '( ) UDP' in line)
        column = line.index('( ) UDP') + 3
        start = len(output)
        os.write(master, f'\x1b[<35;{column};{row}M'.encode())
        pump(0.2)
        hovered = output[start:].decode(errors='replace')
        assert '(*) TCP' in hovered and '( ) UDP' in hovered, 'hover changed the selection marker'
        start = len(output)
        os.write(master, f'\x1b[<0;{column};{row}M\x1b[<0;{column};{row}m'.encode())
        pump(0.2)
        clicked = output[start:].decode(errors='replace')
        assert '( ) TCP' in clicked and '(*) UDP' in clicked, 'click did not update the selection marker'
        os.write(master, b'\x1b[D\t')
        pump(0.2)
        os.write(master, b'\x1b[H' + b'\x1b[3~' * 8 + b'1001')
        pump(0.2)
        os.write(master, b'\t\r')
        pump(0.2)
        assert 'frequency must be' in output.decode(errors='replace'), 'frequency validation was not reachable by keyboard'
        # Shift-Tab returns to frequency. A valid value reaches normal device
        # validation, while disabled hands still guarantee no bus is opened.
        os.write(master, b'\x1b[Z')
        pump(0.1)
        os.write(master, b'\x1b[H' + b'\x1b[3~' * 8 + b'1000')
        pump(0.1)
        os.write(master, b'\t\r')
        pump(0.2)
        assert 'Enable at least one glove' in output.decode(errors='replace'), 'valid frequency did not reach device validation'
        assert not re.search(r'[\u4e00-\u9fff]', output.decode(errors='replace')), 'TUI contains untranslated messages'
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 30, 78, 0, 0))
        os.kill(process.pid, signal.SIGWINCH)
        pump(0.3)
        os.write(master, b'\x1b')
        pump(0.3)
        assert process.wait(timeout=4) == 0
        after = termios.tcgetattr(slave)
        assert before == after, 'TUI did not restore terminal attributes'
        assert b'\x1b[?1049l' in output, 'alternate screen was not restored'
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        os.close(master)
        os.close(slave)
    print('TUI: help, non-TTY rejection, rendering, keyboard frequency validation, resize, exit and restore passed')


if __name__ == '__main__':
    main()
