"""Launch interruptible console programs from CTest, including service runners."""
import os
import signal
import subprocess


def creation_flags():
    if os.name == 'nt':
        import ctypes
        # Ctrl+Break delivery needs a shared console, even when pipes capture I/O.
        ctypes.windll.kernel32.AllocConsole()
        return subprocess.CREATE_NEW_PROCESS_GROUP
    return 0


def interrupt(process):
    process.send_signal(signal.CTRL_BREAK_EVENT if os.name == 'nt' else signal.SIGINT)
